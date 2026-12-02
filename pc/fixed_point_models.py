#!/usr/bin/env python3
"""Fixed-point models of the PL blocks and generation of the testbench vectors."""
import argparse
import sys
from pathlib import Path
import numpy as np

SAMPLE_W = 16
WEIGHT_FRAC = 15
COEF_W = 18
COEF_FRAC = 17


def round_shift(x, s):
    """Round to nearest, then arithmetic shift right by s bits."""
    x = np.asarray(x, dtype=np.int64)
    if s == 0:
        return x
    return (x + (1 << (s - 1))) >> s


def saturate(x, w=SAMPLE_W):
    hi = (1 << (w - 1)) - 1
    return np.clip(np.asarray(x, dtype=np.int64), -hi - 1, hi)


def round_sat(x, s):
    return saturate(round_shift(x, s))


def half_sum(a, b):
    return round_shift(np.asarray(a, dtype=np.int64) + np.asarray(b, dtype=np.int64), 1)


def quant_coef(c):
    """Only float-to-integer conversion: coefficients in Q1.17."""
    return saturate(np.rint(np.asarray(c) * (1 << COEF_FRAC)).astype(np.int64), COEF_W)


def write_vectors(out, stim, expected):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    np.savetxt(out / "stim.txt", stim, fmt="%d")
    np.savetxt(out / "expected.txt", expected, fmt="%d")


def check():
    """Reference values of the arithmetic conventions."""
    cases = [
        (round_shift(3, 1), 2), (round_shift(1, 1), 1), (round_shift(-1, 1), 0),
        (round_shift(-2, 1), -1), (round_shift(-3, 1), -1),
        (saturate(40000), 32767), (saturate(-40000), -32768), (saturate(1234), 1234),
        (half_sum(32767, 32767), 32767), (half_sum(-32768, -32768), -32768),
    ]
    for i, (got, expected) in enumerate(cases):
        if int(got) != expected:
            print(f"case {i}: {int(got)} instead of {expected}")
            return 1
    print("ok")
    return 0


def complex_mult(a_i, a_q, w_i, w_q):
    a_i, a_q, w_i, w_q = (np.asarray(v, dtype=np.int64) for v in (a_i, a_q, w_i, w_q))
    re = a_i * w_i - a_q * w_q
    im = a_i * w_q + a_q * w_i
    return round_sat(re, WEIGHT_FRAC), round_sat(im, WEIGHT_FRAC)


def vectors_complex_mult(rng, n):
    corners = np.array([-32768, -1, 0, 1, 32767], dtype=np.int64)
    grid = np.stack(np.meshgrid(*[corners] * 4, indexing="ij"), axis=-1).reshape(-1, 4)
    rand = rng.integers(-32768, 32768, size=(n, 4), dtype=np.int64)
    stim = np.vstack([grid, rand])
    return stim, np.stack(complex_mult(*stim.T), axis=1)


BETA = 8.0  # Kaiser window parameter of the fractional-delay prototype
NUM_TAPS = 16
NUM_PHASES = 64


def proto_kaiser(mu, n=NUM_TAPS, beta=BETA):
    """Windowed sinc, unit DC gain, delay n/2 - 1 + mu."""
    c = n / 2 - 1 + mu
    k = np.arange(n)
    h = np.sinc(k - c) * np.i0(beta * np.sqrt(np.maximum(0, 1 - ((k - c) / (n / 2)) ** 2))) / np.i0(beta)
    return h / h.sum()


def polyphase_coefs():
    """Coefficients of polyphase_coef_pkg: one row of NUM_TAPS per phase."""
    return quant_coef(np.array([proto_kaiser(k / NUM_PHASES) for k in range(NUM_PHASES)]))


def samples(rng, n):
    return rng.integers(-32768, 32768, size=n, dtype=np.int64)


def windows(x, n):
    """For each sample: x[t], x[t-1], ..., x[t-n+1], zeros at the start."""
    full = np.concatenate([np.zeros(n - 1, dtype=np.int64), x])
    return np.lib.stride_tricks.sliding_window_view(full, n)[:, ::-1]


def delay_stim(rng, n, phases):
    """Impulses, DC and noise; the command column is taken from phases."""
    impulses = []
    for k in range(phases.size):
        c = np.zeros(32, dtype=np.int64)
        c[0] = 32767
        impulses.append(np.column_stack([np.full(32, phases[k]), c, -c]))
    dc = np.column_stack([np.full(200, phases[phases.size // 2]), np.full(200, 32767), np.full(200, -32768)])
    rand = np.column_stack([rng.choice(phases, size=n), samples(rng, n), samples(rng, n)])
    return np.vstack(impulses + [dc, rand])


def vectors_polyphase_delay(rng, n):
    """stim: phase_sel d_i d_q; expected: y_i y_q."""
    c = polyphase_coefs()
    stim = delay_stim(rng, n, np.arange(NUM_PHASES))
    out = [round_sat((c[stim[:, 0]] * windows(stim[:, v], NUM_TAPS)).sum(axis=1), COEF_FRAC) for v in (1, 2)]
    return stim, np.stack(out, axis=1)


def vectors_fir_equalizer(rng, n):
    """stim: c_we c_addr c_i c_q d_i d_q; expected: y_i y_q."""
    stim = [(1, 0, 131071, 0, 0, 0)]
    stim += [(1, k, 0, 0, 0, 0) for k in range(1, 8)]
    stim += [(0, 0, 0, 0, int(a), int(b)) for a, b in rng.integers(-32768, 32768, size=(5000, 2))]
    stim += [(1, k, -131072, -131072, -32768, -32768) for k in range(8)]
    stim += [(0, 0, 0, 0, -32768, 32767)] * 50
    for k, (a, b) in enumerate(rng.integers(-131072, 131072, size=(n // 10, 2))):
        stim.append((1, k % 8, int(a), int(b), 0, 0))
        stim += [(0, 0, 0, 0, int(u), int(v)) for u, v in rng.integers(-32768, 32768, size=(9, 2))]
    ci, cq, xi, xq, out = [0] * 8, [0] * 8, [0] * 8, [0] * 8, []
    for we, adr, a, b, di, dq in stim:
        if we:
            ci[adr], cq[adr] = a, b
        xi = [di] + xi[:7]
        xq = [dq] + xq[:7]
        re = sum(xi[k] * ci[k] - xq[k] * cq[k] for k in range(8))
        im = sum(xi[k] * cq[k] + xq[k] * ci[k] for k in range(8))
        out.append((int(round_sat(re, COEF_FRAC)), int(round_sat(im, COEF_FRAC))))
    return np.array(stim, dtype=np.int64), np.array(out, dtype=np.int64)


SINE_TABLE = np.round(32767 * np.sin(2 * np.pi * np.arange(4096) / 4096)).astype(np.int64)
MASK_32 = (1 << 32) - 1
MAX_32 = (1 << 31) - 1


def vectors_nco(rng, n):
    """stim: rst_phase phase_inc; expected: cos sin."""
    stim = []
    for inc in (0, 1, 1 << 20, 1 << 30, (1 << 31) - (1 << 20), -(1 << 24), MAX_32):
        stim.append((1, inc))
        stim += [(0, inc)] * 300
    for inc, rst in zip(rng.integers(-MAX_32, MAX_32, size=n), rng.random(n) < 0.001):
        stim.append((int(rst), int(inc)))
    phase, out = 0, []
    for rst, inc in stim:
        if rst:
            phase = 0
        adr = phase >> 20
        out.append((SINE_TABLE[(adr + 1024) & 4095], SINE_TABLE[adr]))
        phase = (phase + inc) & MASK_32
    return np.array(stim, dtype=np.int64), np.array(out, dtype=np.int64)


def vectors_chirp(rng, n):
    """stim: start phase_init freq_init slope; expected: cos sin."""
    stim = []
    for slope in (0, 1 << 12, -(1 << 12), 1 << 16):
        stim.append((1, 0, -(1 << 28), slope))
        stim += [(0, 0, 0, slope)] * 4000
    stim.append((1, 1 << 30, 1 << 24, -(1 << 10)))
    stim += [(0, 0, 0, -(1 << 10))] * 4000
    for p, f, a in rng.integers(-MAX_32, MAX_32, size=(n // 200, 3)):
        stim.append((1, int(p), int(f), int(a) >> 8))
        stim += [(0, 0, 0, int(a) >> 8)] * 199
    phase = freq = 0
    out = []
    for start, p0, f0, slope in stim:
        if start:
            phase, freq = p0 & MASK_32, f0 & MASK_32
        adr = phase >> 20
        out.append((SINE_TABLE[(adr + 1024) & 4095], SINE_TABLE[adr]))
        phase = (phase + freq) & MASK_32
        freq = (freq + slope) & MASK_32
    return np.array(stim, dtype=np.int64), np.array(out, dtype=np.int64)


def vectors_waveform_table(rng, n):
    """stim: wr_en wr_addr wr_i wr_q rd_addr0 rd_addr1; expected: y0_i y0_q y1_i y1_q."""
    stim = []
    for adr, i, q in ((0, 1, -1), (65535, -32768, 32767), (1234, 32767, -32768)):
        stim.append((1, adr, i, q, adr, adr))
        stim.append((0, 0, 0, 0, adr, 0))
    region = 4096
    for _ in range(n):
        wr = int(rng.random() < 0.5)
        stim.append((wr, int(rng.integers(region)), int(rng.integers(-32768, 32768)),
                     int(rng.integers(-32768, 32768)), int(rng.integers(region)), int(rng.integers(region))))
    mem, out = {}, []
    for we, adr, i, q, r0, r1 in stim:
        if we:
            mem[adr] = (i, q)
        out.append(mem.get(r0, (0, 0)) + mem.get(r1, (0, 0)))
    return np.array(stim, dtype=np.int64), np.array(out, dtype=np.int64)


def vectors_additive_pilot(rng, n):
    """stim: d_i d_q p_i p_q gain; expected: y_i y_q."""
    corners = np.array([-32768, 0, 32767], dtype=np.int64)
    grid = np.stack(np.meshgrid(*[corners] * 5, indexing="ij"), axis=-1).reshape(-1, 5)
    stim = np.vstack([grid, rng.integers(-32768, 32768, size=(n, 5), dtype=np.int64)])
    y = [saturate(stim[:, v] + round_shift(stim[:, 4] * stim[:, v + 2], WEIGHT_FRAC)) for v in (0, 1)]
    return stim, np.stack(y, axis=1)


# Each block added here: BLOCKS["name"] = function(rng, n) -> (stim, expected)
BLOCKS = {"complex_mult": vectors_complex_mult}
BLOCKS["nco"] = vectors_nco
BLOCKS["chirp"] = vectors_chirp
BLOCKS["waveform_table"] = vectors_waveform_table
BLOCKS["additive_pilot"] = vectors_additive_pilot
BLOCKS["polyphase_delay"] = vectors_polyphase_delay
BLOCKS["fir_equalizer"] = vectors_fir_equalizer


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("block", nargs="?")
    p.add_argument("-o", "--out")
    p.add_argument("--n", type=int, default=100_000)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--check", action="store_true")
    a = p.parse_args()
    if a.check:
        return check()
    if a.block not in BLOCKS or not a.out:
        print(f"unknown block or missing -o; blocks: {sorted(BLOCKS)}", file=sys.stderr)
        return 2
    stim, expected = BLOCKS[a.block](np.random.default_rng(a.seed), a.n)
    write_vectors(a.out, stim, expected)
    return 0


if __name__ == "__main__":
    sys.exit(main())

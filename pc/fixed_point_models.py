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
    """expected: one array (expected.txt) or a dict {file name: array} for blocks with several outputs."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    np.savetxt(out / "stim.txt", stim, fmt="%d")
    if not isinstance(expected, dict):
        expected = {"expected.txt": expected}
    for name, values in expected.items():
        np.savetxt(out / name, values, fmt="%d")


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


def half_band_coefs():
    """11-tap half-band filter, a single row: COEFS(0, k) of half_band_coef_pkg."""
    from scipy.signal import firwin
    h = firwin(11, 0.5, window=("kaiser", 8.0))
    h[1::2] = 0.0
    h[5] = 0.5
    return quant_coef(h[None, :])


class HalfBandStage:
    """One half-band stage on one component: one output for every second input."""

    def __init__(self, h):
        self.h, self.dl, self.half = [int(v) for v in h], [0] * 11, 0

    def push(self, x):
        self.dl = [x] + self.dl[:10]
        self.half ^= 1
        if self.half == 0:
            return int(round_sat(sum(c * v for c, v in zip(self.h, self.dl)), COEF_FRAC))
        return None


def vectors_decimator(rng, n, nr=4):
    """stim: rst d0..d3; expected0: y0 for every sample; expected1 / expected2: each new x2 / x4 output."""
    h = half_band_coefs()[0]
    m = n // 3
    stim = []
    rand = rng.integers(-32768, 32768, size=(3 * m, nr), dtype=np.int64)
    resets = (
        [k == 0 for k in range(m)],                    # single reset, then free running
        [k % 4 == 0 for k in range(m)],                # periodic reset every 4 samples, as in rx_bf
        list(rng.random(m) < 0.02),                    # resets at random times
    )
    for b, rst in enumerate(resets):
        for k in range(m):
            stim.append((int(rst[k]),) + tuple(int(v) for v in rand[b * m + k]))
    for k in range(200):                               # full-scale DC, then alternating extremes
        stim.append((0,) + (32767,) * nr)
    for k in range(200):
        stim.append((0,) + ((32767,) * nr if k % 2 else (-32768,) * nr))
    stages = [(HalfBandStage(h), HalfBandStage(h)) for _ in range(nr)]
    y1s, y2s = [], []
    for rst, *d in stim:
        if rst:
            for e1, e2 in stages:
                e1.half = e2.half = 0
        r1, r2 = [], []
        for (e1, e2), x in zip(stages, d):
            y1 = e1.push(x)
            y2 = e2.push(y1) if y1 is not None else None
            r1.append(y1)
            r2.append(y2)
        if r1[0] is not None:
            y1s.append(r1)
        if r2[0] is not None:
            y2s.append(r2)
    stim = np.array(stim, dtype=np.int64)
    return stim, {"expected0.txt": stim[:, 1:], "expected1.txt": np.array(y1s, dtype=np.int64),
                  "expected2.txt": np.array(y2s, dtype=np.int64)}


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
BLOCKS = {"dsp_complex_mult": vectors_complex_mult}
BLOCKS["tx_nco"] = vectors_nco
BLOCKS["tx_chirp"] = vectors_chirp
BLOCKS["tx_waveform_table"] = vectors_waveform_table
BLOCKS["tx_additive_pilot"] = vectors_additive_pilot
BLOCKS["dsp_polyphase_delay"] = vectors_polyphase_delay
BLOCKS["dsp_fir_equalizer"] = vectors_fir_equalizer
BLOCKS["rx_decimator"] = vectors_decimator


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

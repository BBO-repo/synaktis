#!/usr/bin/env python3
"""Bit-exact Python model of the WTE, compared with the outputs of the tb_tx_wte testbench.

Usage: wte_model.py FOLDER

FOLDER contains wte_scenario.txt (tables, slots, RF outputs, channel sets, equalizers, bursts, written by
the testbench) and wte_outputs.txt (one line per sample: date on 30 bits, I/Q of TX1 and TX2, byte of the
RF outputs). The model reproduces the fixed point of the PL (4 096-point sine table, 32-bit accumulators,
round to nearest then saturation on 16 bits): CW, chirp, Barker 13, per-channel tables, DMA stream,
additive pilot; then the chain of each channel: weight (Q1.15, rounding, saturation), integer delay
delay_int + carry of delay_frac + t_frac (saturated at 255), polyphase filter (phase delay_frac + t_frac
modulo 64, kept between pulses, group delay of 7 samples compensated), complex equalizer with 8 Q1.17
coefficients; and the RF outputs (source, polarity, advance, delay, direct control), the TX1 and TX2
envelopes being shifted by the integer delay of their channel. Tolerance: 1 LSB.

Guard check (pairs "guard"): in the guard between two bursts with different channel sets, the output must
equal the sum of the two bursts each filtered alone (no artefact of the set change).
Exit code: 0 PASS, 1 FAIL.
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fixed_point_models import polyphase_coefs  # noqa: E402

M30 = 1 << 30
BARKER13 = "1111100110101"            # 1 = +, 0 = -
TABLE = [int(math.copysign(math.floor(abs(32767 * math.sin(2 * math.pi * k / 4096)) + 0.5),
                           math.sin(2 * math.pi * k / 4096))) for k in range(4096)]
GD = 7                                   # group delay of the polyphase filter, compensated by LEAD
POLY = polyphase_coefs()                 # 64 x 16, Q1.17


def round_sat(x, s=15):
    """Round to nearest (half towards +inf) then saturate on 16 bits, like fixed_point_pkg."""
    v = (x + (1 << (s - 1))) >> s
    return max(-32768, min(32767, v))


def sat16(x):
    return max(-32768, min(32767, x))


def s16(x):
    x &= 0xFFFF
    return x - 0x10000 if x & 0x8000 else x


def sine(phase):
    a = (phase >> 20) & 0xFFF
    return TABLE[(a + 1024) % 4096], TABLE[a]


def dma_val(k, n):
    """Cyclic DMA buffer of the testbench: marker 0x8000 on I0, Q0 at the last sample."""
    k %= n
    i0, q0, i1, q1 = k * 7 + 1, -k - 1, 1000 + k, 3 * k - 100
    if k == n - 1:
        i0 = q0 = -32768
    return i0, q0, i1, q1


def read_scenario(f):
    """Scenario: tab, slot, rf, burst, direct, pilot, dma; plus set J w0 w1 w2 w3, eq V K I Q,
    burst ... set tf, guard R1 R2; up to the end line."""
    sc = {"tab": [{}, {}, {}], "slot": {}, "rf": {}, "bursts": [], "direct": 0, "pil": (0, 0), "dma_n": 0,
          "sets": {j: [0x7FFF0000, 0, 0x7FFF0000, 0] for j in range(16)},
          "eq": [[(131071, 0)] + [(0, 0)] * 7 for _ in range(2)], "guards": []}
    for line in f.read_text().splitlines():
        m = line.split()
        if not m:
            continue
        if m[0] == "end":
            break
        v = [int(x) for x in m[1:]]
        if m[0] == "tab":
            sel, adr, hi, lo = v
            sc["tab"][sel][adr] = (hi, lo) if sel == 0 else ((hi & 0xFFFF) << 16) | (lo & 0xFFFF)
        elif m[0] == "slot":
            sc["slot"][v[0]] = [x & 0xFFFFFFFF for x in v[1:]]
        elif m[0] == "rf":
            sc["rf"][v[0]] = v[1:]
        elif m[0] == "burst":
            keys = ("t", "np", "prib", "pril", "pwb", "pwl", "slot", "mask", "pil", "chain", "amp")
            r = dict(zip(keys, v))
            r["set"], r["tf"] = (v[11], v[12]) if len(v) > 11 else (0, 0)
            r["num"] = len(sc["bursts"])
            sc["bursts"].append(r)
        elif m[0] == "direct":
            sc["direct"] = v[0]
        elif m[0] == "pilot":
            sc["pil"] = (v[0] & 0xFFFFFFFF, v[1])
        elif m[0] == "dma":
            sc["dma_n"] = v[0]
        elif m[0] == "set":
            sc["sets"][v[0]] = [x & 0xFFFFFFFF for x in v[1:]]
        elif m[0] == "eq":
            sc["eq"][v[0]][v[1]] = (v[2], v[3])
        elif m[0] == "guard":
            sc["guards"].append((v[0], v[1]))
    return sc


def sequencer(sc, n0, n1):
    """Signal of the burst sequencer (before the channel chain), for dates n0 to n1 - 1 (relative):
    {n: (i0, q0, i1, q1)}, and the envelopes {n: (env1, env2, burst)}."""
    tx = {}
    env = {}
    pri, pw = sc["tab"][1], sc["tab"][2]
    pil_inc, pil_gain = sc["pil"]
    dma_ptr = 0
    for r in sorted(sc["bursts"], key=lambda r: r["t"]):
        w = sc["slot"][r["slot"]]
        typ = w[0] & 7
        t = r["t"]
        for k in range(r["np"]):
            ipri = (r["prib"] + k % r["pril"]) % 1024
            ipw = (r["pwb"] + k % r["pwl"]) % 1024
            dpri, dpw = pri[ipri], pw[ipw]
            if typ == 4 and (w[0] >> 8) & 1:
                dma_ptr = 0                      # stream re-aligned on the marker at the start of the pulse
            phase, freq = 0, w[1]
            for j in range(dpri):
                n = t + j
                g = j < dpw
                env[n] = (g and r["mask"] & 1, g and r["mask"] & 2, True)
                if not g:
                    continue
                if typ in (0, 1, 2):
                    yi, yq = sine(phase)
                    phase = (phase + freq) & 0xFFFFFFFF
                    if typ == 1:
                        freq = (freq + w[2]) & 0xFFFFFFFF
                    if typ == 2 and BARKER13[(j // (w[2] & 0xFFFF)) % 13] == "0":
                        yi, yq = -yi, -yq
                    v = (yi, yq, yi, yq)
                elif typ == 3:
                    v = []
                    for d in (w[2], w[3]):
                        base, lm1, wrap = d & 0x7FFF, (d >> 15) & 0x7FFF, d >> 31
                        if not wrap and j > lm1:
                            v += [0, 0]
                        else:
                            v += list(sc["tab"][0].get((base + j % (lm1 + 1)) & 0x7FFF, (0, 0)))
                    v = tuple(v)
                else:
                    v = dma_val(dma_ptr, sc["dma_n"])
                    dma_ptr += 1
                v = [round_sat(x * r["amp"]) for x in v]
                if r["pil"]:
                    pi, pq = sine((n - r["t"]) * pil_inc & 0xFFFFFFFF)
                    v = [sat16(v[0] + round_sat(pil_gain * pi)), sat16(v[1] + round_sat(pil_gain * pq)),
                         sat16(v[2] + round_sat(pil_gain * pi)), sat16(v[3] + round_sat(pil_gain * pq))]
                m = r["mask"]
                tx[n] = (v[0] if m & 1 else 0, v[1] if m & 1 else 0, v[2] if m & 2 else 0, v[3] if m & 2 else 0)
            if typ == 4 and (w[0] >> 8) & 1:
                dma_ptr = 0                      # marker search after the pulse: stream re-aligned
            t += dpri
    return tx, env


def channel(sc, r, k):
    """Weight (I, Q), effective integer delay, filter phase of channel k for burst r."""
    cset = sc["sets"][r["set"]]
    w, d = cset[2 * k], cset[2 * k + 1]
    s = (d >> 8 & 0x3F) + r["tf"]
    return (s16(w >> 16), s16(w)), min(255, (d & 0xFF) + (s >> 6)), s & 0x3F


def weighted(x, w):
    re = x[0] * w[0] - x[1] * w[1]
    im = x[0] * w[1] + x[1] * w[0]
    return round_sat(re), round_sat(im)


def chain(sc, n0, n1, bursts=None):
    """Outputs of both channels for dates n0 to n1 - 1, shifted envelopes; bursts: a subset."""
    sc2 = dict(sc)
    if bursts is not None:
        sc2["bursts"] = bursts
    tx, env = sequencer(sc2, n0, n1)
    # Owner of each sample sent: the burst that covers it
    owner = {}
    for r in sc2["bursts"]:
        pri, t = sc["tab"][1], r["t"]
        duration = sum(pri[(r["prib"] + j % r["pril"]) % 1024] for j in range(r["np"]))
        for n in range(t, t + duration):
            owner[n] = r
    lo, hi = n0 - 300, n1 + 300
    rings = [dict(), dict()]                                   # transmission date -> (I, Q, phase)
    env_d = {}
    for n, v in tx.items():
        r = owner[n]
        e1, e2, burst = env.get(n, (False, False, False))
        for k in range(2):
            if not (e1 if k == 0 else e2):
                continue
            w, d, p = channel(sc, r, k)
            rings[k][n + d] = (*weighted((v[2 * k], v[2 * k + 1]), w), p)
    for n, (e1, e2, burst) in env.items():
        if n in owner:
            r = owner[n]
            if e1:
                env_d.setdefault(n + channel(sc, r, 0)[1], [False, False])[0] = True
            if e2:
                env_d.setdefault(n + channel(sc, r, 1)[1], [False, False])[1] = True
    outputs = {}
    for k in range(2):
        x = np.zeros((hi - lo, 2), dtype=np.int64)
        ph = np.zeros(hi - lo, dtype=np.int64)
        p = 0
        for i, n in enumerate(range(lo, hi)):
            if n in rings[k]:
                x[i] = rings[k][n][:2]
                p = rings[k][n][2]
            ph[i] = p
        # polyphase filter: y[i] = sum c[ph[i]][j] x[i - j]; output date i - GD
        y = np.zeros_like(x)
        for i in range(hi - lo):
            c = POLY[ph[i]]
            seg = np.zeros((16, 2), dtype=np.int64)
            j0 = max(0, i - 15)
            seg[:i - j0 + 1] = x[j0:i + 1][::-1]
            y[i] = [round_sat(int((c * seg[:, 0]).sum()), 17), round_sat(int((c * seg[:, 1]).sum()), 17)]
        y = np.roll(y, -GD, axis=0)
        y[-GD:] = 0
        # complex equalizer
        e = sc["eq"][k]
        z = np.zeros_like(y)
        for i in range(hi - lo):
            re = im = 0
            for j in range(8):
                if i - j < 0:
                    break
                ci, cq = e[j]
                re += int(y[i - j, 0]) * ci - int(y[i - j, 1]) * cq
                im += int(y[i - j, 0]) * cq + int(y[i - j, 1]) * ci
            z[i] = [round_sat(re, 17), round_sat(im, 17)]
        outputs[k] = {n: (int(z[i, 0]), int(z[i, 1])) for i, n in enumerate(range(lo, hi))}
    out = {n: (*outputs[0][n], *outputs[1][n]) for n in range(lo, hi)}
    env_rf = {}
    for n in set(env) | set(env_d):
        burst = env.get(n, (False, False, False))[2]
        g = env.get(n, (False, False, False))
        e = env_d.get(n, [False, False])
        env_rf[n] = (e[0], e[1], burst, burst and not (g[0] or g[1]))
    return out, env_rf


def rf_expected(sc, env, n):
    byte = 0
    for k, (src, pol, adv, dly) in sc["rf"].items():
        if src in (1, 2, 3, 4, 5):
            x = False
            for i in range(n - dly, n + adv + 1):
                e1, e2, burst, frx = env.get(i, (False, False, False, False))
                x |= {1: bool(e1), 2: bool(e2), 3: bool(e1) or bool(e2), 4: burst, 5: frx}[src]
        elif src == 6:
            x = bool(sc["direct"] >> k & 1)
        else:
            x = False
        byte |= (int(x) ^ pol) << k
    return byte


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    d = Path(sys.argv[1])
    sc = read_scenario(d / "wte_scenario.txt")
    lines = [list(map(int, l.split())) for l in (d / "wte_outputs.txt").read_text().splitlines() if l]
    # Absolute dates: the testbench date is on 30 bits; everything is relative to the first line
    ref = lines[0][0]
    rel = lambda x: (x - ref) % M30 if (x - ref) % M30 < M30 // 2 else (x - ref) % M30 - M30
    for r in sc["bursts"]:
        r["t"] = rel(r["t"])
    tx, env = chain(sc, 0, len(lines))
    err_tx = err_rf = 0
    sent = 0
    for l in lines:
        n = rel(l[0])
        exp = tx.get(n, (0, 0, 0, 0))
        if any(abs(a - b) > 1 for a, b in zip(exp, l[1:5])):
            if err_tx < 10:
                print(f"TX n = {n}: {l[1:5]}, expected {list(exp)}")
            err_tx += 1
        if any(l[1:5]):
            sent += 1
        rfe = rf_expected(sc, env, n)
        if rfe != l[5]:
            if err_rf < 10:
                print(f"RF n = {n}: 0x{l[5]:02X}, expected 0x{rfe:02X}")
            err_rf += 1
    exp_sent = len([n for n in tx if any(tx[n]) and 0 <= n < len(lines)])
    # Guards between two bursts with different sets, compared with the sum of the bursts alone
    output = {rel(l[0]): l[1:5] for l in lines}
    err_g = 0
    for a, b in sc["guards"]:
        ra, rb = sc["bursts"][a], sc["bursts"][b]
        alone = [chain(sc, 0, len(lines), [r])[0] for r in (ra, rb)]
        pri = sc["tab"][1]
        end_a = ra["t"] + sum(pri[(ra["prib"] + j % ra["pril"]) % 1024] for j in range(ra["np"]))
        for n in range(end_a - 40, rb["t"] + 300):
            total = [x + y for x, y in zip(alone[0].get(n, (0,) * 4), alone[1].get(n, (0,) * 4))]
            if any(abs(x - y) > 1 for x, y in zip(total, output.get(n, (0,) * 4))):
                if err_g < 5:
                    print(f"guard {a}/{b}, n = {n}: {output.get(n)}, sum of the bursts alone {total}")
                err_g += 1
        print(f"guard between bursts {a} and {b}: {err_g} difference(s) to the sum of the bursts alone")
    ok = err_tx == 0 and err_rf == 0 and err_g == 0 and sent == exp_sent
    print(f"{len(lines)} samples compared, {len(sc['bursts'])} bursts, {sent} samples sent "
          f"(expected {exp_sent}); TX errors {err_tx}, RF errors {err_rf}, guard differences {err_g}")
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

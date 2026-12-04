#!/usr/bin/env python3
"""Bit-exact Python model of rx_bf, compared with the tb_rx_bf testbench.

The testbench writes its inputs (rx_bf_in.txt: date, RX1, RX2), its register writes (rx_bf_regs.txt) and
everything rx_bf produced (rx_bf_out.txt: elements sent to the two DMAs, log, snapshots). The model redoes
the rx_bf chain in fixed point, from the inputs and the writes only, and compares element by element.

Usage: rx_bf_model.py FOLDER [--corrupt N]   (--corrupt: offsets the model by N LSB, to check the check)
Exit code: 0 PASS, 1 FAIL.
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fixed_point_models as fpm  # noqa: E402

K_IN = 320
ADVANCE = 344
GD = (0, 2, 16)            # date of a decimated output = E - GD (E: date of the x1 output presented with it)
DEC = (1, 2, 4)
ADV = (4, 2, 4)            # header armed ADV samples before t_open
D1, D2 = 3, -1             # x2 (x4) output presented at index n: the one of index n + D1 (n + D2)
LAT_V = 14                 # gate output at index n: date n - LAT_V (x1)
GATE_DELAY = 27            # gate decision for index n: COUNTER ~ n + GATE_DELAY
MAGIC = 0x5257
HP = fpm.polyphase_coefs()
HB = fpm.half_band_coefs()[0]

# register offsets (bytes)
R_CTRL, R_OPEN_LO, R_OPEN_HI, R_DUR, R_FLAGS, R_PUSH = 0x04, 0x10, 0x14, 0x18, 0x1C, 0x20
R_CAL, R_SET, R_EQ = 0x80, 0x100, 0x200


def s16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def s18(v):
    v &= 0x3FFFF
    return v - 0x40000 if v & 0x20000 else v


def cmul(ai, aq, wi, wq):
    return fpm.complex_mult(ai, aq, wi, wq)


def poly(x, phase):
    """y[n] = sum_k h[phase(n)][k] x[n-k], phase scalar or per sample."""
    f = fpm.windows(np.asarray(x, dtype=np.int64), fpm.NUM_TAPS)
    c = HP[np.broadcast_to(np.asarray(phase), (len(x),))]
    return fpm.round_sat((c * f).sum(axis=1), fpm.COEF_FRAC)


def equalize(xi, xq, ci, cq):
    fi, fq = fpm.windows(xi, 8), fpm.windows(xq, 8)
    ci, cq = np.asarray(ci), np.asarray(cq)
    re = (fi * ci).sum(axis=1) - (fq * cq).sum(axis=1)
    im = (fi * cq).sum(axis=1) + (fq * ci).sum(axis=1)
    return fpm.round_sat(re, fpm.COEF_FRAC), fpm.round_sat(im, fpm.COEF_FRAC)


def delayed(x, d):
    """x[n - d(n)], zeros before the start."""
    n = np.arange(len(x)) - np.asarray(d)
    return np.where(n >= 0, x[np.maximum(n, 0)], 0)


def half_band(x, outputs):
    """Output of a stage at the indexes outputs: sum h[i] x[n - i]."""
    f = fpm.windows(np.asarray(x, dtype=np.int64), 11)
    return fpm.round_sat((f[outputs] * HB).sum(axis=1), fpm.COEF_FRAC)


class Registers:
    """rx_bf registers as seen by the model."""

    def __init__(self):
        self.cal_w = [0x7FFF0000, 0x7FFF0000]
        self.cal_d = [0, 0]
        self.sets = [[0x7FFF0000, 0, 0x7FFF0000, 0] for _ in range(16)]
        self.eq_i = [[131071] + [0] * 7, [131071] + [0] * 7]
        self.eq_q = [[0] * 8, [0] * 8]
        self.p = {"open": 0, "dur": 0, "flags": 0}


def read_testbench(folder):
    d = Path(folder)
    inp = np.loadtxt(d / "rx_bf_in.txt", dtype=np.int64)
    regs = []
    for line in (d / "rx_bf_regs.txt").read_text().split("\n"):
        c = line.split()
        if c and c[0] == "w":
            regs.append((int(c[1]), (int(c[2]) << 16) | int(c[3]), int(c[4])))
    out = (d / "rx_bf_out.txt").read_text().split("\n")
    return inp, regs, out


def unwrap(dates_lo):
    """64-bit dates from the low 32 bits (increasing, starting near 2^32 - 3000)."""
    d = np.asarray(dates_lo, dtype=np.int64) & 0xFFFFFFFF
    wraps = np.concatenate([[0], np.cumsum(np.diff(d) < 0)])
    return d + (wraps << 32)


def chain(inp, regs):
    """Replayed writes and data chain: rails at the decimation input, decimated outputs."""
    dates = unwrap(inp[:, 0])
    n0 = int(dates[0])
    N = len(dates)
    assert np.all(np.diff(dates) == 1), "inputs not contiguous"
    xi = [inp[:, 1], inp[:, 3]]
    xq = [inp[:, 2], inp[:, 4]]

    def write_date(lo):
        """Writes dated on 32 bits: unwrapped around the inputs."""
        lo &= 0xFFFFFFFF
        cands = [lo + (k << 32) for k in (0, 1)]
        return min(cands, key=lambda c: abs(c - n0 - N // 2) if c >= n0 - 100000 else 1 << 62)

    # Replay the writes: configuration (before the first window), descriptors, CTRL
    e = Registers()
    descr = []        # accepted descriptors (t_open, dur, flags, id, write date)
    rejects = []      # (code, arg)
    ctrl = []         # (date, test pattern, mode, snapshot arming)
    last_id = 0
    for adr, val, t in regs:
        t = write_date(t)
        if adr == R_CTRL:
            ctrl.append((t, (val >> 1) & 1, val & 1, (val >> 6) & 1))
        elif adr == R_OPEN_LO:
            e.p["open"] = (e.p["open"] & ~0xFFFFFFFF) | val
        elif adr == R_OPEN_HI:
            e.p["open"] = (e.p["open"] & 0xFFFFFFFF) | (val << 32)
        elif adr == R_DUR:
            e.p["dur"] = val
        elif adr == R_FLAGS:
            e.p["flags"] = val & 0xFFF
        elif adr == R_PUSH:
            fl, t_open, dur = e.p["flags"], e.p["open"], e.p["dur"]
            mo, r = fl & 3, (fl >> 2) & 3
            if mo == 0 or r == 3 or t_open % DEC[r] or dur % DEC[r] or (dur and dur < 4 * DEC[r]):
                rejects.append((0x84, fl))
            elif t_open < t + ADVANCE - 2:
                rejects.append((0x81, last_id + 1))
            else:
                last_id += 1
                descr.append(dict(t_open=t_open, dur=dur, flags=fl, id=last_id, t_wr=t))
        elif R_CAL <= adr < R_CAL + 16:
            k = (adr - R_CAL) // 8
            if (adr // 4) % 2 == 0:
                e.cal_w[k] = val
            else:
                e.cal_d[k] = val
        elif R_SET <= adr < R_SET + 256:
            e.sets[(adr - R_SET) // 16][((adr - R_SET) // 4) % 4] = val
        elif R_EQ <= adr < R_EQ + 128:
            v, k = (adr - R_EQ) // 64, ((adr - R_EQ) // 8) % 8
            if (adr // 4) % 2 == 0:
                e.eq_i[v][k] = s18(val)
            else:
                e.eq_q[v][k] = s18(val)

    # Correction (registers fixed during the windows)
    y_i, y_q = [], []
    for k in range(2):
        wi, wq = s16(e.cal_w[k] >> 16), s16(e.cal_w[k])
        ai, aq = cmul(xi[k], xq[k], wi, wq)
        dc, pc = e.cal_d[k] & 0xF, (e.cal_d[k] >> 8) & 0x3F
        bi, bq = delayed(ai, dc), delayed(aq, dc)
        ci, cq = poly(bi, pc), poly(bq, pc)
        yi, yq = equalize(ci, cq, e.eq_i[k], e.eq_q[k])
        y_i.append(yi)
        y_q.append(yq)

    # Input parameters P(n): set, mask, raw_cal of the last descriptor with t_open - K_IN <= n
    p_set = np.zeros(N, dtype=np.int64)
    p_msk = np.full(N, 3, dtype=np.int64)
    p_raw = np.ones(N, dtype=np.int64)
    for dsc in descr:
        i = max(0, dsc["t_open"] - K_IN - n0)
        if i < N:
            fl = dsc["flags"]
            p_set[i:] = (fl >> 8) & 15
            p_msk[i:] = (fl >> 5) & 3
            p_raw[i:] = (fl >> 4) & 1

    # Beam: weight, integer delay, polyphase of the set; half-sum
    sets = np.array(e.sets, dtype=np.int64)
    u_i, u_q = [], []
    for k in range(2):
        w = sets[p_set, 2 * k]
        on = (p_msk >> k) & 1
        wi = np.where(on == 1, (((w >> 16) & 0xFFFF) ^ 0x8000) - 0x8000, 0)
        wq = np.where(on == 1, ((w & 0xFFFF) ^ 0x8000) - 0x8000, 0)
        si, sq = cmul(y_i[k], y_q[k], wi, wq)
        dly = sets[p_set, 2 * k + 1]
        ti, tq = delayed(si, dly & 0xFF), delayed(sq, dly & 0xFF)
        ph = (dly >> 8) & 0x3F
        u_i.append(poly(ti, ph))
        u_q.append(poly(tq, ph))
    bm_i, bm_q = fpm.half_sum(u_i[0], u_i[1]), fpm.half_sum(u_q[0], u_q[1])

    # Decimation input: corrected channels y(n - 7) or raw x(n - 14), beam
    rails = []
    for k in range(2):
        rails.append(np.where(p_raw == 1, delayed(y_i[k], 7), delayed(xi[k], 14)))
        rails.append(np.where(p_raw == 1, delayed(y_q[k], 7), delayed(xq[k], 14)))
    rails += [bm_i, bm_q]
    rails = [np.asarray(r, dtype=np.int64) for r in rails]
    # Half-band stages: first stage at odd indexes, second at indexes = 1 (mod 4); a decimated output
    # is presented at the index n of the x1 output that follows it
    idx = dates                                   # index n = input date
    m1 = np.nonzero(idx % 2 == 1)[0]
    m2 = np.nonzero(idx % 4 == 1)[0]
    z1 = [np.zeros(N, dtype=np.int64) for _ in rails]
    z2 = [np.zeros(N, dtype=np.int64) for _ in rails]
    ok1 = np.zeros(N, dtype=bool)
    ok2 = np.zeros(N, dtype=bool)
    p1 = m1[(m1 - D1 >= 0) & (m1 - D1 < N)]
    p2 = m2[(m2 - D2 >= 0) & (m2 - D2 < N) & (m2 >= 20)]
    ok1[p1 - D1] = True
    ok2[p2 - D2] = True
    for k, r in enumerate(rails):
        full = np.zeros(N, dtype=np.int64)
        full[m1] = half_band(r, m1)
        z1[k][p1 - D1] = full[p1]
        f = np.stack([full[p2 - 2 * i] for i in range(11)], axis=1)
        z2[k][p2 - D2] = fpm.round_sat((f * HB).sum(axis=1), fpm.COEF_FRAC)
    return dict(dates=dates, N=N, descr=descr, rejects=rejects, ctrl=ctrl, rails=rails, z1=z1, z2=z2,
                ok1=ok1, ok2=ok2, y_i=y_i, y_q=y_q, xi=xi, xq=xq, bm_i=bm_i, bm_q=bm_q)


def model(inp, regs, corrupt=0):
    """rx_bf gate replayed sample by sample: A and B elements, log, snapshots."""
    c = chain(inp, regs)
    idx, N, descr = c["dates"], c["N"], c["descr"]
    rails, z1, z2, ok1, ok2 = c["rails"], c["z1"], c["z2"], c["ok1"], c["ok2"]
    ctrl = sorted(c["ctrl"])

    def item(r, n):
        src = (rails, z1, z2)[r]
        return [int(src[k][n]) + corrupt for k in range(6)]

    A, B, ev, snaps = [], [], [], []
    queue = [dict(d) for d in descr]
    w = None                 # current window
    armed = None             # armed head (header written)
    last_mode, seq, ci = 0, 0, 0
    pattern, sn_arm, snap = 0, False, None
    for n in range(N):
        E = int(idx[n]) - LAT_V
        t_real = int(idx[n]) + GATE_DELAY             # input date at decision time
        while ci < len(ctrl) and ctrl[ci][0] <= t_real:
            _t, pattern, _mo, arm = ctrl[ci]
            if arm:
                sn_arm = True
            ci += 1
        ok = (True, bool(ok1[n]), bool(ok2[n]))
        head = queue[0] if queue and queue[0]["t_wr"] + 8 <= t_real else None
        opening = False
        if head is not None and armed is head:
            r = (head["flags"] >> 2) & 3
            if E == head["t_open"] + GD[r] and ok[r]:
                opening = True
                fl = head["flags"]
                w = dict(d=head, mode=fl & 3, r=r, cont=head["dur"] == 0,
                         cl=head["t_open"] + head["dur"] + GD[r] - DEC[r])
                if (fl & 3) != last_mode:
                    ev.append((0, 0x01, (fl & 3) | (r << 4), head["t_open"] & 0xFFFFFFFF))
                last_mode = fl & 3
                seq += 1
                queue.pop(0)
                armed = None
                if sn_arm:
                    sn_arm = False
                    snap = dict(id=head["id"], t=head["t_open"], v=[], act=True)
                    snaps.append(snap)
        free = w is None
        if w is not None and ok[w["r"]]:
            it = item(w["r"], n)
            if pattern:
                md = (E - GD[w["r"]]) & 0xFFFFFFFF
                lo, hi = s16(md), s16(md >> 16)
                it = [lo, hi, lo, hi, lo, hi]
            b = it[4:6]
            A.append(b + [0, 0] if w["mode"] == 1 else it[0:4])
            if w["mode"] == 3:
                B.append(b)
            if snap is not None and snap["act"]:
                snap["v"].append(tuple(b))
                if len(snap["v"]) == 8192:
                    snap["act"] = False
            nxt = queue[0] if queue and queue[0]["t_wr"] + 8 <= t_real else None
            if (not w["cont"] and E >= w["cl"]) or \
               (w["cont"] and nxt is not None and E >= nxt["t_open"] + GD[w["r"]] - DEC[w["r"]]):
                w = None
                free = True
        if free and snap is not None and snap["act"] and not opening:
            snap["act"] = False
        head = queue[0] if queue and queue[0]["t_wr"] + 8 <= t_real else None
        if not opening and head is not None:
            r = (head["flags"] >> 2) & 3
            arm_t = head["t_open"] + GD[r] - ADV[r]
            if (armed is None and E > arm_t) or (armed is head and E > head["t_open"] + GD[r]):
                ev.append((1, 0x81, head["id"], None))
                queue.pop(0)
                armed = None
            elif armed is None and E == arm_t and free:
                armed = head
                fl = head["flags"]
                cont = int(head["dur"] == 0)
                h = [(MAGIC << 16) | head["id"],
                     (seq << 16) | (pattern << 12) | (((fl >> 8) & 15) << 8) | (cont << 7) | (fl & 0x7F),
                     head["t_open"] & 0xFFFFFFFF, head["t_open"] >> 32]
                for hw in h:
                    A.append([s16(hw), s16(hw >> 16), s16(hw), s16(hw >> 16)])
                    if (fl & 3) == 3:
                        B.append([s16(hw), s16(hw >> 16)])
    return dict(A=A, B=B, ev=ev, rejects=c["rejects"], snaps=snaps, opened=seq)


def read_outputs(out):
    r = dict(A=[], B=[], E=[], L=[], S=[], C={})
    for line in out:
        c = line.split()
        if not c:
            continue
        if c[0] == "END1":
            break
        if c[0] == "A":
            r["A"].append([int(v) for v in c[1:5]])
        elif c[0] == "B":
            r["B"].append([int(v) for v in c[1:3]])
        elif c[0] == "E":
            r["E"].append(tuple(int(v) for v in c[1:4]) + (int(c[4]) & 0xFFFFFFFF,))
        elif c[0] == "L":
            r["L"].append((int(c[1]) & 0xFFFFFFFF,) + tuple(int(v) for v in c[2:5]))
        elif c[0] == "S":
            r["S"].append(dict(n=int(c[2]), id=int(c[3]), t=int(c[4]) & 0xFFFFFFFF, v=[]))
        elif c[0] == "s":
            r["S"][-1]["v"].append((int(c[1]), int(c[2])))
        elif c[0] == "C":
            r["C"][c[1]] = int(c[2])
    return r


def differences(name, mod, tb):
    n = sum(1 for a, b in zip(mod, tb) if list(a) != list(b)) + abs(len(mod) - len(tb))
    print(f"{name}: model {len(mod)}, testbench {len(tb)}, differences {n}")
    for i, (a, b) in enumerate(zip(mod, tb)):
        if list(a) != list(b):
            print(f"  first difference {name}[{i}]: model {list(a)}, testbench {list(b)}")
            break
    return n


def compare(folder, corrupt=0):
    inp, regs, out = read_testbench(folder)
    m = model(inp, regs, corrupt)
    o = read_outputs(out)
    err = differences("A elements", m["A"], o["A"]) + differences("B elements", m["B"], o["B"])
    # log: MODE_CHANGE (exact date) on channel 0; errors (code, argument) on channel 1
    ev0 = [(c, a, t) for ch, c, a, t in m["ev"] if ch == 0]
    err += differences("MODE_CHANGE", ev0, [(c, a, t) for ch, c, a, t in o["E"] if ch == 0])
    ev1 = sorted([(c, a) for c, a in m["rejects"]] + [(c, a) for ch, c, a, _ in m["ev"] if ch == 1])
    err += differences("errors", ev1, sorted((c, a) for ch, c, a, _ in o["E"] if ch == 1))
    # timebase log: entries of source 4, the same as the event outputs
    l4 = [(c, a) for _ts, src, c, a in o["L"] if src == 4]
    err += differences("log (source 4)", sorted([(c, a) for _, c, a, _t in o["E"]]), sorted(l4))
    err += differences("MODE_CHANGE dates in the log", [(t,) for _, _, t in ev0],
                       [(ts,) for ts, src, c, a in o["L"] if src == 4 and c == 1])
    for k, (sm, sb) in enumerate(zip(m["snaps"], o["S"])):
        if (sm["id"], sm["t"] & 0xFFFFFFFF, len(sm["v"])) != (sb["id"], sb["t"], sb["n"]):
            print(f"snapshot {k + 1}: model id {sm['id']} n {len(sm['v'])}, testbench id {sb['id']} n {sb['n']}")
            err += 1
        err += differences(f"snapshot {k + 1}", sm["v"], sb["v"])
    if len(m["snaps"]) != len(o["S"]):
        print(f"snapshots: model {len(m['snaps'])}, testbench {len(o['S'])}")
        err += 1
    for name, v in (("ita", len(m["A"])), ("itb", len(m["B"]))):
        if o["C"].get(name) != v:
            print(f"counter {name}: testbench {o['C'].get(name)}, model {v}")
            err += 1
    print(f"windows opened: {m['opened']}")
    return err


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("folder")
    p.add_argument("--corrupt", type=int, default=0)
    a = p.parse_args()
    err = compare(a.folder, a.corrupt)
    print("PASS" if err == 0 else "FAIL")
    return 0 if err == 0 else 1


if __name__ == "__main__":
    sys.exit(main())

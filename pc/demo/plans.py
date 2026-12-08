#!/usr/bin/env python3
"""Demonstration plans of the node: each plan emits with the WTE and captures with rx_bf, to show one capability on a
plot (pc/demo/capture.py, then pc/demo/plots.py).

Usage: plans.py -o FOLDER [DEMO...]        (all demos by default; one subfolder per demo: FOLDER/<demo>/plan.toml)

  tone     CW pulse at +1 MHz from the LO on TX2, 200 us; RX1 and RX2 captured (M2)
  chirp    linear chirp of 10 MHz in 20 us on TX2 (pulse compression)
  pulses   burst of 8 CW pulses, PRI 100/130/100/170 us and PW 10/5/20/15 us (stagger), one long RX window
  barker   Barker 13 code (4 samples per chip) from the waveform table, on TX2
  phase    CW on TX1 and TX2, 4 bursts whose channel sets give TX2 a phase of 0, 90, 180, 270 deg; one window each
  delay    chirp on TX1 and TX2, 6 bursts whose channel sets delay TX2 by 0, 0.25, 0.5, 1, 3.7, 10 samples
  beam     CW on TX1 and TX2 together; 12 RX windows of the beam (M1) whose beam sets turn RX2 by 0 to 330 deg
  snr      chirp on TX1 and TX2: one pilot burst at full level, then 4 bursts at each level from -10 to -60 dB (amplitude
           of the burst), one M2 window; the PC estimates the phase RX2 - RX1 on the pilot, then compares the SNR of
           one channel, of the matched filter and of the coherent sum of RX1 and RX2

Timing: samples at fs = 15.625 MSPS. Each burst starts LEAD samples after its RX window opens, so that the window shows
the noise before the pulse, the path delay (about 40 samples on the bench) and the whole pulse.
Cabling on the board: TX1 -> RX1 and TX2 -> RX2 (SMA cables with an attenuator), as in WP01; the TX attenuations are
set with node-ctl (configure). Standard library only.
"""
import argparse
import math
import struct
import sys
from pathlib import Path

FS = 15_625_000
LEAD = 256                                   # window opens LEAD samples before the burst
DEMOS = ("tone", "chirp", "pulses", "barker", "phase", "delay", "beam", "snr")
SNR_LEVELS_DB = (-10, -20, -30, -40, -50, -60)
SNR_REPS = 4


def inc(f):
    return round(f / FS * 2**32) & 0xFFFFFFFF


def us(t):
    return round(t * 1e-6 * FS)


def r16(n):
    return (n + 15) // 16 * 16


def slot_cw(f):
    return [0, inc(f), 0, 0]


def slot_chirp(b, n):
    """Chirp from -B/2 to +B/2 in n samples."""
    return [1, inc(-b / 2), round(b / FS / n * 2**32) & 0xFFFFFFFF, 0]


def slot_table(base, n):
    word = (base & 0x7FFF) | ((n - 1) & 0x7FFF) << 15
    return [3, 0, word, word]                    # same table entry for TX1 and TX2


def base(name, description):
    return {"plan": {"name": name, "description": description, "fs_hz": FS},
            "duty": {"duty_max": 1_000_000, "duty_rate": 65536},
            "watchdog": {"wdg_max": 1_562_500},
            "rf": {"cfg": [[0, 0, 0, 0] for _ in range(8)], "direct": 0},
            "tables": {"pri": [], "pw": []}, "slot": [], "burst": [], "cset": [], "window": [], "bset": []}


def burst(dt, n, pri, pw, slot, channels, amp=16384, cset=0):
    return {"dt": dt, "n": n, "pri": list(pri), "pw": list(pw), "slot": slot, "channels": channels, "pilot": 0,
            "chain": 0, "amp": amp, "cset": cset}


def window(dt, duration, mode="M2", bset=0):
    return {"dt": dt, "duration": r16(duration), "mode": mode, "decim": 1, "raw_cal": 0, "rx_mask": 3, "bset": bset}


def cset(num, phase2=0.0, delay2=0.0):
    return {"num": num, "amp1": 1.0, "phase1_deg": 0.0, "delay1": 0.0, "amp2": 1.0, "phase2_deg": phase2,
            "delay2": delay2}


def barker13(samples_per_chip):
    chips = [1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1]
    return [c for c in chips for _ in range(samples_per_chip)]


def demo(name, folder):
    if name == "tone":
        p = base(name, "CW pulse at +1 MHz on TX2, 200 us")
        pw = us(200)
        p["tables"].update(pri=[pw + 1000], pw=[pw])
        p["slot"].append({"num": 0, "words": slot_cw(1e6)})
        p["burst"].append(burst(LEAD, 1, (0, 1), (0, 1), 0, 2))
        p["window"].append(window(0, pw + 2 * LEAD))
    elif name == "chirp":
        p = base(name, "linear chirp of 10 MHz in 20 us on TX2")
        pw = us(20)
        p["tables"].update(pri=[4 * pw], pw=[pw])
        p["slot"].append({"num": 0, "words": slot_chirp(10e6, pw)})
        p["burst"].append(burst(LEAD, 1, (0, 1), (0, 1), 0, 2))
        p["window"].append(window(0, pw + 2 * LEAD))
    elif name == "pulses":
        p = base(name, "8 CW pulses, PRI 100/130/100/170 us, PW 10/5/20/15 us")
        pri, pw = [us(x) for x in (100, 130, 100, 170)], [us(x) for x in (10, 5, 20, 15)]
        p["tables"].update(pri=pri, pw=pw)
        p["slot"].append({"num": 0, "words": slot_cw(1e6)})
        p["burst"].append(burst(LEAD, 8, (0, 4), (0, 4), 0, 2))
        p["window"].append(window(0, 2 * sum(pri) + 2 * LEAD))
    elif name == "barker":
        p = base(name, "Barker 13 code, 4 samples per chip, from the waveform table, on TX2")
        code = barker13(4)
        (folder / "waveforms.iq").write_bytes(b"".join(struct.pack("<hh", 16000 * c, 0) for c in code))
        p["tables"].update(pri=[4 * len(code)], pw=[len(code)], waveforms="waveforms.iq")
        p["slot"].append({"num": 0, "words": slot_table(0, len(code))})
        p["burst"].append(burst(LEAD, 1, (0, 1), (0, 1), 0, 2, amp=32767))
        p["window"].append(window(0, len(code) + 2 * LEAD))
    elif name == "phase":
        p = base(name, "CW on TX1 and TX2, TX2 turned by 0, 90, 180, 270 deg by the channel sets")
        pw, step = 1000, 3000
        p["tables"].update(pri=[step], pw=[pw])
        p["slot"].append({"num": 0, "words": slot_cw(1e6)})
        for k, ph in enumerate((0, 90, 180, 270)):
            p["cset"].append(cset(k, phase2=ph))
            p["burst"].append(burst(k * step + LEAD, 1, (0, 1), (0, 1), 0, 3, cset=k))
            p["window"].append(window(k * step, pw + 2 * LEAD))
    elif name == "delay":
        p = base(name, "chirp of 10 MHz on TX1 and TX2, TX2 delayed by 0 to 10 samples by the channel sets")
        pw, step = 512, 2000
        p["tables"].update(pri=[step], pw=[pw])
        p["slot"].append({"num": 0, "words": slot_chirp(10e6, pw)})
        for k, d in enumerate((0.0, 0.25, 0.5, 1.0, 3.7, 10.0)):
            p["cset"].append(cset(k, delay2=d))
            p["burst"].append(burst(k * step + LEAD, 1, (0, 1), (0, 1), 0, 3, cset=k))
            p["window"].append(window(k * step, pw + 2 * LEAD))
    elif name == "beam":
        p = base(name, "CW on TX1 and TX2; RX beam (M1) with RX2 turned by 0 to 330 deg by the beam sets")
        n_win, dur, gap = 12, 400, 352               # gap: rx_bf needs 350 samples between windows of other sets
        total = n_win * (dur + gap) + 2 * LEAD
        p["tables"].update(pri=[total + 1000], pw=[total])
        p["slot"].append({"num": 0, "words": slot_cw(1e6)})
        p["burst"].append(burst(0, 1, (0, 1), (0, 1), 0, 3))
        for k in range(n_win):
            p["bset"].append({"num": k, "amp1": 1.0, "phase1_deg": 0.0, "delay1": 0.0, "amp2": 1.0,
                              "phase2_deg": 30.0 * k - (360.0 if 30 * k > 180 else 0.0), "delay2": 0.0})
            p["window"].append(window(2 * LEAD + k * (dur + gap), dur, mode="M1", bset=k))
    elif name == "snr":
        p = base(name, "chirp of 10 MHz in 20 us on TX1 and TX2: pilot burst at full level, then 4 bursts at each level "
                       "from -10 to -60 dB; one M2 window (SNR gain of the matched filter and of the coherent sum)")
        pw, step = us(20), 800
        p["tables"].update(pri=[step], pw=[pw])
        p["slot"].append({"num": 0, "words": slot_chirp(10e6, pw)})
        p["cset"].append(cset(0))
        levels = [0] + [lv for lv in SNR_LEVELS_DB for _ in range(SNR_REPS)]
        for k, lv in enumerate(levels):
            p["burst"].append(burst(LEAD + k * step, 1, (0, 1), (0, 1), 0, 3, amp=round(16384 * 10 ** (lv / 20))))
        p["window"].append(window(0, len(levels) * step + 2 * LEAD))
    else:
        raise ValueError(name)
    for key in ("cset", "window", "bset"):
        if not p[key]:
            del p[key]
    return p


def toml_value(v):
    if isinstance(v, str):
        return f'"{v}"'
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, float):
        return repr(v)
    if isinstance(v, (list, tuple)):
        return "[" + ", ".join(toml_value(x) for x in v) + "]"
    return str(v)


def write_toml(path, plan):
    lines = []
    for sec in ("plan", "duty", "watchdog", "rf", "tables"):
        lines.append(f"[{sec}]")
        lines += [f"{k} = {toml_value(v)}" for k, v in plan[sec].items()]
        lines.append("")
    for sec in ("slot", "cset", "bset", "burst", "window"):
        for d in plan.get(sec, []):
            lines.append(f"[[{sec}]]")
            lines += [f"{k} = {toml_value(v)}" for k, v in d.items()]
            lines.append("")
    Path(path).write_text("\n".join(lines), encoding="utf-8")


def duration(p):
    pri = p["tables"]["pri"]
    tx = max(b["dt"] + sum(pri[b["pri"][0] + k % b["pri"][1]] for k in range(b["n"])) for b in p["burst"])
    rx = max((w["dt"] + w["duration"] for w in p.get("window", [])), default=0)
    return max(tx, rx)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-o", "--output", type=Path, required=True)
    ap.add_argument("demos", nargs="*", help=f"among {', '.join(DEMOS)} (default: all)")
    a = ap.parse_args()
    unknown = [d for d in a.demos if d not in DEMOS]
    if unknown:
        ap.error(f"unknown demo(s): {', '.join(unknown)}")
    for name in a.demos or DEMOS:
        d = a.output / name
        d.mkdir(parents=True, exist_ok=True)
        p = demo(name, d)
        write_toml(d / "plan.toml", p)
        n = duration(p)
        print(f"{d}/plan.toml: {p['plan']['description']}; {len(p['burst'])} burst(s), "
              f"{len(p.get('window', []))} RX window(s), {n} samples ({n / FS * 1e3:.3f} ms)")
    return 0


if __name__ == "__main__":
    sys.exit(main())

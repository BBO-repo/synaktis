#!/usr/bin/env python3
"""Node TX Waveform & Timing Engine (WTE): registers of the tx_wte block through UIO, plans and tests.

Usage: tx_wte.py COMMAND [options]

  status                                          decoded registers, counter invariant
  config [--mode bypass|wte] [--tag 0|1] [--wdg N] [--duty-max N] [--duty-window N] [--reset] [--flush]
         [--align] [--ack]
  dac [--source dma|dds]                          data source of the ADI DAC core (4 channels)
  rf [--output K --src S --pol P --advance A --delay D] [--direct X]
                                                  RF outputs (source, polarity, advance, delay)
  log                                             timebase log with the WTE codes, sorted
  plan FOLDER [-o OUT] [--mode txrx|tx|rx] [--repeat R] [--in S] [--atten DB] [--n-samples N]
                                                  loads the plan FOLDER/plan.toml and runs it R times
  continuous [--prf HZ] [--pw SAMPLES] [--pulses N] [--duration S]
                                                  chained bursts without a gap, one descriptor per burst
  modes -o OUT --reference FOLDER --plan FOLDER [--n N]
                                                  N mode changes, each followed by a reference phase measurement
  cset [--num J --amp1 A --phase1 DEG --delay1 D --amp2 A --phase2 DEG --delay2 D [--rotation]]
                                                  channel sets (Q1.15 weights, integer and fractional delay)
  eq [--channel V --coefs I0,Q0,I1,Q1,...] [--identity]
                                                  equalizers (8 complex Q1.17 coefficients per channel)
  cross -o OUT [--atten DB] [--n-samples N]       chirp on TX1 and TX2, untagged capture of both channels in the
                                                  middle of a long burst (direct then crossed cables)

plan: PRI, PW and waveform tables, slots, pilot, duty cycle, RF outputs, channel sets, equalizers, then at each
repetition the bursts of the plan at t_base = COUNTER + in × fs (+ 0 to 1 ms). Mode txrx: bursts and capture of
the window [t_base - margin, end + margin], RX1 tagged with COUNTER; tx: bursts only (no RX buffer open); rx:
capture only, WTE in wte mode without descriptor (TX outputs at 0). Writes OUT/config.toml, rx_KK.iq (int16 I1
Q1 I2 Q2), captures.csv, log_KK.csv, edges_KK.csv (evt_in edges timestamped by the timebase) and counters.toml.
If the plan holds a DMA buffer, it is sent as cyclic DMA (libiio) and the WTE re-aligns on its marker before the
bursts.

Plan format (plan.toml):
  [plan] fs_hz, margin_samples, rotation        [watchdog] wdg_max     [duty] duty_max, duty_rate
  [pilot] inc, gain                             [rf] cfg = [[src, pol, advance, delay] x 8], direct
  [tables] pri, pw, waveforms (file of int16 I, Q), dma (file)
  [[slot]] num, words                           [eq] tx1, tx2 = [[I, Q] x 8] in Q1.17
  [[cset]] num, amp1, phase1_deg, delay1, amp2, phase2_deg, delay2
  [[burst]] dt, n, pri = [start, length], pw = [start, length], slot, channels, amp, pilot, chain, cset, t_frac
Channel set weight: w = amp · exp(j (phase - 360 f_LO delay / fs)) if plan.rotation = 1, without the f_LO term
otherwise; each burst carries its channel set and its t_frac (1/64 sample).

plan (except --mode rx) and cross refuse to start while the safety block cuts the WTE (STATUS: safety or
blanking), and return 4 if it cut it during the measurement: the capture would only hold the leakage. cross puts
DUTY_MAX and DUTY_RATE back to their initial value.

Register map: hdl/src/tx_wte.vhd (ID 0x57540300). Standard library, plus libiio for plan, continuous, modes and
cross. Exit codes: 0 OK, 1 block missing or unexpected ID, 2 descriptor refused or capture missed, 4 emission cut
by the safety block.
"""
import argparse
import math
import mmap
import os
import random
import struct
import sys
import time
import tomllib
from pathlib import Path

from sys_timebase import COUNTER, EXPECTED_FS, LOG_LOST, Timebase

ID_EXPECTED = 0x57540300
RX_CHANNELS = 4              # I1 Q1 I2 Q2, int16
MAX_BLOCKS = 200             # DMA blocks read at most for one repetition
TRIES = 3                    # repetitions rescheduled if the window spans two blocks
DDS_SEL = 0x80000418         # REG_CHAN_CNTRL_7 of channel 0 (DAC core), + 0x40 per channel
DATA_SEL = {"dds": 0, "dma": 2}
MODES = ("txrx", "tx", "rx")

# register offsets, in bytes
ID, CTRL, STATUS, WDG_MAX = 0x00, 0x04, 0x08, 0x0C
T_START, N_PULSES, PRI_TAB, PW_TAB, WF, AMP, PUSH, LAST_ID = 0x10, 0x18, 0x1C, 0x20, 0x24, 0x28, 0x2C, 0x30
ACCEPTED, EXECUTED, FLUSHED, LATE, FULL, WDG_TRIPS = 0x34, 0x38, 0x3C, 0x40, 0x44, 0x48
LEVEL, QMAX, ADVANCE, PULSES, UNDERRUN, DUTY_TRIPS = 0x4C, 0x50, 0x54, 0x58, 0x5C, 0x60
DUTY_MAX, DUTY_RATE, DUTY_LEVEL, PIL_INC, PIL_GAIN, DMA_MARK = 0x64, 0x68, 0x6C, 0x70, 0x74, 0x78
TAB_ADDR, TAB_DATA, RF_DIRECT, RF_STATE, RF_CFG, SLOT = 0x7C, 0x80, 0x84, 0x88, 0xA0, 0x100
CSET, EQ = 0x200, 0x300
EQ_ID = [[131071, 0]] + [[0, 0]] * 7
DELAY_MAX = 255 + 63 / 64

CODES = {0x01: "TX_START", 0x02: "TX_STOP", 0x81: "LATE_REJECT", 0x82: "QUEUE_FULL", 0x83: "WATCHDOG",
         0x84: "DUTY_TRIP", 0x85: "UNDERRUN", 0x86: "ILK_TRIP", 0x87: "ESTOP", 0x88: "HPA_WDG",
         0x89: "LCLK_FAULT"}
COUNTERS = (("EVT_ACCEPTED", ACCEPTED), ("EVT_EXECUTED", EXECUTED), ("EVT_FLUSHED", FLUSHED),
            ("EVT_LATE", LATE), ("EVT_FULL", FULL), ("WDG_TRIPS", WDG_TRIPS), ("PULSES_EMITTED", PULSES),
            ("UNDERRUN", UNDERRUN), ("DUTY_TRIPS", DUTY_TRIPS), ("QUEUE_LEVEL", LEVEL), ("QUEUE_MAX", QMAX))


class Wte:
    """Registers of the WTE block, 32-bit access through mmap on /dev/uioN."""

    def __init__(self, name="wte"):
        for d in sorted(Path("/sys/class/uio").glob("uio*")):
            if (d / "name").read_text().strip().split("@")[0] == name:
                size = int((d / "maps/map0/size").read_text(), 16)
                fd = os.open(f"/dev/{d.name}", os.O_RDWR | os.O_SYNC)
                self._mm = mmap.mmap(fd, size, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
                os.close(fd)
                self._r = memoryview(self._mm).cast("I")
                break
        else:
            raise OSError(f"no UIO device named {name}")
        ident = self.read(ID)
        if ident != ID_EXPECTED:
            raise OSError(f"ID = 0x{ident:08X}, expected 0x{ID_EXPECTED:08X}"
                          + (" (l_clk missing)" if ident == 0xDEADBEEF else ""))

    def read(self, addr):
        return self._r[addr // 4]

    def write(self, addr, val):
        self._r[addr // 4] = val & 0xFFFFFFFF

    def ctrl(self, bits):
        """Writes CTRL, keeping the mode and the tagging (bits 1:0)."""
        self.write(CTRL, (self.read(CTRL) & 0x3) | bits)

    def table(self, sel, addr, words):
        """sel: 0 waveforms (words I << 16 | Q), 1 PRI, 2 PW; the address auto-increments."""
        self.write(TAB_ADDR, sel << 16 | addr)
        for m in words:
            self.write(TAB_DATA, m)

    def slot(self, num, words):
        for k, m in enumerate(words):
            self.write(SLOT + 16 * num + 4 * k, m)

    def rf(self, k, src, pol, advance, delay):
        self.write(RF_CFG + 4 * k, delay << 16 | advance << 8 | pol << 3 | src)

    def cset(self, num, words):
        """words: TX1 weight (I << 16 | Q), TX1 delay (frac << 8 | integer), TX2 weight, TX2 delay."""
        for k, m in enumerate(words):
            self.write(CSET + 16 * num + 4 * k, m)

    def eq(self, channel, coefs):
        """coefs: 8 pairs (I, Q) in Q1.17."""
        for k, (ci, cq) in enumerate(coefs):
            self.write(EQ + 64 * channel + 8 * k, ci)
            self.write(EQ + 64 * channel + 8 * k + 4, cq)

    def read_eq(self, channel):
        s18 = lambda v: (v & 0x3FFFF) - (1 << 18) if v & 0x20000 else v & 0x3FFFF
        return [(s18(self.read(EQ + 64 * channel + 8 * k)), s18(self.read(EQ + 64 * channel + 8 * k + 4)))
                for k in range(8)]

    def burst(self, t_start, n, pri, pw, slot, channels, amp, pilot=0, chain=0, cset=0, t_frac=0):
        """Writes a burst descriptor; returns (accepted, number, reason of the refusal)."""
        acc, late, full = self.read(ACCEPTED), self.read(LATE), self.read(FULL)
        self.write(T_START, t_start)
        self.write(T_START + 4, t_start >> 32)
        self.write(N_PULSES, n)
        self.write(PRI_TAB, (pri[1] - 1) << 16 | pri[0])
        self.write(PW_TAB, (pw[1] - 1) << 16 | pw[0])
        self.write(WF, t_frac << 26 | chain << 24 | pilot << 20 | channels << 16 | cset << 8 | slot)
        self.write(AMP, amp)
        self.write(PUSH, 1)
        if self.read(ACCEPTED) != acc:
            return True, self.read(LAST_ID), ""
        if self.read(LATE) != late:
            return False, None, "late"
        if self.read(FULL) != full:
            return False, None, "queue full"
        return False, None, "unknown"

    def counters(self):
        return {name: self.read(addr) for name, addr in COUNTERS}


def phy_sysfs():
    for d in Path("/sys/bus/iio/devices").glob("iio:device*"):
        if (d / "name").read_text().strip() == "ad9361-phy":
            return d
    raise OSError("no IIO device ad9361-phy")


def actual_fs():
    return int((phy_sysfs() / "in_voltage_sampling_frequency").read_text())


def lo_tx():
    return int((phy_sysfs() / "out_altvoltage1_TX_LO_frequency").read_text())


def weight_word(amp, phase_deg):
    """Q1.15 weight: I on 31:16, Q on 15:0; amplitude 0 to 1."""
    i = max(-32768, min(32767, round(32767 * amp * math.cos(math.radians(phase_deg)))))
    q = max(-32768, min(32767, round(32767 * amp * math.sin(math.radians(phase_deg)))))
    return (i & 0xFFFF) << 16 | (q & 0xFFFF)


def delay_word(delay):
    """Delay in samples (0 to 255 + 63/64), rounded to 1/64: fraction on 13:8, integer on 7:0."""
    if not 0 <= delay <= DELAY_MAX:
        raise ValueError(f"delay {delay} outside 0 to {DELAY_MAX}")
    t = round(delay * 64)
    return (t % 64) << 8 | t // 64


def cset_words(j, lo, fs, rotation):
    """Words of the channel set j (dictionary of the plan); carrier rotation -360 f_LO delay / fs if asked."""
    words = []
    for v in (1, 2):
        r = round(j[f"delay{v}"] * 64) / 64
        phase = j[f"phase{v}_deg"] - (360 * lo * r / fs if rotation else 0)
        words += [weight_word(j[f"amp{v}"], phase), delay_word(j[f"delay{v}"])]
    return words


def dds_debugfs():
    for d in Path("/sys/bus/iio/devices").glob("iio:device*"):
        if (d / "name").read_text().strip() == "cf-ad9361-dds-core-lpc":
            return Path("/sys/kernel/debug/iio") / d.name / "direct_reg_access"
    raise OSError("no IIO device cf-ad9361-dds-core-lpc")


def read_data_sel(f):
    sel = []
    for v in range(4):
        f.write_text(f"0x{DDS_SEL + 0x40 * v:X}\n")
        sel.append(int(f.read_text().strip(), 0) & 0xF)
    return sel


def write_data_sel(source):
    f = dds_debugfs()
    for v in range(4):
        f.write_text(f"0x{DDS_SEL + 0x40 * v:X} 0x{DATA_SEL[source]:X}\n")
    return read_data_sel(f)


def unwrap_tag(tag, ref):
    """64-bit value nearest to ref whose 32 low bits equal tag."""
    v = (ref & ~0xFFFFFFFF) | tag
    if v > ref + 2**31:
        v -= 2**32
    elif v < ref - 2**31:
        v += 2**32
    return v


def decode_log(entries, fs):
    """[(ts, source, code, name, arg)] sorted by timestamp (the WTE logs at the decision or at the emission)."""
    out = []
    for ts, word in entries:
        src, code, arg = word >> 24, word >> 16 & 0xFF, word & 0xFFFF
        name = CODES.get(code, f"0x{code:02X}") if src == 3 else ("LOG_INJECT" if src == 15 else f"0x{code:02X}")
        out.append((ts, src, code, name, arg))
    return sorted(out)


def plan_duration(p):
    pri = p["tables"]["pri"]
    return max(b["dt"] + sum(pri[b["pri"][0] + k % b["pri"][1]] for k in range(b["n"])) for b in p["burst"])


def load_plan(w, d):
    """Loads the plan of folder d into the WTE; returns (plan, bytes of the DMA buffer or None)."""
    p = tomllib.loads((d / "plan.toml").read_text(encoding="utf-8"))
    w.write(WDG_MAX, p["watchdog"]["wdg_max"])
    w.write(DUTY_MAX, p["duty"]["duty_max"])
    w.write(DUTY_RATE, p["duty"]["duty_rate"])
    w.write(PIL_INC, p["pilot"]["inc"])
    w.write(PIL_GAIN, p["pilot"]["gain"] & 0xFFFF)
    for k, (src, pol, adv, dl) in enumerate(p["rf"]["cfg"]):
        w.rf(k, src, pol, adv, dl)
    w.write(RF_DIRECT, p["rf"]["direct"])
    w.table(1, 0, p["tables"]["pri"])
    w.table(2, 0, p["tables"]["pw"])
    if "waveforms" in p["tables"]:
        q = (d / p["tables"]["waveforms"]).read_bytes()
        w.table(0, 0, [(i & 0xFFFF) << 16 | (v & 0xFFFF) for i, v in struct.iter_unpack("<hh", q)])
    for s in p["slot"]:
        w.slot(s["num"], s["words"])
    eq = p.get("eq", {})
    for v in (0, 1):
        w.eq(v, eq.get(f"tx{v + 1}", EQ_ID))
    lo, fs = lo_tx(), actual_fs()
    for j in p.get("cset", []):
        w.cset(j["num"], cset_words(j, lo, fs, p["plan"].get("rotation", 0)))
    dma = (d / p["tables"]["dma"]).read_bytes() if "dma" in p["tables"] else None
    return p, dma


def push_plan(w, p, t_base):
    """Writes the bursts of the plan at t_base; returns the list of their numbers, or None if one is refused."""
    nums = []
    for b in p["burst"]:
        ok, num, reason = w.burst(t_base + b["dt"], b["n"], b["pri"], b["pw"], b["slot"], b["channels"],
                                  b["amp"], b["pilot"], b["chain"], b.get("cset", 0), b.get("t_frac", 0))
        if not ok:
            print(f"burst refused ({reason})", file=sys.stderr)
            return None
        nums.append(num)
    return nums


def is_cut(w, when):
    """True (with a message) if the safety block cuts the WTE: STATUS safety or blanking."""
    st = w.read(STATUS)
    if not st >> 6 & 0x3:
        return False
    print(f"tx_wte: emission cut {when} (STATUS 0x{st:X}: safety {st >> 6 & 1}, blanking {st >> 7 & 1}); "
          "see sys_safety.py status, clear the causes, then measure again", file=sys.stderr)
    return True


def set_atten(db, channel=1):
    f = phy_sysfs() / f"out_voltage{channel}_hardwaregain"
    f.write_text(f"{-db}\n")
    return -float(f.read_text().split()[0])


def cmd_status(w, a):
    c, st = w.read(CTRL), w.read(STATUS)
    print(f"ID            = 0x{w.read(ID):08X}")
    print(f"CTRL          = 0x{c:X}: mode {'wte' if c & 1 else 'bypass'}, RX1 tagging {c >> 1 & 1}")
    print(f"STATUS        = 0x{st:X}: burst {st & 1}, queue empty {st >> 1 & 1}, queue full {st >> 2 & 1}, "
          f"emitting {st >> 3 & 1}, DMA ready {st >> 4 & 1}, searching {st >> 5 & 1}, safety {st >> 6 & 1}, "
          f"blanking {st >> 7 & 1}; latched: late {st >> 8 & 1}, queue full {st >> 9 & 1}, "
          f"watchdog {st >> 10 & 1}, underrun {st >> 11 & 1}, duty cycle {st >> 12 & 1}")
    for name, addr in (("WDG_MAX", WDG_MAX), ("ADVANCE", ADVANCE), ("DUTY_MAX", DUTY_MAX), ("DUTY_RATE", DUTY_RATE),
                       ("DUTY_LEVEL", DUTY_LEVEL), ("PILOT_INC", PIL_INC), ("PILOT_GAIN", PIL_GAIN),
                       ("LAST_ID", LAST_ID)):
        print(f"{name:<13} = {w.read(addr)}")
    print(f"DMA_MARK      = 0x{w.read(DMA_MARK):08X}")
    n = w.counters()
    for name, v in n.items():
        print(f"{name:<14}= {v}")
    print(f"RF_DIRECT     = 0x{w.read(RF_DIRECT):02X}, RF_STATE = 0x{w.read(RF_STATE):02X}")
    ok = n["EVT_ACCEPTED"] == n["EVT_EXECUTED"] + n["EVT_FLUSHED"] + n["QUEUE_LEVEL"]
    print(f"invariant     : {n['EVT_ACCEPTED']} = {n['EVT_EXECUTED']} + {n['EVT_FLUSHED']} + "
          f"{n['QUEUE_LEVEL']} " + ("OK" if ok else "MISMATCH"))
    return 0


def cmd_config(w, a):
    c = w.read(CTRL) & 0x3
    if a.mode is not None:
        c = (c & ~1) | (a.mode == "wte")
    if a.tag is not None:
        c = (c & ~2) | a.tag << 1
    if a.wdg is not None:
        w.write(WDG_MAX, a.wdg)
    if a.duty_max is not None:
        w.write(DUTY_MAX, a.duty_max)
    if a.duty_window is not None:
        w.write(DUTY_RATE, min(65536, round(65536 * w.read(DUTY_MAX) / a.duty_window)))
    w.write(CTRL, c | (0x10 if a.reset else 0) | (0x20 if a.flush else 0) | (0x40 if a.align else 0)
            | (0x80 if a.ack else 0))
    c = w.read(CTRL)
    print(f"mode {'wte' if c & 1 else 'bypass'}, RX1 tagging {c >> 1 & 1}, WDG_MAX = {w.read(WDG_MAX)}, "
          f"DUTY_MAX = {w.read(DUTY_MAX)}, DUTY_RATE = {w.read(DUTY_RATE)} ({w.read(DUTY_RATE) / 655.36:.2f} %)"
          + (", counters reset" if a.reset else "") + (", queue flushed" if a.flush else "")
          + (", searching the DMA marker" if a.align else "") + (", duty-cycle cut cleared" if a.ack else ""))
    return 0


def cmd_dac(w, a):
    sel = write_data_sel(a.source) if a.source else read_data_sel(dds_debugfs())
    names = {v: k for k, v in DATA_SEL.items()}
    print("DAC_DDS_SEL of channels 0 to 3: " + ", ".join(f"{s} ({names.get(s, '?')})" for s in sel))
    return 0 if a.source is None or all(s == DATA_SEL[a.source] for s in sel) else 1


def cmd_rf(w, a):
    if a.output is not None:
        w.rf(a.output, a.src, a.pol, a.advance, a.delay)
    if a.direct is not None:
        w.write(RF_DIRECT, a.direct)
    names = ("zero", "TX1 envelope", "TX2 envelope", "TX1 or TX2", "burst", "RX window", "direct", "zero")
    for k in range(8):
        v = w.read(RF_CFG + 4 * k)
        print(f"rf_out[{k}]: source {v & 7} ({names[v & 7]}), polarity {v >> 3 & 1}, advance {v >> 8 & 0xFF}, "
              f"delay {v >> 16 & 0xFF}")
    print(f"RF_DIRECT = 0x{w.read(RF_DIRECT):02X}, RF_STATE = 0x{w.read(RF_STATE):02X}")
    return 0


def cmd_log(w, a):
    tb = Timebase()
    fs = tb.read(EXPECTED_FS)
    entries = decode_log(tb.log(), fs)
    for ts, src, code, name, arg in entries:
        print(f"{ts:>20} {ts / fs:14.6f} s  src {src:>2} {name:<12} {'error' if code & 0x80 else 'info':<5} "
              f"code=0x{code:02X} arg={arg}")
    print(f"{len(entries)} entries, sorted by timestamp; LOG_LOST = {tb.read(LOG_LOST)}")
    return 0


def start_dma(ctx, data):
    """Cyclic DMA buffer (libiio); returns the buffer (to be kept alive during the emission)."""
    import iio
    tx = ctx.find_device("cf-ad9361-dds-core-lpc")
    for i in range(4):
        tx.find_channel(f"voltage{i}", True).enabled = True
    buf = iio.Buffer(tx, len(data) // 8, True)
    buf.write(bytearray(data))
    buf.push()
    return buf


def cmd_plan(w, a):
    import iio

    tb = Timebase()
    fs = actual_fs()
    if a.mode != "rx" and is_cut(w, "before the plan"):
        return 4
    p, dma = load_plan(w, a.folder)
    margin = p["plan"]["margin_samples"]
    duration = plan_duration(p)
    a.output.mkdir(parents=True, exist_ok=True)
    atten = set_atten(a.atten) if a.atten is not None else None
    ctx = iio.LocalContext()
    buf_tx = None
    if dma is not None:
        buf_tx = start_dma(ctx, dma)
        time.sleep(0.1)
    if any(s != DATA_SEL["dma"] for s in write_data_sel("dma")):
        print("tx_wte: the DAC core does not read the DMA", file=sys.stderr)
        return 1
    ctrl0 = w.read(CTRL) & 0x3
    w.write(CTRL, 0x3 | 0x10 | (0x40 if dma is not None else 0))   # wte, tagging, reset, marker search
    time.sleep(0.01)
    (a.output / "config.toml").write_text(
        "[plan]\n"
        f"folder = \"{a.folder}\"\nmode = \"{a.mode}\"\nfs_hz = {fs}\nduration_samples = {duration}\n"
        f"margin_samples = {margin}\nadvance = {w.read(ADVANCE)}\n"
        f"atten_tx2_db = {atten if atten is not None else 'nan'}\nlo_tx_hz = {lo_tx()}\n"
        f"repeat = {a.repeat}\nin_s = {a.in_s!r}\n", encoding="utf-8")
    (a.output / "plan.toml").write_text((a.folder / "plan.toml").read_text(encoding="utf-8"), encoding="utf-8")
    csv = open(a.output / "captures.csv", "w", encoding="utf-8")
    csv.write("k,t_base,window,n,first_id,last_id\n")
    tb.log()
    tb.events()
    buf = None
    if a.mode != "tx":
        rx = ctx.find_device("cf-ad9361-lpc")
        for i in range(RX_CHANNELS):
            rx.find_channel(f"voltage{i}", False).enabled = True
        buf = iio.Buffer(rx, a.n_samples, False)
    code = 0
    try:
        for k in range(a.repeat):
            for _ in range(TRIES):
                t_base = tb.read64(COUNTER) + round(a.in_s * fs) + random.randrange(round(fs / 1000))
                nums = [0]
                if a.mode != "rx":
                    nums = push_plan(w, p, t_base)
                    if nums is None:
                        return 2
                w0, w1 = t_base - margin, t_base + duration + margin
                seg = None
                if buf is not None:
                    for _ in range(MAX_BLOCKS):
                        buf.refill()
                        data = buf.read()
                        lo, hi = struct.unpack_from("<HH", data, 0)
                        d0 = unwrap_tag(hi << 16 | lo, t_base)
                        if d0 > w0:
                            break
                        if d0 + a.n_samples >= w1:
                            seg = data[(w0 - d0) * 2 * RX_CHANNELS:(w1 - d0) * 2 * RX_CHANNELS]
                            break
                while tb.read64(COUNTER) < w1:
                    time.sleep(0.005)
                if buf is None or seg is not None:
                    break
                print(f"repetition {k}: window missed, new try", file=sys.stderr)
            else:
                print(f"repetition {k}: given up after {TRIES} tries", file=sys.stderr)
                code = 2
                continue
            if seg is not None:
                (a.output / f"rx_{k:02d}.iq").write_bytes(seg)
            with open(a.output / f"log_{k:02d}.csv", "w", encoding="utf-8") as f:
                f.write("ts,source,code,name,arg\n")
                for e in decode_log(tb.log(), fs):
                    f.write(",".join(map(str, e)) + "\n")
            with open(a.output / f"edges_{k:02d}.csv", "w", encoding="utf-8") as f:
                f.write("ts,input,rising\n")
                for ts, inp, rising in tb.events():
                    f.write(f"{ts},{inp},{rising}\n")
            csv.write(f"{k},{t_base},{w0},{w1 - w0},{nums[0]},{nums[-1]}\n")
            csv.flush()
            print(f"repetition {k}: t_base = {t_base}, bursts {nums[0]} to {nums[-1]}"
                  + (f", {w1 - w0} samples captured" if seg is not None else ", no capture"))
        if a.mode != "rx" and is_cut(w, "during the plan"):
            code = 4
    finally:
        del buf
        n = w.counters()
        n["LOG_LOST"] = tb.read(LOG_LOST)
        (a.output / "counters.toml").write_text("[counters]\n" + "".join(f"{k} = {v}\n" for k, v in n.items()),
                                                encoding="utf-8")
        w.write(CTRL, ctrl0 | 0x20)              # flush, back to the previous mode
        if buf_tx is not None:
            del buf_tx
        csv.close()
    print(", ".join(f"{k} = {v}" for k, v in n.items()))
    return code


def cpu_load():
    """(CPU time of the process, total and idle time of the system), in ticks."""
    t = os.times()
    fields = [int(x) for x in Path("/proc/stat").read_text().split("\n")[0].split()[1:]]
    return t.user + t.system, sum(fields), fields[3] + fields[4]


def cmd_continuous(w, a):
    tb = Timebase()
    fs = actual_fs()
    pri_mean = fs / a.prf
    # two alternating integer PRIs if fs / PRF is not an integer (exact mean over an even number of pulses)
    pri = [int(pri_mean), int(pri_mean) + 1] if pri_mean != int(pri_mean) else [int(pri_mean)]
    n = a.pulses + (a.pulses % 2 if len(pri) == 2 else 0)
    burst_len = sum(pri[k % len(pri)] for k in range(n))
    nb = round(a.duration * fs / burst_len)
    w.table(1, 0, pri)
    w.table(2, 0, [a.pw])
    w.slot(0, [0, round(1e6 / fs * 2**32) & 0xFFFFFFFF, 0, 0])
    w.write(DUTY_MAX, 1_000_000)                 # duty cycle: 100 %, no cut
    w.write(DUTY_RATE, 65536)
    if any(s != DATA_SEL["dma"] for s in write_data_sel("dma")):
        print("tx_wte: the DAC core does not read the DMA", file=sys.stderr)
        return 1
    w.write(CTRL, 0x1 | 0x10)
    tb.log()
    lost0 = tb.read(LOG_LOST)
    t = tb.read64(COUNTER) + round(0.2 * fs)
    t0 = t
    cpu0, tot0, idle0 = cpu_load()
    h0 = time.monotonic()
    entries = 0
    for k in range(nb):
        while w.read(LEVEL) >= 8:
            time.sleep(0.002)
            entries += len(tb.log())
        ok, num, reason = w.burst(t, n, (0, len(pri)), (0, 1), 0, 2, 8192, chain=int(k < nb - 1))
        if not ok:
            print(f"burst {k} refused ({reason})", file=sys.stderr)
            return 2
        t += burst_len
    while tb.read64(COUNTER) < t + round(0.01 * fs):
        time.sleep(0.01)
        entries += len(tb.log())
    cpu1, tot1, idle1 = cpu_load()
    duration = time.monotonic() - h0
    entries += len(tb.log())
    c = w.counters()
    lost = tb.read(LOG_LOST) - lost0
    hz = os.sysconf("SC_CLK_TCK")
    load_proc = (cpu1 - cpu0) / duration
    load_sys = 1 - (idle1 - idle0) / max(1, tot1 - tot0)
    print(f"{nb} bursts of {n} pulses, PRI {pri} (PRF {fs * len(pri) / sum(pri):.3f} Hz), PW {a.pw}, "
          f"from {t0} to {t} ({(t - t0) / fs:.3f} s)")
    print(f"PULSES_EMITTED = {c['PULSES_EMITTED']} (expected {nb * n}), UNDERRUN = {c['UNDERRUN']}, "
          f"EVT_LATE = {c['EVT_LATE']}, LOG_LOST = {lost}, entries read {entries}, QUEUE_MAX = {c['QUEUE_MAX']}")
    print(f"CPU load: process {100 * load_proc:.1f} % of a core, system {100 * load_sys:.1f} % "
          f"(ticks of {1000 / hz:.0f} ms)")
    ok = c["PULSES_EMITTED"] == nb * n and c["UNDERRUN"] == 0 and c["EVT_LATE"] == 0 and lost == 0
    print("PASS" if ok else "FAIL")
    w.ctrl(0x0)
    return 0 if ok else 1


def cmd_modes(w, a):
    """Mode changes, each followed by a reference phase measurement (CW of the reference plan, tagged capture)."""
    a.output.mkdir(parents=True, exist_ok=True)
    ensm = phy_sysfs() / "ensm_mode"
    lines = ["k,mode,ensm,t_base,file\n"]
    for k in range(a.n):
        mode = random.choice(MODES)
        for folder, m, out in ((a.plan, mode, a.output / f"mode_{k:03d}"),
                               (a.reference, "txrx", a.output / f"ref_{k:03d}")):
            b = argparse.Namespace(folder=folder, output=out, mode=m, repeat=1, in_s=0.2, atten=None,
                                   n_samples=1 << 18)
            with open(os.devnull, "w") as null:
                sys.stdout, saved = null, sys.stdout
                try:
                    code = cmd_plan(w, b)
                finally:
                    sys.stdout = saved
            if code:
                print(f"change {k}: failed ({code})", file=sys.stderr)
                return code
        state = ensm.read_text().strip()
        cap = (a.output / f"ref_{k:03d}" / "captures.csv").read_text().splitlines()[1].split(",")
        lines.append(f"{k},{mode},{state},{cap[1]},ref_{k:03d}/rx_00.iq\n")
        print(f"change {k}: mode {mode}, ensm_mode {state}")
    (a.output / "modes.csv").write_text("".join(lines), encoding="utf-8")
    return 0


def cmd_cset(w, a):
    if a.num is not None:
        j = {"amp1": a.amp1, "phase1_deg": a.phase1, "delay1": a.delay1,
             "amp2": a.amp2, "phase2_deg": a.phase2, "delay2": a.delay2}
        w.cset(a.num, cset_words(j, lo_tx(), actual_fs(), a.rotation))
    s16 = lambda v: v - 0x10000 if v & 0x8000 else v
    for n in range(16):
        m = [w.read(CSET + 16 * n + 4 * k) for k in range(4)]
        txt = []
        for v in (0, 1):
            pi, pq = s16(m[2 * v] >> 16), s16(m[2 * v] & 0xFFFF)
            r = m[2 * v + 1]
            txt.append(f"TX{v + 1} weight {pi:+6d} {pq:+6d}j ({math.hypot(pi, pq) / 32767:.4f}, "
                       f"{math.degrees(math.atan2(pq, pi)):+8.3f} deg) delay {r & 0xFF} + {r >> 8 & 0x3F}/64")
        print(f"cset {n:2d}: " + "; ".join(txt))
    return 0


def cmd_eq(w, a):
    if a.identity:
        w.eq(0, EQ_ID)
        w.eq(1, EQ_ID)
    if a.channel is not None:
        c = [int(x) for x in a.coefs.split(",")]
        c += [0] * (16 - len(c))
        w.eq(a.channel, list(zip(c[0::2], c[1::2])))
    for v in (0, 1):
        print(f"equalizer TX{v + 1}: " + ", ".join(f"({i}, {q})" for i, q in w.read_eq(v)))
    return 0


def cmd_cross(w, a):
    """10 MHz chirp (PW 1024, PRI 4096) on TX1 and TX2 for 0.5 s, channel set 0, no tagging; one capture of both
    channels in the middle of the burst (direct cables, then crossed cables)."""
    import iio

    tb = Timebase()
    fs = actual_fs()
    if is_cut(w, "before the burst"):
        return 4
    pri, pw = 4096, 1024
    n_pulses = round(0.5 * fs / pri)
    a.output.mkdir(parents=True, exist_ok=True)
    att = [set_atten(a.atten, v) for v in (0, 1)] if a.atten is not None else [float("nan")] * 2
    w.table(1, 0, [pri])
    w.table(2, 0, [pw])
    w.slot(1, [1, round(-5e6 / fs * 2**32) & 0xFFFFFFFF, round(10e6 / fs / pw * 2**32) & 0xFFFFFFFF, 0])
    w.cset(0, [0x7FFF0000, 0, 0x7FFF0000, 0])
    if any(s != DATA_SEL["dma"] for s in write_data_sel("dma")):
        print("tx_wte: the DAC core does not read the DMA", file=sys.stderr)
        return 1
    duty0 = w.read(DUTY_MAX), w.read(DUTY_RATE)
    w.write(DUTY_MAX, 1_000_000)                 # duty cycle: 100 %, no cut
    w.write(DUTY_RATE, 65536)
    ctrl0 = w.read(CTRL) & 0x3
    w.write(CTRL, 0x1 | 0x10)                    # wte, no tagging, reset
    ctx = iio.LocalContext()
    rx = ctx.find_device("cf-ad9361-lpc")
    for i in range(RX_CHANNELS):
        rx.find_channel(f"voltage{i}", False).enabled = True
    buf = None
    try:
        t0 = tb.read64(COUNTER) + round(0.2 * fs)
        ok, num, reason = w.burst(t0, n_pulses, (0, 1), (0, 1), 1, 3, 16384)
        if not ok:
            print(f"burst refused ({reason})", file=sys.stderr)
            return 2
        while tb.read64(COUNTER) < t0 + round(0.05 * fs):
            time.sleep(0.005)
        # buffer opened during the burst: the DMA starts when it is opened, the blocks read come after
        buf = iio.Buffer(rx, a.n_samples, False)
        buf.refill()
        buf.refill()                             # second block: far from the DMA start
        data = buf.read()
        if tb.read64(COUNTER) > t0 + n_pulses * pri:
            print("tx_wte: capture after the end of the burst", file=sys.stderr)
            return 2
        if is_cut(w, "during the burst"):
            return 4
        (a.output / "rx.iq").write_bytes(data)
    finally:
        if buf is not None:
            del buf
        w.write(CTRL, ctrl0 | 0x20)              # flush, back to the previous mode
        w.write(DUTY_MAX, duty0[0])
        w.write(DUTY_RATE, duty0[1])
    (a.output / "config.toml").write_text(
        f"[cross]\nfs_hz = {fs}\nlo_tx_hz = {lo_tx()}\npri = {pri}\npw = {pw}\npulses = {n_pulses}\n"
        f"t_start = {t0}\nn_samples = {a.n_samples}\natten_db = [{att[0]}, {att[1]}]\n", encoding="utf-8")
    print(f"burst {num}: {n_pulses} pulses from {t0}; {a.n_samples} samples of both channels in {a.output}; "
          f"TX1, TX2 attenuation: {att} dB")
    return 0


def main():
    ap = argparse.ArgumentParser(description="Node TX Waveform & Timing Engine (tx_wte registers)")
    sp = ap.add_subparsers(dest="command", required=True)
    sp.add_parser("status", help="decoded registers").set_defaults(f=cmd_status)
    p = sp.add_parser("config", help="mode, tagging, watchdogs, resets")
    p.add_argument("--mode", choices=("bypass", "wte"))
    p.add_argument("--tag", type=int, choices=(0, 1), help="RX1 replaced by COUNTER")
    p.add_argument("--wdg", type=int, help="maximum pulse duration, in samples")
    p.add_argument("--duty-max", type=int, help="maximum emission of the bucket, in samples")
    p.add_argument("--duty-window", type=int, help="duty-cycle window, in samples")
    p.add_argument("--reset", action="store_true", help="resets the counters and flags")
    p.add_argument("--flush", action="store_true", help="flushes the queue, cuts the emission (immediate)")
    p.add_argument("--align", action="store_true", help="searches the marker of the DMA stream")
    p.add_argument("--ack", action="store_true", help="clears the duty-cycle cut")
    p.set_defaults(f=cmd_config)
    p = sp.add_parser("dac", help="data source of the ADI DAC core")
    p.add_argument("--source", choices=tuple(DATA_SEL))
    p.set_defaults(f=cmd_dac)
    p = sp.add_parser("rf", help="RF outputs")
    p.add_argument("--output", type=int, choices=range(8))
    p.add_argument("--src", type=int, choices=range(8), default=0)
    p.add_argument("--pol", type=int, choices=(0, 1), default=0)
    p.add_argument("--advance", type=int, choices=range(256), default=0, metavar="0-255")
    p.add_argument("--delay", type=int, choices=range(256), default=0, metavar="0-255")
    p.add_argument("--direct", type=lambda s: int(s, 0))
    p.set_defaults(f=cmd_rf)
    sp.add_parser("log", help="sorted log, WTE codes").set_defaults(f=cmd_log)
    p = sp.add_parser("plan", help="loads and runs a plan (FOLDER/plan.toml)")
    p.add_argument("folder", type=Path)
    p.add_argument("-o", "--output", type=Path, default=Path("/tmp/wte_plan"))
    p.add_argument("--mode", choices=MODES, default="txrx")
    p.add_argument("--repeat", type=int, default=1)
    p.add_argument("--in", dest="in_s", type=float, default=0.3, help="lead of t_base over COUNTER (s)")
    p.add_argument("--atten", type=float, help="TX2 attenuation (dB) before the bursts")
    p.add_argument("--n-samples", type=int, default=1 << 20, help="size of a DMA block, in samples")
    p.set_defaults(f=cmd_plan)
    p = sp.add_parser("continuous", help="chained bursts without a gap")
    p.add_argument("--prf", type=float, default=10e3)
    p.add_argument("--pw", type=int, default=156, help="pulse duration, in samples")
    p.add_argument("--pulses", type=int, default=1000, help="pulses per burst")
    p.add_argument("--duration", type=float, default=10.0, help="total duration (s)")
    p.set_defaults(f=cmd_continuous)
    p = sp.add_parser("modes", help="mode changes and reference phase")
    p.add_argument("-o", "--output", type=Path, required=True)
    p.add_argument("--plan", type=Path, required=True, help="plan run in the randomly drawn mode")
    p.add_argument("--reference", type=Path, required=True, help="plan of the phase measurement (txrx)")
    p.add_argument("--n", type=int, default=100)
    p.set_defaults(f=cmd_modes)
    p = sp.add_parser("cset", help="channel sets")
    p.add_argument("--num", type=int, choices=range(16))
    for v in (1, 2):
        p.add_argument(f"--amp{v}", type=float, default=0.5)
        p.add_argument(f"--phase{v}", type=float, default=0.0)
        p.add_argument(f"--delay{v}", type=float, default=0.0)
    p.add_argument("--rotation", action="store_true", help="carrier rotation -360 f_LO delay / fs")
    p.set_defaults(f=cmd_cset)
    p = sp.add_parser("eq", help="equalizers")
    p.add_argument("--channel", type=int, choices=(0, 1))
    p.add_argument("--coefs", default="131071,0")
    p.add_argument("--identity", action="store_true")
    p.set_defaults(f=cmd_eq)
    p = sp.add_parser("cross", help="untagged capture of both channels (direct / crossed cables)")
    p.add_argument("-o", "--output", type=Path, required=True)
    p.add_argument("--atten", type=float, help="TX1 and TX2 attenuation (dB)")
    p.add_argument("--n-samples", type=int, default=1 << 18)
    p.set_defaults(f=cmd_cross)
    a = ap.parse_args()

    try:
        w = Wte()
    except OSError as e:
        print(f"tx_wte: {e}", file=sys.stderr)
        return 1
    return a.f(w, a)


if __name__ == "__main__":
    sys.exit(main())

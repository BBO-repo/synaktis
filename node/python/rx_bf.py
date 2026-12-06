#!/usr/bin/env python3
"""Node local RX beam: rx_bf block, second DMA, snapshot, VITA-49 stream.

Usage: rx_bf.py COMMAND [options]

  status                                          decoded registers, counter invariant
  config [--mode transparent|active] [--pattern 0|1] [--reset] [--flush]
  cal [--channel V --amp A --phase DEG --delay D] [--identity] [--file F.toml]
                                                  per-channel correction (weight, delay 0 to 15 + 63/64)
  bset [--num J --amp1 A --phase1 DEG --delay1 D --amp2 A --phase2 DEG --delay2 D [--rotation]]
                                                  beam sets (Q1.15 weights, delay 0 to 255 + 63/64)
  eq [--channel V --coefs I0,Q0,I1,Q1,...] [--identity]
                                                  RX equalizers (8 complex Q1.17 coefficients per channel)
  log                                             timebase log, sorted (codes of rx_bf, of the WTE)
  capture PLAN -o OUT [--repeat R] [--in S] [--snapshot] [--tag 0|1] [--atten DB]
                                                  windows of the plan, WTE emission if the plan asks for one,
                                                  capture of both DMAs
  stream PLAN -o OUT --duration S [--pc ADDR] [--port P] [--control S] [--samples-per-packet N] [--sid N]
         [--pattern] [--channels 2|4] [--block N] [--no-stop-on-overflow]
                                                  chained continuous windows (segments of the plan, in a loop);
                                                  VITA-49 packets to the PC and / or control blocks

capture: rx_bf active, IIO channels voltage0-1 (plan all in M1) or voltage0-3, second DMA if a window is in M3;
windows at t_base = COUNTER + in × fs (multiple of 16), then a padding window that pushes the last elements out
of util_ad9361_adc_fifo (transfers by 8). Writes OUT/meta.toml (plan, fs, channels, windows: number and t_open),
a_KK.bin (ADI DMA, int16), b_KK.bin (second DMA, int16 I Q), snap_KK.bin (snapshot, int16 I Q), log_KK.csv and
counters_KK.toml.

stream: continuous windows (duration 0) chained, each closed by the next one, segments of the plan run in a loop
for S seconds; the PS reads both DMAs without a stop (ADI DMA through libiio, second DMA through UIO in a ring of
4 slices). --pc: VITA-49 packets (IF data, context, extended context) over UDP. --control S: every S seconds, a
block of both streams at the same positions (ctl_KK_a.bin, ctl_KK_b.bin) to recompute the beam on the PC. Writes
OUT/stream.toml (counters, overflows, rates). OVF_COUNT is read back at each block; at the first overflow before
the end of the data, the stream stops (code 3), unless --no-stop-on-overflow (overflows counted, stream goes on:
tests).

Capture plan (PLAN, TOML):
  [tx] plan = "FOLDER" (plan of tx_wte.py), dt          (optional: WTE emission at t_base + dt)
  [[window]] start, duration, mode = "M1"|"M2"|"M3", decim = 1|2|4, raw_cal, rx_mask, bset
Stream plan: [[segment]] duration_s, mode, decim, raw_cal, rx_mask, bset [, window_s, period_s]
Correction file (cal --file): [rx1] and [rx2], each amp, phase_deg, delay.

Register map: hdl/src/rx_bf.vhd (ID 0x52420100). Standard library, numpy and libiio (capture, stream).
Exit codes: 0 OK, 1 block missing or unexpected ID, 2 descriptor refused or capture missed, 3 overflow, 4 emission
cut by the safety block (measurement refused: clear the causes, then measure again).
"""
import argparse
import math
import mmap
import os
import socket
import struct
import sys
import time
import tomllib
from pathlib import Path

from sys_timebase import COUNTER, EXPECTED_FS, LOG_LOST, OVF_COUNT, TAI, Timebase, decode_entry

ID_EXPECTED = 0x52420100
ID_DMAC = 0x444D4143                   # "DMAC"
K_CTL = 65536                          # elements kept per control block of the stream (--control)
ADVANCE_VAL = 344
K_IN = 320
DEC = (1, 2, 4)
MAGIC = 0x5257
MODES = {"M1": 1, "M2": 2, "M3": 3}

# register offsets of rx_bf, in bytes
ID, CTRL, STATUS, ADVANCE = 0x00, 0x04, 0x08, 0x0C
T_OPEN, DURATION, FLAGS, PUSH, LAST_ID = 0x10, 0x18, 0x1C, 0x20, 0x24
ACCEPTED, DONE, FLUSHED, LATE, FULL, BAD, LEVEL = 0x28, 0x2C, 0x30, 0x34, 0x38, 0x3C, 0x40
OVF_FIFO, OVF_DMA2, ITEMS_A, ITEMS_B = 0x44, 0x48, 0x4C, 0x50
SNAP_T, SNAP_INFO, LAST_WIN = 0x54, 0x5C, 0x60
CAL, BSET, EQ, SNAP = 0x80, 0x100, 0x200, 0x8000
EQ_ID = [[131071, 0]] + [[0, 0]] * 7
COUNTERS = (("EVT_ACCEPTED", ACCEPTED), ("EVT_DONE", DONE), ("EVT_FLUSHED", FLUSHED), ("EVT_LATE", LATE),
            ("EVT_FULL", FULL), ("EVT_BAD", BAD), ("QUEUE_LEVEL", LEVEL), ("OVF_FIFO", OVF_FIFO),
            ("OVF_DMA2", OVF_DMA2), ("ITEMS_A", ITEMS_A), ("ITEMS_B", ITEMS_B))

# axi_dmac (bytes)
D_IDENT, D_CTRL, D_ID, D_SUBMIT, D_FLAGS = 0x00C, 0x400, 0x404, 0x408, 0x40C
D_DEST, D_XLEN, D_DONE = 0x410, 0x418, 0x428


def uio(name, index=0):
    """mmap of the map `index` of the UIO device `name`."""
    for d in sorted(Path("/sys/class/uio").glob("uio*")):
        if (d / "name").read_text().strip().split("@")[0] == name:
            size = int((d / f"maps/map{index}/size").read_text(), 16)
            fd = os.open(f"/dev/{d.name}", os.O_RDWR | os.O_SYNC)
            mm = mmap.mmap(fd, size, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE,
                           offset=index * mmap.PAGESIZE)
            os.close(fd)
            return mm
    raise OSError(f"no UIO device named {name}")


class RxBf:
    """Registers of the rx_bf block, 32-bit access through mmap on /dev/uioN."""

    def __init__(self):
        self._mm = uio("rx_bf")
        self._r = memoryview(self._mm).cast("I")
        ident = self.read(ID)
        if ident != ID_EXPECTED:
            raise OSError(f"ID = 0x{ident:08X}, expected 0x{ID_EXPECTED:08X}"
                          + (" (l_clk missing)" if ident == 0xDEADBEEF else ""))

    def read(self, addr):
        return self._r[addr // 4]

    def write(self, addr, val):
        self._r[addr // 4] = val & 0xFFFFFFFF

    def ctrl(self, bits):
        """Writes CTRL, keeping the mode and the test pattern (bits 1:0)."""
        self.write(CTRL, (self.read(CTRL) & 0x3) | bits)

    def window(self, t_open, duration, mode, decim, raw_cal=1, rx_mask=3, bset=0):
        """Pushes a window descriptor; returns (accepted, number, reason)."""
        r = DEC.index(decim)
        flags = bset << 8 | rx_mask << 5 | raw_cal << 4 | r << 2 | mode
        before = [self.read(a) for a in (ACCEPTED, LATE, FULL, BAD)]
        self.write(T_OPEN, t_open & 0xFFFFFFFF)
        self.write(T_OPEN + 4, t_open >> 32)
        self.write(DURATION, duration)
        self.write(FLAGS, flags)
        self.write(PUSH, 1)
        after = [self.read(a) for a in (ACCEPTED, LATE, FULL, BAD)]
        for k, reason in enumerate(("accepted", "late", "queue full", "invalid")):
            if after[k] != before[k]:
                return k == 0, self.read(LAST_ID), reason
        return False, 0, "no answer"

    def counters(self):
        return {name: self.read(addr) for name, addr in COUNTERS}

    def snapshot(self):
        info = self.read(SNAP_INFO)
        n = info & 0x3FFF
        t = self.read(SNAP_T) | self.read(SNAP_T + 4) << 32
        words = [self.read(SNAP + 4 * k) for k in range(n)]
        return info >> 16, t, struct.pack(f"<{2 * n}h", *[s16(m >> 16 if c == 0 else m)
                                                       for m in words for c in (0, 1)])


class Dma2:
    """Second DMA (axi_dmac, beam in M3): registers (map 0) and reserved buffer (map 1) through UIO.
    Ring: the buffer is cut into slices, up to 3 transfers in flight."""

    def __init__(self):
        self._mm = uio("rx_bf_dma", 0)
        self._r = memoryview(self._mm).cast("I")
        self.buf = uio("rx_bf_dma", 1)
        if self._r[D_IDENT // 4] != ID_DMAC:
            raise OSError(f"second DMA: identification 0x{self._r[D_IDENT // 4]:08X}")
        for d in Path("/sys/class/uio").glob("uio*"):
            if (d / "name").read_text().strip().split("@")[0] == "rx_bf_dma":
                self.phys = int((d / "maps/map1/addr").read_text(), 16)
                self.size = int((d / "maps/map1/size").read_text(), 16)

    def read(self, addr):
        return self._r[addr // 4]

    def write(self, addr, val):
        self._r[addr // 4] = val & 0xFFFFFFFF

    def stop(self):
        self.write(D_CTRL, 0)

    def start(self):
        self.write(D_CTRL, 0)
        self.write(D_CTRL, 1)

    def free(self):
        """A transfer can be submitted: axi_dmac only keeps 2 pending (SUBMIT stays at 1 otherwise)."""
        return not self.read(D_SUBMIT) & 1

    def submit(self, offset, nbytes):
        """Submits a transfer to buf[offset, offset + nbytes); returns its number (0 to 3). Waits for the DMA
        to accept it: to be called only with a free DMA (free()) or one whose transfer is about to end."""
        while self.read(D_SUBMIT) & 1:
            pass
        num = self.read(D_ID) & 3
        self.write(D_DEST, self.phys + offset)
        self.write(D_XLEN, nbytes - 1)
        self.write(D_FLAGS, 0)
        self.write(D_SUBMIT, 1)
        return num

    def done(self, num):
        return bool(self.read(D_DONE) >> num & 1)

    def wait(self, num, timeout):
        t = time.monotonic() + timeout
        while not self.done(num):
            if time.monotonic() > t:
                return False
            time.sleep(0.001)
        return True


def s16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def phy_sysfs():
    for d in Path("/sys/bus/iio/devices").glob("iio:device*"):
        if (d / "name").read_text().strip() == "ad9361-phy":
            return d
    raise OSError("no IIO device ad9361-phy")


def actual_fs():
    return int((phy_sysfs() / "in_voltage_sampling_frequency").read_text())


def lo_rx():
    return int((phy_sysfs() / "out_altvoltage0_RX_LO_frequency").read_text())


def weight_word(amp, phase_deg):
    """Q1.15 weight: I on 31:16, Q on 15:0; amplitude 0 to 1."""
    i = max(-32768, min(32767, round(32767 * amp * math.cos(math.radians(phase_deg)))))
    q = max(-32768, min(32767, round(32767 * amp * math.sin(math.radians(phase_deg)))))
    return (i & 0xFFFF) << 16 | (q & 0xFFFF)


def delay_word(delay, int_max):
    """Delay in samples rounded to 1/64: fraction on 13:8, integer on 7:0 (0 to int_max)."""
    t = round(delay * 64)
    if not 0 <= t <= 64 * int_max + 63:
        raise ValueError(f"delay {delay} outside 0 to {int_max} + 63/64")
    return (t % 64) << 8 | t // 64


def bset_words(j, lo, fs, rotation):
    """Beam set: w = amp · exp(j (phase + 360 f_LO delay / fs)) if rotation (compensates the carrier rotation of
    the delay applied in baseband), without the f_LO term otherwise. Keys ampN, phaseN_deg, delayN (N = 1, 2)."""
    words = []
    for v in (1, 2):
        d = j[f"delay{v}"]
        ph = j[f"phase{v}_deg"] + (360.0 * lo * round(d * 64) / 64 / fs if rotation else 0.0)
        words += [weight_word(j[f"amp{v}"], ph), delay_word(d, 255)]
    return words


def items(f):
    """Elements of a finite window in each stream: (A, B)."""
    n = 4 + f["duration"] // f["decim"]
    return n, (n if MODES[f["mode"]] == 3 else 0)


def round8(n):
    return (n + 7) // 8 * 8


def read_log(tb, fs):
    return sorted(decode_entry(ts, word, fs) for ts, word in tb.log())


def write_toml(path, d):
    def val(v):
        if isinstance(v, str):
            return f'"{v}"'
        if isinstance(v, bool):
            return "true" if v else "false"
        if isinstance(v, (list, tuple)):
            return "[" + ", ".join(val(x) for x in v) + "]"
        return str(v)
    lines = []
    for k, v in d.items():
        if isinstance(v, dict):
            continue
        if isinstance(v, list) and v and isinstance(v[0], dict):
            continue
        lines.append(f"{k} = {val(v)}")
    for k, v in d.items():
        if isinstance(v, dict):
            lines.append(f"\n[{k}]")
            lines += [f"{a} = {val(b)}" for a, b in v.items()]
    for k, v in d.items():
        if isinstance(v, list) and v and isinstance(v[0], dict):
            for e in v:
                lines.append(f"\n[[{k}]]")
                lines += [f"{a} = {val(b)}" for a, b in e.items()]
    Path(path).write_text("\n".join(lines) + "\n")


def cmd_status(r, a):
    c, st = r.read(CTRL), r.read(STATUS)
    print(f"ID            = 0x{r.read(ID):08X}")
    print(f"CTRL          = 0x{c:X} (mode {'active' if c & 1 else 'transparent'}, test pattern {c >> 1 & 1})")
    print(f"STATUS        = 0x{st:X} (window {st & 1}, queue empty {st >> 1 & 1}, full {st >> 2 & 1}, "
          f"snapshot done {st >> 3 & 1} / armed {st >> 4 & 1}; latched: late {st >> 8 & 1}, "
          f"full {st >> 9 & 1}, overflow {st >> 10 & 1}, invalid {st >> 11 & 1})")
    print(f"ADVANCE       = {r.read(ADVANCE)}")
    print(f"LAST_ID       = {r.read(LAST_ID)}")
    c = r.counters()
    for name, v in c.items():
        print(f"{name:<13} = {v}")
    lw = r.read(LAST_WIN)
    print(f"LAST_WIN      = mode {lw & 3}, decimation x{DEC[lw >> 2 & 3] if lw >> 2 & 3 < 3 else '?'}, "
          f"sequence {lw >> 16}")
    for v in (0, 1):
        w, d = r.read(CAL + 8 * v), r.read(CAL + 8 * v + 4)
        print(f"CAL RX{v + 1}       = weight ({s16(w >> 16)}, {s16(w)}), delay {d & 0xF} + {d >> 8 & 0x3F}/64")
    inv = c["EVT_ACCEPTED"] == c["EVT_DONE"] + c["EVT_FLUSHED"] + c["QUEUE_LEVEL"]
    print(f"invariant ACCEPTED = DONE + FLUSHED + LEVEL: {'OK' if inv else 'MISMATCH'}")
    return 0


def cmd_config(r, a):
    if a.mode is not None or a.pattern is not None:
        c = r.read(CTRL) & 3
        if a.mode is not None:
            c = (c & 2) | (a.mode == "active")
        if a.pattern is not None:
            c = (c & 1) | a.pattern << 1
        r.write(CTRL, c)
    if a.reset:
        r.ctrl(1 << 4)
    if a.flush:
        r.ctrl(1 << 5)
    return cmd_status(r, a)


def cmd_cal(r, a):
    if a.file:
        c = tomllib.loads(Path(a.file).read_text())
        for v in (1, 2):
            e = c[f"rx{v}"]
            r.write(CAL + 8 * (v - 1), weight_word(e["amp"], e["phase_deg"]))
            r.write(CAL + 8 * (v - 1) + 4, delay_word(e["delay"], 15))
    if a.identity:
        for v in (0, 1):
            r.write(CAL + 8 * v, 0x7FFF0000)
            r.write(CAL + 8 * v + 4, 0)
    if a.channel:
        r.write(CAL + 8 * (a.channel - 1), weight_word(a.amp, a.phase))
        r.write(CAL + 8 * (a.channel - 1) + 4, delay_word(a.delay, 15))
    for v in (0, 1):
        w, d = r.read(CAL + 8 * v), r.read(CAL + 8 * v + 4)
        print(f"RX{v + 1}: weight ({s16(w >> 16)}, {s16(w)}), delay {d & 0xF} + {d >> 8 & 0x3F}/64")
    return 0


def cmd_bset(r, a):
    if a.num is not None:
        j = dict(amp1=a.amp1, phase1_deg=a.phase1, delay1=a.delay1, amp2=a.amp2, phase2_deg=a.phase2,
                 delay2=a.delay2)
        for k, m in enumerate(bset_words(j, lo_rx(), actual_fs(), a.rotation)):
            r.write(BSET + 16 * a.num + 4 * k, m)
    for n in range(16):
        m = [r.read(BSET + 16 * n + 4 * k) for k in range(4)]
        if m != [0x7FFF0000, 0, 0x7FFF0000, 0] or n == a.num:
            print(f"bset {n:>2}: RX1 ({s16(m[0] >> 16)}, {s16(m[0])}) delay {m[1] & 0xFF} + {m[1] >> 8 & 0x3F}/64; "
                  f"RX2 ({s16(m[2] >> 16)}, {s16(m[2])}) delay {m[3] & 0xFF} + {m[3] >> 8 & 0x3F}/64")
    return 0


def cmd_eq(r, a):
    if a.identity:
        for v in (0, 1):
            for k, (ci, cq) in enumerate(EQ_ID):
                r.write(EQ + 64 * v + 8 * k, ci)
                r.write(EQ + 64 * v + 8 * k + 4, cq)
    if a.channel:
        c = [int(x) for x in a.coefs.split(",")]
        for k in range(8):
            r.write(EQ + 64 * (a.channel - 1) + 8 * k, c[2 * k] if 2 * k < len(c) else 0)
            r.write(EQ + 64 * (a.channel - 1) + 8 * k + 4, c[2 * k + 1] if 2 * k + 1 < len(c) else 0)
    s18 = lambda v: (v & 0x3FFFF) - (1 << 18) if v & 0x20000 else v & 0x3FFFF
    for v in (0, 1):
        print(f"RX{v + 1}: " + " ".join(f"({s18(r.read(EQ + 64 * v + 8 * k))},{s18(r.read(EQ + 64 * v + 8 * k + 4))})"
                                        for k in range(8)))
    return 0


def cmd_log(r, a):
    tb = Timebase()
    for line in read_log(tb, tb.read(EXPECTED_FS)):
        print(line)
    print(f"LOG_LOST = {tb.read(LOG_LOST)}")
    return 0


def cmd_capture(r, a):
    import iio
    p = tomllib.loads(Path(a.plan).read_text())
    wins = p["window"]
    if any(f["duration"] == 0 for f in wins):
        raise SystemExit("capture: finite windows only (duration > 0)")
    all_m1 = all(MODES[f["mode"]] == 1 for f in wins)
    with_b = any(MODES[f["mode"]] == 3 for f in wins)
    n_ch = 2 if all_m1 else 4
    na = sum(items(f)[0] for f in wins)
    nb = sum(items(f)[1] for f in wins)
    # 8 more elements on each DMA: at most 7 earlier elements (incomplete group left in the cpack) come before
    # the first header; the padding (4 + 16 elements) completes the read
    na_r, nb_r = round8(na + 8), (round8(nb + 8) if nb else 0)
    out = Path(a.output)
    out.mkdir(parents=True, exist_ok=True)
    fs = actual_fs()
    tb = Timebase()
    tb.log()                                          # log emptied before the measurement
    ctx = iio.LocalContext()
    ctx.set_timeout(5000)
    rx = ctx.find_device("cf-ad9361-lpc")
    for i in range(4):
        rx.find_channel(f"voltage{i}", False).enabled = i < n_ch
    dma2 = Dma2() if with_b else None
    w_tx = None
    if "tx" in p:
        import tx_wte
        w_tx = tx_wte.Wte()
        plan_tx, dma = tx_wte.load_plan(w_tx, Path(p["tx"]["plan"]))
        if dma is not None:
            raise SystemExit("emission plan with a DMA buffer: not supported")
        if a.atten is not None:                       # attenuation of the channels sent by the plan
            for v in (0, 1):
                if plan_tx["burst"][0]["channels"] >> v & 1:
                    tx_wte.set_atten(a.atten, v)
        w_tx.write(tx_wte.CTRL, 1 | (a.tag << 1))     # WTE in wte mode, RX1 tagging if --tag 1
    elif a.tag:
        import tx_wte
        w_tx = tx_wte.Wte()
        w_tx.write(tx_wte.CTRL, (w_tx.read(tx_wte.CTRL) & 1) | 2)
    meta = dict(plan=str(a.plan), fs_hz=fs, lo_rx_hz=lo_rx(), channels=n_ch, items_a=na, items_b=nb,
                tag=a.tag, repetitions=a.repeat, bsets=[], cal=[], eq=[])
    for n in range(16):
        meta["bsets"].append([r.read(BSET + 16 * n + 4 * k) for k in range(4)])
    meta["cal"] = [r.read(CAL + 4 * k) for k in range(4)]
    meta["eq"] = [r.read(EQ + 4 * k) for k in range(32)]
    code = 0
    reps = []
    for k in range(a.repeat):
        r.ctrl(1 << 5)                                 # queue flushed
        r.write(CTRL, (r.read(CTRL) & 2) | 1)          # active, test pattern kept
        r.ctrl(1 << 4)
        if a.snapshot:
            r.ctrl(1 << 6)
        buf = iio.Buffer(rx, na_r, False)
        ovf0 = tb.read(OVF_COUNT)                      # difference during the repetition (cumulative counter)
        num_b = None
        if dma2:
            dma2.start()
            num_b = dma2.submit(0, nb_r * 4)
        t_base = tb.read64(COUNTER) + round(a.in_s * fs)
        t_base = (t_base + 15) // 16 * 16
        ids, end = [], t_base
        for f in wins:
            ok, num, reason = r.window(t_base + f["start"], f["duration"], MODES[f["mode"]], f["decim"],
                                       f.get("raw_cal", 1), f.get("rx_mask", 3), f.get("bset", 0))
            if not ok:
                print(f"window refused ({reason}): {f}", file=sys.stderr)
                return 2
            ids.append(num)
            end = max(end, t_base + f["start"] + f["duration"])
        if w_tx is not None and "tx" in p:
            nums = tx_wte.push_plan(w_tx, plan_tx, t_base + p["tx"].get("dt", 0))
            if nums is None:
                return 2
        # padding: 4 + 16 elements on the same streams, to push out the incomplete groups of 8
        mode_b = 3 if with_b else (1 if all_m1 else 2)
        # queue of 16: with 16 windows, the padding waits for the first one to open (no refused write)
        t_lim = time.monotonic() + a.in_s + 2.0
        while r.read(LEVEL) >= 16 and time.monotonic() < t_lim:
            time.sleep(0.001)
        ok, _, reason = r.window((end + 400) // 16 * 16, 16, mode_b, 1)
        if not ok:
            print(f"padding refused ({reason})", file=sys.stderr)
            return 2
        try:
            buf.refill()
            data = bytes(buf.read())
        except OSError as e:
            print(f"capture missed ({e})", file=sys.stderr)
            return 2
        finally:
            del buf
        (out / f"a_{k:02d}.bin").write_bytes(data)                 # with the elements before the header
        if dma2:
            if not dma2.wait(num_b, 2.0):
                print("second DMA: transfer not finished", file=sys.stderr)
                return 2
            (out / f"b_{k:02d}.bin").write_bytes(bytes(dma2.buf[:nb_r * 4]))   # with the earlier elements
            dma2.stop()
        if a.snapshot:
            sid, st, data_s = r.snapshot()
            (out / f"snap_{k:02d}.bin").write_bytes(data_s)
        time.sleep(0.05)
        c = r.counters()
        c["OVF_COUNT_TOTAL"] = tb.read(OVF_COUNT)
        c["OVF_COUNT"] = c["OVF_COUNT_TOTAL"] - ovf0
        write_toml(out / f"counters_{k:02d}.toml", c)
        (out / f"log_{k:02d}.csv").write_text("\n".join(read_log(tb, fs)) + "\n")
        reps.append(dict(rep=k, t_base=t_base, ids=ids, t_open=[t_base + f["start"] for f in wins]))
        # emission cut by the safety block (latched cause) or blanked: measurement without signal, refused
        if w_tx is not None and "tx" in p and tx_wte.is_cut(w_tx, f"during repetition {k}"):
            return 4
        verdict = "OK" if c["OVF_FIFO"] == 0 and c["EVT_LATE"] == 0 else "MISMATCH"
        print(f"repetition {k}: t_base {t_base}, {len(ids)} windows ({ids[0]} to {ids[-1]}), {na} elements A, "
              f"{nb} elements B, OVF_FIFO {c['OVF_FIFO']}, EVT_LATE {c['EVT_LATE']}: {verdict}")
        if verdict != "OK":
            code = 3
    meta["repetition"] = reps
    meta["window"] = wins
    write_toml(out / "meta.toml", meta)
    if w_tx is not None and a.tag:
        w_tx.write(tx_wte.CTRL, w_tx.read(tx_wte.CTRL) & 1)        # tagging off
    return code


# ---------------------------------------------------------------------------------------------------
# Continuous stream and VITA-49

class Vita49:
    """VITA-49.2 (VRT) sender over UDP: IF data with stream identifier (type 1), context (type 4), extended
    context (type 5). TSI = 3 (TAI second of the timebase), TSF = 1 (sample count: COUNTER date of the first
    sample). Words in network order; IQ: I on 31:16, Q on 15:0."""

    def __init__(self, addr, port, samples_per_packet):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 << 20)
        self.dest = (addr, port)
        self.n = samples_per_packet
        self.cnt = {}
        self.packets = 0
        self.nbytes = 0

    def _header(self, typ, sid, words, tai, ts):
        c = self.cnt.get((typ, sid), 0)
        self.cnt[(typ, sid)] = (c + 1) & 15
        h = typ << 28 | 3 << 22 | 1 << 20 | c << 16 | words
        return struct.pack(">IIIQ", h, sid, tai, ts)

    def send(self, b):
        self.s.sendto(b, self.dest)
        self.packets += 1
        self.nbytes += len(b)

    def data(self, sid, tai, ts, dec, iq):
        """iq: numpy int16, n × 2 (I, Q), possibly a view on 2 columns of a block; cut into packets of self.n
        samples. A single conversion to network order (contiguous copy) for the whole block, then header and
        data sent without a copy (sendmsg): the Cortex-A9 has no time for more."""
        be = iq.astype(">i2")
        mv = memoryview(be).cast("B")
        n = len(be)
        for d in range(0, n, self.n):
            m = min(self.n, n - d)
            h = self._header(1, sid, 5 + m, tai, ts + d * dec)
            self.s.sendmsg([h, mv[4 * d:4 * (d + m)]], [], 0, self.dest)
            self.packets += 1
            self.nbytes += len(h) + 4 * m

    def context(self, sid, tai, ts, fs, dec, lo, gain_db, bandwidth):
        cif = 1 << 31 | 1 << 29 | 1 << 27 | 1 << 23 | 1 << 21
        body = struct.pack(">IqqIq", cif, round(bandwidth * 2 ** 20), round(lo * 2 ** 20),
                           (round(gain_db * 128) & 0xFFFF), round(fs / dec * 2 ** 20))
        self.send(self._header(4, sid, 5 + len(body) // 4, tai, ts) + body)

    def extended(self, sid, tai, ts, fields):
        """Extended context of rx_bf: magic word "RXBF", then 13 words (mode, decim, raw_cal, rx_mask, bset,
        the 4 words of the beam set, cal_version, epoch, window id, window sequence)."""
        body = struct.pack(">I13I", 0x52584246, *[v & 0xFFFFFFFF for v in fields])
        self.send(self._header(5, sid, 5 + len(body) // 4, tai, ts) + body)


class Reader:
    """Cuts a stream of elements (header of 4 + data) along the list of expected windows."""

    def __init__(self, width, windows):
        self.width = width                   # int16 components per element (2 or 4)
        self.wins = windows                  # dict: id, t_open, decim, n (data elements)
        self.k = 0                           # current window
        self.pos = -4                        # position in the window (-4 to -1: header)
        self.hdr = []
        self.errors = 0
        # at the start of the ADI DMA, at most 7 earlier elements (incomplete group of 8 left in the cpack in
        # transparent mode) come before the first header: skipped up to it
        self.sync = True
        self.skipped = 0

    def advance(self, block):
        """block: numpy int16; returns [(window, date of the first sample, data, start of window)]."""
        outputs = []
        i, n = 0, len(block) // self.width
        while i < n and self.k < len(self.wins):
            f = self.wins[self.k]
            if self.sync:
                e = block[i * self.width:(i + 1) * self.width]
                if ((int(e[1]) & 0xFFFF) << 16 | (int(e[0]) & 0xFFFF)) == (MAGIC << 16 | f["id"]):
                    self.sync = False
                elif self.skipped < 8:
                    self.skipped += 1
                    i += 1
                    continue
                else:
                    self.sync = False             # no header: error counted below
            if self.pos < 0:
                m = min(-self.pos, n - i)
                for e in block[i * self.width:(i + m) * self.width].reshape(m, self.width):
                    self.hdr.append((int(e[0]) & 0xFFFF) | (int(e[1]) & 0xFFFF) << 16)
                i += m
                self.pos += m
                if self.pos == 0:
                    h = self.hdr
                    if h[0] >> 16 != MAGIC or (h[0] & 0xFFFF) != f["id"] or (h[2] | h[3] << 32) != f["t_open"]:
                        self.errors += 1
                    f["seq"] = h[1] >> 16
                    self.hdr = []
                continue
            m = min(f["n"] - self.pos, n - i)
            outputs.append((f, f["t_open"] + self.pos * f["decim"], block[i * self.width:(i + m) * self.width],
                            self.pos == 0))
            i += m
            self.pos += m
            if self.pos == f["n"]:
                self.k += 1
                self.pos = -4
        return outputs


class Broadcaster:
    """VITA-49 packets of the elements of a stream cut by Reader: one stream identifier per signal (sid beam,
    sid + 1 RX1, sid + 2 RX2); at the start of each window, context and extended context of each signal it
    carries."""
    NAMES = {1: ("bf",), 2: ("rx1", "rx2"), 3: ("rx1", "rx2", "bf")}

    def __init__(self, vita, sid, tai, fs, lo, bsets, channels, cal_version, epoch):
        self.v, self.tai, self.fs, self.lo, self.bsets = vita, tai, fs, lo, bsets
        self.channels, self.cal_version, self.epoch = channels, cal_version, epoch
        self.sid = {"bf": sid, "rx1": sid + 1, "rx2": sid + 2}

    def send(self, outputs, stream):
        for f, ts, d, first in outputs:
            if f.get("padding"):
                continue
            active = [n for n in self.NAMES[f["mode"]] if (n == "bf" and f["mode"] == 3) == (stream == "b")]
            if first:
                jm = self.bsets[f["bset"]]
                for n in active:
                    self.v.context(self.sid[n], self.tai, f["t_open"], self.fs, f["decim"], self.lo, 0.0,
                                   0.8 * self.fs / f["decim"])
                    self.v.extended(self.sid[n], self.tai, f["t_open"],
                                    [f["mode"], f["decim"], f["raw_cal"], f["rx_mask"], f["bset"]] + list(jm)
                                    + [self.cal_version, self.epoch, f["id"], f.get("seq", 0)])
            v = d.reshape(-1, 2 if stream == "b" else self.channels)
            for n in active:
                col = 2 if (n == "rx2" and stream == "a") else 0
                self.v.data(self.sid[n], self.tai, ts, f["decim"], v[:, col:col + 2])


def cmd_stream(r, a):
    import iio
    import numpy as np
    p = tomllib.loads(Path(a.plan).read_text())
    seg = p["segment"]
    fs, lo = actual_fs(), lo_rx()
    tb = Timebase()
    tb.log()
    out = Path(a.output)
    out.mkdir(parents=True, exist_ok=True)
    tai = tb.read(TAI)
    L = a.block
    # segment k of duration_s seconds, t_open multiples of 16: continuous windows (duration 0, closed by the next
    # one) in x2 and x4; in x1, and for the last segment, finite windows (in x1, the header of the next one needs
    # 4 free samples before its t_open: 16 samples apart). Then an M3 x1 padding window of L samples, 64 samples
    # later, which pushes the last real elements
    t0 = tb.read64(COUNTER) + fs // 2
    t0 = (t0 + 15) // 16 * 16
    wins, t, k = [], t0, 0
    t_stop = t0 + round(a.duration * fs)
    long_continuous = False
    while t < t_stop:
        s = seg[k % len(seg)]
        n_samp = (round(s["duration_s"] * fs) + 15) // 16 * 16
        if "period_s" in s:
            # segment in finite windows of window_s every period_s (lower mean rate)
            n_f = (round(s["window_s"] * fs) + 15) // 16 * 16
            n_p = (round(s["period_s"] * fs) + 15) // 16 * 16
            for t_f in range(t, t + n_samp, n_p):
                wins.append(dict(t_open=t_f, duration=n_f, mode=MODES[s["mode"]], decim=s["decim"],
                                 raw_cal=s.get("raw_cal", 1), rx_mask=s.get("rx_mask", 3), bset=s.get("bset", 0),
                                 n=n_f // s["decim"]))
            t += n_samp
            k += 1
            continue
        last = t + n_samp >= t_stop
        duration = n_samp - 16 if s["decim"] == 1 else (n_samp if last else 0)
        if duration >= 1 << 32:
            # DURATION is on 32 bits (274.9 s at 15.625 MSPS): continuous window, closed by the flush once its
            # data are read (no padding); only for the last segment
            if not last:
                raise SystemExit(f"segment of {s['duration_s']} s: more than 2^32 samples, only as the last one")
            duration, long_continuous = 0, True
        wins.append(dict(t_open=t, duration=duration, mode=MODES[s["mode"]], decim=s["decim"],
                         raw_cal=s.get("raw_cal", 1), rx_mask=s.get("rx_mask", 3), bset=s.get("bset", 0),
                         n=(duration or n_samp) // s["decim"]))
        t += n_samp
        k += 1
    t_end = t
    # second DMA: transfers of L elements; with the VITA-49 sender (--pc), which falls behind on the loaded
    # segments, transfers of half the reserved buffer (about 1 s of M3 x4 ahead each, instead of 0.27 s); the
    # padding completes the last transfer
    dma2 = Dma2()
    LB = max(L, min(dma2.size // 2, 1 << 24) // 4 // 8 * 8) if a.pc else L      # axi_dmac: 16 MB per transfer
    if not long_continuous:
        wins.append(dict(t_open=t_end + 64, duration=LB, mode=3, decim=1, raw_cal=1, rx_mask=3, bset=0, n=LB,
                         padding=1))
    real = [f for f in wins if not f.get("padding")]
    na = sum(4 + f["n"] for f in real)
    nb = sum(4 + f["n"] for f in real if f["mode"] == 3)
    blocks_a, blocks_b = -(-na // L), -(-nb // LB)
    r.write(CTRL, 3 if a.pattern else 1)
    r.ctrl(1 << 5)
    r.ctrl(1 << 4)
    ctx = iio.LocalContext()
    ctx.set_timeout(5000)
    rx = ctx.find_device("cf-ad9361-lpc")
    if a.channels == 2 and any(f["mode"] != 1 for f in real):
        raise SystemExit("--channels 2: M1 segments only")
    if a.channels == 2:
        if not long_continuous:
            wins[-1]["mode"] = 1                  # padding on the same channels
        nb, blocks_b = 0, 0
    elif not any(f["mode"] == 3 for f in real) and not long_continuous:
        wins[-1]["mode"] = 2                      # without M3, the second DMA does not run: padding in M2
    for i in range(4):
        rx.find_channel(f"voltage{i}", False).enabled = i < a.channels
    buf = iio.Buffer(rx, L, False)

    def view_a():
        # block of the ADI DMA read in place (Buffer.read() copies the block: 8 MB per block in M3 x1, enough
        # for the second DMA to overflow); valid until the next refill
        import ctypes
        start, stop = iio._buffer_start(buf._buffer), iio._buffer_end(buf._buffer)
        return np.frombuffer((ctypes.c_char * (stop - start)).from_address(start), dtype="<i2")

    # OVF_COUNT is cumulative since start-up (the ADI FIFO overflows while its DMA is stopped): difference during
    # the stream, from here (rx_bf active without window, nothing enters the FIFO any more)
    ovf0 = tb.read(OVF_COUNT)
    slice_bytes = LB * 4
    n_slices = min(4, dma2.size // slice_bytes)
    dma2.start()
    in_flight, j_b = [], 0                    # (transfer number, slice, block index)

    def submit_b():
        # transfers of the second DMA submitted without waiting: axi_dmac only accepts 2 pending, and a
        # transfer only ends with B elements (M3 windows already pushed)
        nonlocal j_b
        while len(in_flight) < min(3, n_slices) and j_b < blocks_b and dma2.free():
            in_flight.append((dma2.submit((j_b % n_slices) * slice_bytes, slice_bytes), j_b % n_slices, j_b))
            j_b += 1

    submit_b()
    pushed = 0

    def push():
        nonlocal pushed
        while pushed < len(wins) and r.read(LEVEL) < 12:
            f = wins[pushed]
            ok, num, reason = r.window(f["t_open"], f["duration"], f["mode"], f["decim"], f["raw_cal"], f["rx_mask"],
                                       f["bset"])
            if not ok:
                raise SystemExit(f"window refused ({reason}): {f}")
            f["id"] = num
            pushed += 1

    vita = Vita49(a.pc, a.port, a.samples_per_packet) if a.pc else None
    reader_a = Reader(a.channels, wins)
    reader_b = Reader(2, [f for f in wins if f["mode"] == 3])
    bsets = [[r.read(BSET + 16 * n + 4 * k) for k in range(4)] for n in range(16)]
    bc = Broadcaster(vita, a.sid, tai, fs, lo, bsets, a.channels, a.cal_version, a.epoch) if vita else None

    ctl_req, ctl_n, ctl_t = set(), 0, time.monotonic()
    seen_a = seen_b = 0
    skipped_a, skipped_b, ovf_end = None, None, None
    interrupted = False
    # OVF_COUNT read back at each block; a rise seen before t_end (COUNTER read after it) is an overflow during the
    # real data. After t_end, the padding overflows DMAs being stopped (OVF_COUNT + 198 021 seen on a lossless
    # stream): ignored. By default, the stream stops at the first one (otherwise every later date is shifted);
    # --no-stop-on-overflow: counted, stream goes on
    stop_ovf = getattr(a, "stop_on_overflow", True)
    ovf_seen, ovf_before_end, stopped_on_ovf = ovf0, 0, False
    started = time.monotonic()
    try:
        while seen_a < blocks_a or (seen_b < blocks_b and time.monotonic() - started < a.duration + 30):
            push()
            if a.control and time.monotonic() - ctl_t >= a.control:
                ctl_req.add(seen_a)                       # next block of both streams
                ctl_t = time.monotonic()
            if seen_a < blocks_a:
                try:
                    buf.refill()
                except OSError as e:
                    # missing A elements (overflow of the ADI FIFO, OVF_COUNT): stop, summary all the same
                    print(f"stream A interrupted at block {seen_a} of {blocks_a} ({e})", file=sys.stderr)
                    interrupted = True
                    break
                o = tb.read(OVF_COUNT)
                if o != ovf_seen:
                    ovf_seen = o
                    if tb.read64(COUNTER) < t_end:
                        ovf_before_end += 1
                        if stop_ovf:
                            print(f"overflow of the ADI FIFO at block {seen_a} of {blocks_a} (OVF_COUNT "
                                  f"+{o - ovf0}): stream stopped", file=sys.stderr)
                            interrupted = stopped_on_ovf = True
                            break
                if seen_a == 0:
                    # elements before the first header (incomplete group of the cpack), for the analysis
                    d0 = view_a()[:16 * a.channels].reshape(-1, a.channels)
                    skipped_a = next((j for j in range(8) if (int(d0[j][1]) & 0xFFFF) == MAGIC
                                      and (int(d0[j][0]) & 0xFFFF) == wins[0]["id"]), -1)
                if vita is not None or seen_a in ctl_req:
                    d = view_a()
                    if seen_a in ctl_req:
                        (out / f"ctl_{seen_a:06d}_a.bin").write_bytes(d[:K_CTL * a.channels].tobytes())
                    if vita is not None:
                        bc.send(reader_a.advance(d), "a")
                seen_a += 1
            else:
                time.sleep(0.005)
            while in_flight and dma2.done(in_flight[0][0]):
                num, sl, jb = in_flight.pop(0)
                if jb == 0:
                    db0 = np.frombuffer(dma2.buf, dtype="<i2", count=32, offset=sl * slice_bytes).reshape(-1, 2)
                    id_b = next(f["id"] for f in wins if f["mode"] == 3)
                    skipped_b = next((j for j in range(8) if (int(db0[j][1]) & 0xFFFF) == MAGIC
                                      and (int(db0[j][0]) & 0xFFFF) == id_b), -1)
                if vita is not None or jb in ctl_req:
                    db = np.frombuffer(dma2.buf, dtype="<i2", count=slice_bytes // 2, offset=sl * slice_bytes)
                    if jb in ctl_req:
                        (out / f"ctl_{jb:06d}_b.bin").write_bytes(db[:K_CTL * 2].tobytes())
                        ctl_n += 1
                    if vita is not None:
                        bc.send(reader_b.advance(db), "b")
                seen_b += 1
            submit_b()
        # overflows up to here only: after this, the remaining padding arrives in stopped DMAs
        ovf_end = tb.read(OVF_COUNT)
    finally:
        r.ctrl(1 << 5)                                # queue flushed, window closed, before the DMAs stop
        del buf
        dma2.stop()
    duration = time.monotonic() - started
    time.sleep(0.05)
    c = r.counters()
    c["OVF_COUNT_TOTAL"] = tb.read(OVF_COUNT)
    c["OVF_COUNT"] = (ovf_end if ovf_end is not None else c["OVF_COUNT_TOTAL"]) - ovf0
    lines = read_log(tb, fs)
    (out / "log.csv").write_text("\n".join(lines) + "\n")

    # overflows dated by the log (ADI FIFO: ADC_OVF_START; rx_bf: RX_OVF): counted only before the end of the
    # real data; the final padding overflows DMAs already stopped, without consequence
    def date(line):
        try:
            return int(line.split()[0])
        except (ValueError, IndexError):
            return -1
    ovf_log = sum(1 for line in lines if ("ADC_OVF_START" in line or "RX_OVF" in line) and 0 <= date(line) < t_end)
    summary = dict(duration_s=round(duration, 3), windows=len(real), t0=t0, t_end=t_end, tai=tai, sid=a.sid, block=L,
                   blocks_a=seen_a, blocks_b=seen_b, items_a=na, items_b=nb, pattern=int(a.pattern),
                   channels=a.channels, rate_a_mb_s=round(seen_a * L * 2 * a.channels / duration / 1e6, 3),
                   rate_b_mb_s=round(seen_b * slice_bytes / duration / 1e6, 3),
                   control_blocks=ctl_n, header_errors_a=reader_a.errors, header_errors_b=reader_b.errors,
                   skipped_a=skipped_a if skipped_a is not None else -1, interrupted=int(interrupted),
                   overflows_before_end=ovf_log, ovf_seen_before_end=ovf_before_end,
                   stop_on_overflow=int(stop_ovf), stopped_on_overflow=int(stopped_on_ovf),
                   skipped_b=skipped_b if skipped_b is not None else -1,
                   packets=vita.packets if vita else 0, udp_bytes=vita.nbytes if vita else 0, counters=c,
                   bsets=[[r.read(BSET + 16 * n + 4 * k) for k in range(4)] for n in range(16)],
                   window=[{k: v for k, v in f.items() if k != "padding"} for f in real])
    write_toml(out / "stream.toml", summary)
    print(f"{len(real)} windows in {duration:.1f} s; ADI DMA {summary['rate_a_mb_s']} MB/s, second DMA "
          f"{summary['rate_b_mb_s']} MB/s; {vita.packets if vita else 0} VITA-49 packets; OVF_COUNT "
          f"{c['OVF_COUNT']}, OVF_FIFO {c['OVF_FIFO']}, OVF_DMA2 {c['OVF_DMA2']}; wrong headers "
          f"{reader_a.errors} / {reader_b.errors}; {ctl_n} control blocks; overflows before the end of the data "
          f"(log) {ovf_log}, (OVF_COUNT per block) {ovf_before_end}"
          + ("; stopped at the first overflow" if stopped_on_ovf else ""))
    # counters: from the start until after the padding (informative); verdict on the dated log and on OVF_COUNT
    # read back at each block (the only indicator in the child process of the node service, which does not read
    # the log)
    ok = ovf_log == 0 and ovf_before_end == 0 and reader_a.errors + reader_b.errors == 0 and not interrupted
    return 0 if ok else 3


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = p.add_subparsers(dest="command", required=True)
    sp.add_parser("status").set_defaults(f=cmd_status)
    c = sp.add_parser("config")
    c.add_argument("--mode", choices=("transparent", "active"))
    c.add_argument("--pattern", type=int, choices=(0, 1), help="test pattern instead of the ADC samples")
    c.add_argument("--reset", action="store_true")
    c.add_argument("--flush", action="store_true")
    c.set_defaults(f=cmd_config)
    c = sp.add_parser("cal")
    c.add_argument("--channel", type=int, choices=(1, 2))
    c.add_argument("--amp", type=float, default=1.0)
    c.add_argument("--phase", type=float, default=0.0)
    c.add_argument("--delay", type=float, default=0.0)
    c.add_argument("--identity", action="store_true")
    c.add_argument("--file")
    c.set_defaults(f=cmd_cal)
    c = sp.add_parser("bset")
    c.add_argument("--num", type=int, choices=range(16))
    for v in (1, 2):
        c.add_argument(f"--amp{v}", type=float, default=1.0)
        c.add_argument(f"--phase{v}", type=float, default=0.0)
        c.add_argument(f"--delay{v}", type=float, default=0.0)
    c.add_argument("--rotation", action="store_true")
    c.set_defaults(f=cmd_bset)
    c = sp.add_parser("eq")
    c.add_argument("--channel", type=int, choices=(1, 2))
    c.add_argument("--coefs", default="131071,0")
    c.add_argument("--identity", action="store_true")
    c.set_defaults(f=cmd_eq)
    sp.add_parser("log").set_defaults(f=cmd_log)
    c = sp.add_parser("capture")
    c.add_argument("plan")
    c.add_argument("-o", "--output", required=True)
    c.add_argument("--repeat", type=int, default=1)
    c.add_argument("--in", dest="in_s", type=float, default=0.2)
    c.add_argument("--snapshot", action="store_true")
    c.add_argument("--tag", type=int, choices=(0, 1), default=0)
    c.add_argument("--atten", type=float)
    c.set_defaults(f=cmd_capture)
    c = sp.add_parser("stream")
    c.add_argument("plan")
    c.add_argument("-o", "--output", required=True)
    c.add_argument("--duration", type=float, required=True)
    c.add_argument("--pc")
    c.add_argument("--port", type=int, default=4991)
    c.add_argument("--control", type=float, default=0.0)
    c.add_argument("--samples-per-packet", type=int, default=8000)
    c.add_argument("--sid", type=int, default=0x100)
    c.add_argument("--block", type=int, default=1 << 20)
    c.add_argument("--channels", type=int, choices=(2, 4), default=4)
    c.add_argument("--pattern", action="store_true")
    c.add_argument("--cal-version", type=int, default=0)
    c.add_argument("--epoch", type=int, default=0)
    c.add_argument("--no-stop-on-overflow", dest="stop_on_overflow", action="store_false",
                   help="stream goes on after an overflow of the ADI FIFO (tests only)")
    c.set_defaults(f=cmd_stream)
    a = p.parse_args()
    try:
        r = RxBf()
    except OSError as e:
        print(f"rx_bf: {e}", file=sys.stderr)
        return 1
    return a.f(r, a)


if __name__ == "__main__":
    sys.exit(main())

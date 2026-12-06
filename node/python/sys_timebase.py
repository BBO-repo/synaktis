#!/usr/bin/env python3
"""Node timebase: registers of the sys_timebase block, through UIO.

Usage: sys_timebase.py COMMAND [options]

  status                                          decoded registers
  config [--fs N] [--tol N] [--min-width N] [--reset]
  counter [--duration S]                          rate of COUNTER against the system clock
  arm [--tai N]                                   TAI loaded and counter reset at the next PPS
  period [--duration S] [--csv F]                 PPS_PERIOD at each new PPS
  log                                             reads, decodes and removes every log entry
  events                                          reads, decodes and removes the evt_in edges
  inject N [--code C]                             N entries from the PS source (LOG_INJECT)
  sync [--src 0/1/2] [--arm-src 0/1] [--close 0/1] [--arm]

Register map: hdl/src/sys_timebase.vhd (ID 0x54420103). Standard library only.
Exit codes: 0 OK, 1 block missing or unexpected ID.
"""
import argparse
import mmap
import os
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

ID_EXPECTED = 0x54420103
TAI_UTC = 37                 # TAI - UTC in seconds (since 2017)

# register offsets, in bytes
ID, CTRL, STATUS = 0x00, 0x04, 0x08
COUNTER, PPS_LATCH, PPS_PERIOD = 0x10, 0x18, 0x20
PERIOD_MIN, PERIOD_MAX, EXPECTED_FS = 0x24, 0x28, 0x2C
PERIOD_ERR, PERIOD_TOL, TAI = 0x30, 0x34, 0x38
EVT_STATUS, EVT_TS, EVT_SRC = 0x40, 0x44, 0x4C
OVF_COUNT, LOG_CTRL = 0x64, 0x68
LOG_STATUS, LOG_TS, LOG_ENTRY, LOG_POP, LOG_LOST, LOG_INJECT = 0x70, 0x74, 0x7C, 0x80, 0x84, 0x88
SYNC_CTRL, SYNC_STATUS, SYNC_TS, PPS_MIN_WIDTH = 0x8C, 0x90, 0x94, 0x9C
DNA_LO, DNA_HI, BUILD_HASH = 0x58, 0x5C, 0x60      # served by the AXI bridge, readable without l_clk

SOURCES = {0: "timebase", 1: "safety", 2: "cal_dsp", 3: "wte", 4: "rx_bf", 15: "PS"}
CODES = {0x01: "ARMED", 0x02: "PPS_BACK", 0x03: "ADC_OVF_END", 0x04: "SYNC_ARMED", 0x05: "SYNC_PULSE",
         0x81: "PPS_LOST", 0x82: "PERIOD_ERR", 0x83: "ADC_OVF_START", 0x84: "PPS_GLITCH"}
CODES_WTE = {0x01: "TX_START", 0x02: "TX_STOP", 0x81: "LATE_REJECT", 0x82: "QUEUE_FULL", 0x83: "WATCHDOG"}
CODES_RXBF = {0x01: "MODE_CHANGE", 0x81: "RX_LATE", 0x82: "RX_FULL", 0x83: "RX_OVF", 0x84: "RX_BAD"}
SYNC_SRC = {0: "GPIO of the ADI driver", 1: "PPS gate", 2: "high impedance", 3: "PPS gate"}


class Timebase:
    """Registers of the timebase block, 32-bit access through mmap on /dev/uioN."""

    def __init__(self, name="timebase"):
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

    def read64(self, addr):
        lo = self._r[addr // 4]                  # reading the low word latches the high word
        return (self._r[addr // 4 + 1] << 32) | lo

    def write_ctrl(self, bits):
        """Writes CTRL, keeping the PPS polarity (bit 1)."""
        self.write(CTRL, (self.read(CTRL) & 0x2) | bits)

    def arm(self, tai):
        self.write(TAI, tai)
        self.write(TAI + 4, tai >> 32)
        self.write_ctrl(0x1)

    def log(self, max_n=None):
        """Reads and removes the log entries, oldest first: [(timestamp, word)]; at most max_n (under a flood of
        overflows, the log fills up as fast as it is emptied)."""
        entries = []
        while (max_n is None or len(entries) < max_n) and not self.read(LOG_STATUS) & (1 << 16):
            ts = self.read64(LOG_TS)
            entries.append((ts, self.read(LOG_ENTRY)))
            self.write(LOG_POP, 1)
        return entries

    def events(self):
        """Reads and removes the evt_in edges, oldest first: [(timestamp, input, rising)]."""
        edges = []
        while self.read(EVT_STATUS) & 0x7F:
            ts = self.read64(EVT_TS)
            src = self.read(EVT_SRC)
            edges.append((ts, src & 0xF, src >> 8 & 1))
            self.write(EVT_SRC, 0)               # any write removes the entry just read
        return edges


def ppm(val, ref):
    return (val - ref) / ref * 1e6 if ref else float("nan")


def byte(s):
    v = int(s, 0)
    if not 0 <= v <= 0xFF:
        raise argparse.ArgumentTypeError(f"{s} outside 0x00-0xFF")
    return v


def decode_entry(ts, word, fs):
    src, code, arg = word >> 24, (word >> 16) & 0xFF, word & 0xFFFF
    name = ("LOG_INJECT" if src == 15 else CODES.get(code, f"0x{code:02X}") if src == 0
            else CODES_WTE.get(code, f"0x{code:02X}") if src == 3
            else CODES_RXBF.get(code, f"0x{code:02X}") if src == 4 else f"0x{code:02X}")
    kind = "error" if code & 0x80 else "info"
    sec = f"{ts / fs:14.6f} s" if fs else ""
    return f"{ts:>20} {sec} {SOURCES.get(src, str(src)):<8} {name:<13} {kind:<5} code=0x{code:02X} arg={arg}"


def decode_sync(v):
    return (f"0x{v:X}: SYNC_SRC {v & 3} ({SYNC_SRC[v & 3]}), ARM_SRC {v >> 4 & 1} "
            f"({'MCS_ARM register' if v >> 4 & 1 else 'edge of the driver GPIO'}), "
            f"CLOSE_MODE {v >> 12 & 1} ({'PPS edge' if v >> 12 & 1 else 'end of the PPS'})")


def cmd_status(tb, a):
    fs = tb.read(EXPECTED_FS)
    st = tb.read(STATUS)
    cnt = tb.read64(COUNTER)
    per = tb.read(PPS_PERIOD)
    tai = tb.read64(TAI)
    log = tb.read(LOG_STATUS)
    evt = tb.read(EVT_STATUS)
    sync = tb.read(SYNC_STATUS)
    hi = tb.read(DNA_HI)
    tai_utc = datetime.fromtimestamp(tai - TAI_UTC, timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")
    lines = [
        ("ID", f"0x{tb.read(ID):08X}"),
        ("STATUS", f"0x{st:X}: PPS seen {st & 1}, PPS missing {st >> 1 & 1}, "
                   f"arming pending {st >> 2 & 1}, period error {st >> 3 & 1}"),
        ("COUNTER", f"{cnt}" + (f" ({cnt / fs:.3f} s at fs)" if fs else "")),
        ("PPS_LATCH", f"{tb.read64(PPS_LATCH)}"),
        ("PPS_PERIOD", f"{per} ({ppm(per, fs):+.2f} ppm)"),
        ("PERIOD_MIN", f"{tb.read(PERIOD_MIN)}"),
        ("PERIOD_MAX", f"{tb.read(PERIOD_MAX)}"),
        ("PERIOD_ERR", f"{tb.read(PERIOD_ERR)}"),
        ("EXPECTED_FS", f"{fs}"),
        ("PERIOD_TOL", f"{tb.read(PERIOD_TOL)}"),
        ("PPS_MIN_WIDTH", f"{tb.read(PPS_MIN_WIDTH)}"),
        ("TAI", f"{tai} ({tai_utc})"),
        ("EVT_STATUS", f"level {evt & 0x7F}, lost {evt >> 31 & 1}"),
        ("OVF_COUNT", f"{tb.read(OVF_COUNT)}"),
        ("LOG_STATUS", f"level {log & 0x7FF}, empty {log >> 16 & 1}, lost {log >> 17 & 1}"),
        ("LOG_LOST", f"{tb.read(LOG_LOST)}"),
        ("SYNC_CTRL", decode_sync(tb.read(SYNC_CTRL))),
        ("SYNC_STATUS", f"gate armed {sync & 1}, pulses {sync >> 16}"),
        ("SYNC_TS", f"{tb.read64(SYNC_TS)}"),
        ("DNA", f"{(hi & 0x1FFFFFF) << 32 | tb.read(DNA_LO):015x} ({'valid' if hi >> 31 else 'NOT VALID'})"),
        ("BUILD_HASH", f"{tb.read(BUILD_HASH):08x}"),
    ]
    for name, val in lines:
        print(f"{name:<13} = {val}")
    return 0


def cmd_config(tb, a):
    if a.fs is not None:
        tb.write(EXPECTED_FS, a.fs)
    if a.tol is not None:
        tb.write(PERIOD_TOL, a.tol)
    if a.min_width is not None:
        tb.write(PPS_MIN_WIDTH, a.min_width)
    if a.reset:
        tb.write_ctrl(0x4)
        tb.write(LOG_CTRL, 0x3)                  # log enabled and emptied, LOG_LOST and lost flag cleared
    print(f"EXPECTED_FS = {tb.read(EXPECTED_FS)}, PERIOD_TOL = {tb.read(PERIOD_TOL)}, "
          f"PPS_MIN_WIDTH = {tb.read(PPS_MIN_WIDTH)}" + (", statistics reset" if a.reset else ""))
    return 0


def cmd_counter(tb, a):
    fs = tb.read(EXPECTED_FS)
    c0, t0 = tb.read64(COUNTER), time.monotonic()
    time.sleep(a.duration)
    c1, t1 = tb.read64(COUNTER), time.monotonic()
    rate = (c1 - c0) / (t1 - t0)
    print(f"{c1 - c0} samples in {t1 - t0:.6f} s: {rate:.1f} samples/s, "
          f"deviation from EXPECTED_FS = {fs}: {rate - fs:+.1f} ({ppm(rate, fs):+.2f} ppm)")
    return 0


def cmd_arm(tb, a):
    tai = a.tai if a.tai is not None else int(time.time()) + TAI_UTC + 1
    tb.arm(tai)
    print(f"armed for the next PPS, TAI = {tai}")
    return 0


def cmd_period(tb, a):
    fs = tb.read(EXPECTED_FS)
    out = open(a.csv, "w", encoding="utf-8") if a.csv else None
    if out:
        out.write("utc,t_unix,pps_latch,pps_period,deviation\n")
    periods = []
    prev = tb.read64(PPS_LATCH)
    end = time.monotonic() + a.duration
    try:
        while time.monotonic() < end:
            time.sleep(0.05)
            latch = tb.read64(PPS_LATCH)
            if latch == prev:
                continue
            prev = latch
            if latch == 0:                       # arming: no period measured on this PPS
                continue
            per = tb.read(PPS_PERIOD)
            t = time.time()
            utc = datetime.fromtimestamp(t, timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%fZ")
            periods.append(per)
            print(f"{utc} PPS_PERIOD = {per} ({per - fs:+d}, {ppm(per, fs):+.2f} ppm)")
            if out:
                out.write(f"{utc},{t:.6f},{latch},{per},{per - fs}\n")
                out.flush()
    except KeyboardInterrupt:
        pass
    finally:
        if out:
            out.close()
    if periods:
        mean = sum(periods) / len(periods)
        print(f"{len(periods)} periods: mean {mean:.2f} ({ppm(mean, fs):+.2f} ppm), "
              f"min {min(periods)}, max {max(periods)}")
    else:
        print("no PPS received")
    return 0


def cmd_log(tb, a):
    fs = tb.read(EXPECTED_FS)
    entries = tb.log()
    for ts, word in entries:
        print(decode_entry(ts, word, fs))
    print(f"{len(entries)} entries read; LOG_LOST = {tb.read(LOG_LOST)}, lost {tb.read(LOG_STATUS) >> 17 & 1}")
    return 0


def cmd_events(tb, a):
    fs = tb.read(EXPECTED_FS)
    edges = tb.events()
    for ts, inp, rising in edges:
        sec = f"{ts / fs:14.6f} s" if fs else ""
        print(f"{ts:>20} {sec} evt_in[{inp}] {'rising' if rising else 'falling'}")
    print(f"{len(edges)} edges read; lost {tb.read(EVT_STATUS) >> 31 & 1}")
    return 0


def cmd_inject(tb, a):
    for i in range(a.n):
        tb.write(LOG_INJECT, (a.code << 16) | (i & 0xFFFF))
    print(f"{a.n} entries injected, code 0x{a.code:02X}")
    return 0


def cmd_sync(tb, a):
    v = tb.read(SYNC_CTRL)
    src, arm_src, close = v & 3, v >> 4 & 1, v >> 12 & 1
    if a.src is not None:
        src = a.src
    if a.arm_src is not None:
        arm_src = a.arm_src
    if a.close is not None:
        close = a.close
    tb.write(SYNC_CTRL, src | arm_src << 4 | (1 << 8 if a.arm else 0) | close << 12)
    print(f"SYNC_CTRL = {decode_sync(tb.read(SYNC_CTRL))}" + (", MCS_ARM written" if a.arm else ""))
    return 0


def main():
    ap = argparse.ArgumentParser(description="Node timebase (sys_timebase registers)")
    sp = ap.add_subparsers(dest="command", required=True)
    sp.add_parser("status", help="decoded registers").set_defaults(f=cmd_status)
    p = sp.add_parser("config", help="EXPECTED_FS, PERIOD_TOL, PPS_MIN_WIDTH")
    p.add_argument("--fs", type=int)
    p.add_argument("--tol", type=int)
    p.add_argument("--min-width", type=int, help="minimum PPS width, in l_clk cycles")
    p.add_argument("--reset", action="store_true", help="resets the statistics and the log")
    p.set_defaults(f=cmd_config)
    p = sp.add_parser("counter", help="rate of COUNTER against the system clock")
    p.add_argument("--duration", type=float, default=60.0)
    p.set_defaults(f=cmd_counter)
    p = sp.add_parser("arm", help="loads TAI and arms at the next PPS")
    p.add_argument("--tai", type=int, help="TAI second (default: system TAI second + 1)")
    p.set_defaults(f=cmd_arm)
    p = sp.add_parser("period", help="PPS_PERIOD at each new PPS")
    p.add_argument("--duration", type=float, default=60.0)
    p.add_argument("--csv", type=Path)
    p.set_defaults(f=cmd_period)
    sp.add_parser("log", help="reads, decodes and removes every log entry").set_defaults(f=cmd_log)
    sp.add_parser("events", help="reads, decodes and removes the evt_in edges").set_defaults(f=cmd_events)
    p = sp.add_parser("inject", help="N LOG_INJECT entries")
    p.add_argument("n", type=int)
    p.add_argument("--code", type=byte, default=0x10, metavar="C",
                   help="code 0x00-0x7F (info) or 0x80-0xFF (error), default 0x10")
    p.set_defaults(f=cmd_inject)
    p = sp.add_parser("sync", help="SYNC_CTRL; fields not given are kept")
    p.add_argument("--src", type=int, choices=(0, 1, 2))
    p.add_argument("--arm-src", type=int, choices=(0, 1))
    p.add_argument("--close", type=int, choices=(0, 1))
    p.add_argument("--arm", action="store_true", help="writes MCS_ARM (with ARM_SRC = 1)")
    p.set_defaults(f=cmd_sync)
    a = ap.parse_args()

    try:
        tb = Timebase()
    except OSError as e:
        print(f"sys_timebase: {e}", file=sys.stderr)
        return 1
    return a.f(tb, a)


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Node safety block: safe levels, interlock, emergency stop, HPA watchdog, loss of l_clk.

Usage: sys_safety.py COMMAND [options]

  status                                          decoded registers
  config [--level X] [--force X] [--hpa-mask X] [--hpa-timeout S] [--manual 0|1] [--filter S]
                                                  SAFE_LEVEL, RF_OUT_FORCE, HPA_MASK, HPA_TIMEOUT, manual forcing,
                                                  IN_FILTER (time at stop before the ILK / ESTOP cause)
  clear [--ilk] [--estop] [--hpa] [--lclk]        SAFETY_CLEAR (refused while the cause is present)
  arm                                             HPA restart: ARM1 then ARM2 into HPA_ARM
  kick [--period S]                               periodic HPA_KICK until stopped (test without the node service)
  wait [--cause ilk|estop|hpa|lclk] [--max S]     waits for a cause to trip, reads back the outputs and JD
  lclk-loss [--method sleep|initialize]           stops l_clk (AD9361 in sleep or reinitialized), reads back
                                                  LCLK_STATUS and the Pmod loop in the AXI domain

Register map: hdl/src/sys_safety.vhd (ID 0x53460101). Standard library only.
Exit codes: 0 OK, 1 block missing or unexpected ID, 2 cause not seen in time.
"""
import argparse
import mmap
import os
import sys
import time
from pathlib import Path

ID_EXPECTED = 0x53460101
AXI_FREQ = 100_000_000       # AXI-Lite clock (clk_fpga_0)
ARM1, ARM2 = 0x41524D31, 0x41524D32

# register offsets, in bytes
ID, SAFE_LEVEL, RF_OUT_FORCE, SAFETY_STATUS, SAFETY_CLEAR, SAFETY_CTRL = 0x00, 0x04, 0x08, 0x0C, 0x10, 0x14
HPA_KICK, HPA_TIMEOUT, HPA_ARM, HPA_MASK, LCLK_STATUS, LCLK_CLEAR = 0x18, 0x1C, 0x20, 0x24, 0x28, 0x2C
LCLK_TIMEOUT, HPA_COUNT, IN_FILTER = 0x30, 0x34, 0x38
CAUSE_BITS = {"ilk": 4, "estop": 5, "hpa": 6, "lclk": 7}


class Safety:
    """Registers of the safety block, 32-bit access through mmap on /dev/uioN."""

    def __init__(self, name="safety"):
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
            raise OSError(f"ID = 0x{ident:08X}, expected 0x{ID_EXPECTED:08X}")

    def read(self, addr):
        return self._r[addr // 4]

    def write(self, addr, val):
        self._r[addr // 4] = val & 0xFFFFFFFF


def decode_status(v):
    return (f"0x{v:08X}: inputs ilk_ok {v & 1}, estop_n {v >> 1 & 1}, gpi_spare {v >> 2 & 1}, l_clk "
            f"{'present' if v >> 3 & 1 else 'MISSING'}; latched ILK {v >> 4 & 1}, ESTOP {v >> 5 & 1}, "
            f"HPA_WDG {v >> 6 & 1}, LCLK {v >> 7 & 1}; manual {v >> 8 & 1}, forced {v >> 9 & 1}, "
            f"HPA armed {v >> 10 & 1}; outputs 0x{v >> 16 & 0xFF:02X}, JD readback 0x{v >> 24:02X}")


def cmd_status(s, a):
    print(f"ID            = 0x{s.read(ID):08X}")
    print(f"SAFE_LEVEL    = 0x{s.read(SAFE_LEVEL):02X}")
    print(f"RF_OUT_FORCE  = 0x{s.read(RF_OUT_FORCE):02X}")
    print(f"HPA_MASK      = 0x{s.read(HPA_MASK):02X}")
    print(f"SAFETY_CTRL   = {s.read(SAFETY_CTRL)} (manual forcing)")
    print(f"HPA_TIMEOUT   = {s.read(HPA_TIMEOUT)} cycles ({s.read(HPA_TIMEOUT) / AXI_FREQ:.3f} s), "
          f"remaining {s.read(HPA_COUNT)}")
    l = s.read(LCLK_STATUS)
    print(f"LCLK_STATUS   = 0x{l:X}: loss now {l & 1}, latched {l >> 1 & 1}, JD readback 0x{l >> 8 & 0xFF:02X}")
    print(f"LCLK_TIMEOUT  = {s.read(LCLK_TIMEOUT)} cycles ({s.read(LCLK_TIMEOUT) / AXI_FREQ * 1e6:.1f} us)")
    print(f"IN_FILTER     = {s.read(IN_FILTER)} cycles ({s.read(IN_FILTER) / AXI_FREQ * 1e3:.3f} ms at stop before "
          "the ILK / ESTOP cause)")
    print(f"SAFETY_STATUS = {decode_status(s.read(SAFETY_STATUS))}")
    return 0


def cmd_config(s, a):
    if a.level is not None:
        s.write(SAFE_LEVEL, a.level)
    if a.force is not None:
        s.write(RF_OUT_FORCE, a.force)
    if a.hpa_mask is not None:
        s.write(HPA_MASK, a.hpa_mask)
    if a.hpa_timeout is not None:
        s.write(HPA_TIMEOUT, round(a.hpa_timeout * AXI_FREQ))
    if a.manual is not None:
        s.write(SAFETY_CTRL, a.manual)
    if a.filter is not None:
        s.write(IN_FILTER, min(0xFFFFFFFF, round(a.filter * AXI_FREQ)))
    return cmd_status(s, a)


def cmd_clear(s, a):
    bits = sum(1 << CAUSE_BITS[c] for c in ("ilk", "estop", "hpa", "lclk") if getattr(a, c))
    s.write(SAFETY_CLEAR, bits)
    print(f"SAFETY_STATUS = {decode_status(s.read(SAFETY_STATUS))}")
    return 0


def cmd_arm(s, a):
    s.write(HPA_ARM, ARM1)
    s.write(HPA_ARM, ARM2)
    v = s.read(SAFETY_STATUS)
    print(f"HPA armed {v >> 10 & 1}; SAFETY_STATUS = {decode_status(v)}")
    return 0


def cmd_kick(s, a):
    print(f"HPA_KICK every {a.period} s (Ctrl-C or kill to stop)", flush=True)
    try:
        while True:
            s.write(HPA_KICK, 1)
            time.sleep(a.period)
    except KeyboardInterrupt:
        return 0


def cmd_wait(s, a):
    bit = CAUSE_BITS[a.cause]
    t0 = time.monotonic()
    while not s.read(SAFETY_STATUS) >> bit & 1:
        if time.monotonic() - t0 > a.max:
            print(f"cause {a.cause} not seen in {a.max} s", file=sys.stderr)
            return 2
        time.sleep(0.001)
    v = s.read(SAFETY_STATUS)
    print(f"cause {a.cause} seen after {time.monotonic() - t0:.3f} s; SAFETY_STATUS = {decode_status(v)}")
    return 0


def cmd_lclk_loss(s, a):
    phy = next(d for d in Path("/sys/bus/iio/devices").glob("iio:device*")
               if (d / "name").read_text().strip() == "ad9361-phy")
    print(f"before: LCLK_STATUS = 0x{s.read(LCLK_STATUS):X}, outputs 0x{s.read(SAFETY_STATUS) >> 16 & 0xFF:02X}")
    t0 = time.monotonic()
    if a.method == "sleep":
        (phy / "ensm_mode").write_text("sleep\n")
    else:
        (Path("/sys/kernel/debug/iio") / phy.name / "initialize").write_text("1\n")
    seen = None
    for _ in range(2000):
        if s.read(LCLK_STATUS) & 1:
            seen = time.monotonic() - t0
            break
        time.sleep(0.0005)
    v = s.read(SAFETY_STATUS)
    l = s.read(LCLK_STATUS)
    print(f"during: LCLK_STATUS = 0x{l:X} (loss {l & 1}, latched {l >> 1 & 1}), JD readback 0x{l >> 8 & 0xFF:02X}, "
          f"outputs 0x{v >> 16 & 0xFF:02X}" + (f", loss seen {seen * 1e3:.1f} ms after the command" if seen else ""))
    if a.method == "sleep":
        (phy / "ensm_mode").write_text("fdd\n")
    time.sleep(0.5)
    l = s.read(LCLK_STATUS)
    print(f"after: LCLK_STATUS = 0x{l:X} (loss {l & 1}, latched {l >> 1 & 1}), ensm_mode "
          f"{(phy / 'ensm_mode').read_text().strip()}")
    return 0 if seen is not None else 2


def byte(x):
    v = int(x, 0)
    if not 0 <= v <= 0xFF:
        raise argparse.ArgumentTypeError(f"{x} outside 0x00-0xFF")
    return v


def main():
    ap = argparse.ArgumentParser(description="Node safety block (sys_safety registers)")
    sp = ap.add_subparsers(dest="command", required=True)
    sp.add_parser("status", help="decoded registers").set_defaults(f=cmd_status)
    p = sp.add_parser("config", help="safe levels, masks, HPA watchdog, manual forcing, input filter")
    p.add_argument("--level", type=byte)
    p.add_argument("--force", type=byte)
    p.add_argument("--hpa-mask", type=byte)
    p.add_argument("--hpa-timeout", type=float, help="seconds")
    p.add_argument("--manual", type=int, choices=(0, 1))
    p.add_argument("--filter", type=float, help="seconds at stop before the ILK / ESTOP cause (0 to 42.9 s)")
    p.set_defaults(f=cmd_config)
    p = sp.add_parser("clear", help="SAFETY_CLEAR")
    for c in ("ilk", "estop", "hpa", "lclk"):
        p.add_argument(f"--{c}", action="store_true")
    p.set_defaults(f=cmd_clear)
    sp.add_parser("arm", help="HPA restart (ARM1, ARM2)").set_defaults(f=cmd_arm)
    p = sp.add_parser("kick", help="periodic HPA_KICK")
    p.add_argument("--period", type=float, default=0.2)
    p.set_defaults(f=cmd_kick)
    p = sp.add_parser("wait", help="waits for a cause to trip")
    p.add_argument("--cause", choices=tuple(CAUSE_BITS), default="ilk")
    p.add_argument("--max", type=float, default=60.0)
    p.set_defaults(f=cmd_wait)
    p = sp.add_parser("lclk-loss", help="stops l_clk and reads back LCLK_STATUS")
    p.add_argument("--method", choices=("sleep", "initialize"), default="sleep")
    p.set_defaults(f=cmd_lclk_loss)
    a = ap.parse_args()

    try:
        s = Safety()
    except OSError as e:
        print(f"sys_safety: {e}", file=sys.stderr)
        return 1
    return a.f(s, a)


if __name__ == "__main__":
    sys.exit(main())

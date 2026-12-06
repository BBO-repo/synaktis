#!/usr/bin/env python3
"""Simultaneous TX and RX on the AD9361: its ENSM in pin-controlled FDD (not TDD), by a pulse on ENABLE from the
PS GPIO.

Usage: ad9361_txrx_enable.py [--fdd] [--line N] [--duration S]

Without option: shows the GPIO chips, the state of the ENABLE line, the ENSM registers and ensm_mode.
--fdd: if the ENSM is in ALERT, restores pin control in pulse mode (register 0x014 = 0x11, through the debugfs of
the driver), then sends a pulse on ENABLE (EMIO 47, line 101 of the zynq_gpio chip: 54 MIO + 47): the ENSM moves
to FDD. Nothing is done if it is already in FDD (a pulse would bring it back to ALERT).

Why: with adi,ensm-enable-txnrx-control-enable, the driver ends its initialization in ALERT (forcing FDD over SPI
is ignored under pin control), then its state restore after the calibrations rewrites 0x014 = 0x01 and clears pin
control. Once the ENSM is in FDD, the driver keeps pin control at each restore (0x014 = 0x31). To be done once
after each boot.

GPIO character device interface (uAPI v2), standard library only.
Exit codes: 0 ensm_mode = fdd at the end, 1 otherwise, 2 chip or line not found.
"""
import argparse
import ctypes
import fcntl
import os
import sys
import time
from pathlib import Path

ENABLE_LINE = 101
FLAG_USED, FLAG_INPUT, FLAG_OUTPUT = 1 << 0, 1 << 2, 1 << 3


class ChipInfo(ctypes.Structure):
    _fields_ = [("name", ctypes.c_char * 32), ("label", ctypes.c_char * 32), ("lines", ctypes.c_uint32)]


class Attribute(ctypes.Structure):
    _fields_ = [("id", ctypes.c_uint32), ("padding", ctypes.c_uint32), ("value", ctypes.c_uint64)]


class AttributeConfig(ctypes.Structure):
    _fields_ = [("attr", Attribute), ("mask", ctypes.c_uint64)]


class LineInfo(ctypes.Structure):
    _fields_ = [("name", ctypes.c_char * 32), ("consumer", ctypes.c_char * 32), ("offset", ctypes.c_uint32),
                ("num_attrs", ctypes.c_uint32), ("flags", ctypes.c_uint64), ("attrs", Attribute * 10),
                ("padding", ctypes.c_uint32 * 4)]


class LineConfig(ctypes.Structure):
    _fields_ = [("flags", ctypes.c_uint64), ("num_attrs", ctypes.c_uint32), ("padding", ctypes.c_uint32 * 5),
                ("attrs", AttributeConfig * 10)]


class LineRequest(ctypes.Structure):
    _fields_ = [("offsets", ctypes.c_uint32 * 64), ("consumer", ctypes.c_char * 32), ("config", LineConfig),
                ("num_lines", ctypes.c_uint32), ("event_buffer_size", ctypes.c_uint32),
                ("padding", ctypes.c_uint32 * 5), ("fd", ctypes.c_int32)]


class LineValues(ctypes.Structure):
    _fields_ = [("bits", ctypes.c_uint64), ("mask", ctypes.c_uint64)]


def ioc(direction, nr, size):
    return (direction << 30) | (size << 16) | (0xB4 << 8) | nr


GET_CHIPINFO = ioc(2, 0x01, ctypes.sizeof(ChipInfo))
GET_LINEINFO = ioc(3, 0x05, ctypes.sizeof(LineInfo))
GET_LINE = ioc(3, 0x07, ctypes.sizeof(LineRequest))
SET_VALUES = ioc(3, 0x0F, ctypes.sizeof(LineValues))


def zynq_chip(verbose=False):
    """(path, open fd, number of lines) of the zynq_gpio chip, or (None, None, 0)."""
    for dev in sorted(Path("/dev").glob("gpiochip*")):
        fd = os.open(dev, os.O_RDWR)
        info = ChipInfo()
        fcntl.ioctl(fd, GET_CHIPINFO, info)
        if verbose:
            print(f"{dev}: {info.label.decode()} ({info.name.decode()}), {info.lines} lines")
        if info.label.decode() == "zynq_gpio":
            return dev, fd, info.lines
        os.close(fd)
    return None, None, 0


def pulse(fd, line=ENABLE_LINE, duration=0.001, consumer="ad9361_txrx_enable"):
    """Pulse 1 then 0 on a line of the chip open on fd, each level held `duration` seconds."""
    req = LineRequest()
    req.offsets[0] = line
    req.consumer = consumer.encode()
    req.config.flags = FLAG_OUTPUT
    req.num_lines = 1
    fcntl.ioctl(fd, GET_LINE, req)
    try:
        for bit in (1, 0):
            fcntl.ioctl(req.fd, SET_VALUES, LineValues(bit, 1))
            time.sleep(duration)
    finally:
        os.close(req.fd)


def enable_pulse(line=ENABLE_LINE, duration=0.001, consumer="ad9361_txrx_enable"):
    """Pulse on ENABLE (zynq_gpio chip); OSError if the chip or the line is missing."""
    dev, fd, n = zynq_chip()
    if dev is None or line >= n:
        if fd is not None:
            os.close(fd)
        raise OSError("zynq_gpio chip or line not found")
    try:
        pulse(fd, line, duration, consumer)
    finally:
        os.close(fd)


def phy():
    for d in Path("/sys/bus/iio/devices").glob("iio:device*"):
        if (d / "name").read_text().strip() == "ad9361-phy":
            return d
    raise OSError("no IIO device ad9361-phy")


def ensm():
    return (phy() / "ensm_mode").read_text().strip()


def register(addr, val=None):
    """Reads (or writes, then reads back) a register of the AD9361 through the debugfs of the driver."""
    f = Path("/sys/kernel/debug/iio") / phy().name / "direct_reg_access"
    if val is not None:
        f.write_text(f"0x{addr:03X} 0x{val:02X}\n")
    f.write_text(f"0x{addr:03X}\n")
    return int(f.read_text().strip(), 0)


def show_registers():
    print("ENSM: " + ", ".join(f"0x{r:03X} = 0x{register(r):02X}" for r in (0x013, 0x014, 0x015, 0x017))
          + " (0x017 bits 3:0: 5 ALERT, 0xA FDD)")


def main():
    ap = argparse.ArgumentParser(description="ENSM in pin-controlled FDD: pulse on ENABLE")
    ap.add_argument("--fdd", action="store_true", help="moves the ENSM from ALERT to FDD (pin control)")
    ap.add_argument("--line", type=int, default=ENABLE_LINE)
    ap.add_argument("--duration", type=float, default=0.001, help="pulse duration (s)")
    a = ap.parse_args()

    dev, fd, n = zynq_chip(verbose=True)
    if dev is None or a.line >= n:
        if fd is not None:
            os.close(fd)
        print("ad9361_txrx_enable: zynq_gpio chip or line not found", file=sys.stderr)
        return 2
    try:
        li = LineInfo()
        li.offset = a.line
        fcntl.ioctl(fd, GET_LINEINFO, li)
        direction = "output" if li.flags & FLAG_OUTPUT else "input" if li.flags & FLAG_INPUT else "?"
        print(f"line {a.line}: {direction}, used {bool(li.flags & FLAG_USED)}"
              + (f" by {li.consumer.decode()}" if li.consumer else ""))
        print(f"ensm_mode before: {ensm()}")
        show_registers()
        if a.fdd and register(0x017) & 0xF != 0x5:
            print("ENSM not in ALERT: no pulse")
        elif a.fdd:
            register(0x014, 0x11)                # TO_ALERT + pin control, pulse mode
            pulse(fd, a.line, a.duration)
            time.sleep(0.01)
            print(f"pulse of {a.duration * 1e3:.1f} ms on line {a.line}")
    finally:
        os.close(fd)
    show_registers()
    state = ensm()
    print(f"ensm_mode after: {state}")
    return 0 if state == "fdd" else 1


if __name__ == "__main__":
    sys.exit(main())

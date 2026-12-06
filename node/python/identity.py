#!/usr/bin/env python3
"""Board identity: Zynq DNA and BUILD_HASH of the bitstream, read in the timebase.

Usage: identity.py COMMAND [options]

  read [--n N] [--period S]     DNA, host name, MAC and BUILD_HASH (N reads, S seconds apart)
  compute DNA                   host name and MAC derived from a DNA (15 hexadecimal digits), on the board or the PC

DNA_LO (0x58), DNA_HI (0x5C, bit 31: DNA read done) and BUILD_HASH (0x60) are served by the AXI bridge of the
timebase, outside the l_clk domain: they can be read even without l_clk (AD9361 stopped), hence without checking the
ID (a register of the l_clk domain). Host name node-<h> and MAC 02:5a:<h>, h = first 4 bytes of the sha256 of the
DNA written as 15 hexadecimal digits: both match. Standard library only.
Exit codes: 0 OK, 1 block missing or DNA not valid, 2 different reads.
"""
import argparse
import hashlib
import mmap
import os
import sys
import time
from pathlib import Path

DNA_LO, DNA_HI, BUILD_HASH = 0x58, 0x5C, 0x60


def read(name="timebase", wait=0.0):
    """(DNA, DNA valid, BUILD_HASH); waits up to `wait` seconds for the UIO device to appear."""
    end = time.monotonic() + wait
    while True:
        for d in sorted(Path("/sys/class/uio").glob("uio*")):
            if (d / "name").read_text().strip().split("@")[0] == name and Path(f"/dev/{d.name}").exists():
                fd = os.open(f"/dev/{d.name}", os.O_RDONLY | os.O_SYNC)
                try:
                    mm = mmap.mmap(fd, 4096, mmap.MAP_SHARED, mmap.PROT_READ)
                finally:
                    os.close(fd)
                r = memoryview(mm).cast("I")
                lo, hi, h = r[DNA_LO // 4], r[DNA_HI // 4], r[BUILD_HASH // 4]
                r.release()
                mm.close()
                return (hi & 0x1FFFFFF) << 32 | lo, bool(hi >> 31), h
        if time.monotonic() >= end:
            raise OSError(f"no UIO device named {name}")
        time.sleep(0.2)


def fingerprint(dna):
    return hashlib.sha256(f"{dna:015x}".encode()).digest()[:4]


def hostname(dna):
    return "node-" + fingerprint(dna).hex()


def mac(dna):
    return "02:5a:" + ":".join(f"{o:02x}" for o in fingerprint(dna))


def cmd_read(a):
    seen = set()
    for k in range(a.n):
        if k:
            time.sleep(a.period)
        dna, ok, h = read()
        seen.add((dna, ok, h))
        print(f"{k + 1:>3} DNA {dna:015x} ({'valid' if ok else 'NOT VALID'}), {hostname(dna)}, {mac(dna)}, "
              f"BUILD_HASH {h:08x}", flush=True)
    if not all(ok for _, ok, _ in seen):
        return 1
    if len(seen) > 1:
        print(f"{len(seen)} different values", file=sys.stderr)
        return 2
    return 0


def cmd_compute(a):
    dna = int(a.dna, 16)
    print(f"DNA {dna:015x}: {hostname(dna)} {mac(dna)}")
    return 0


def main():
    ap = argparse.ArgumentParser(description="Board identity (Zynq DNA, BUILD_HASH)")
    sp = ap.add_subparsers(dest="command", required=True)
    p = sp.add_parser("read", help="DNA and BUILD_HASH read in the timebase")
    p.add_argument("--n", type=int, default=1)
    p.add_argument("--period", type=float, default=0.5)
    p.set_defaults(f=cmd_read)
    p = sp.add_parser("compute", help="host name and MAC of a DNA")
    p.add_argument("dna", help="15 hexadecimal digits")
    p.set_defaults(f=cmd_compute)
    a = ap.parse_args()
    try:
        return a.f(a)
    except OSError as e:
        print(f"identity: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())

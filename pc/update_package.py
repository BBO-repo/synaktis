#!/usr/bin/env python3
"""Boot sets and update packages of the node (read by node/python/node_update.py on the board).

Usage: update_package.py COMMAND [options]

  manifest FOLDER [--version V]            writes FOLDER/manifest.toml (boot set of the image, current/ of G6)
  package FOLDER -o F.tar [--version V]    manifest, then tar package (manifest.toml first), sent by the PC (update)
  faulty F.tar -o G.tar --bit|--dtb        deliberately faulty copy (test of the rollback): bitstream with 64 KiB of
                                           its middle set to zero, or DTBs replaced by 1 KiB of zeros; manifest redone,
                                           so package and sha256 are consistent: only the boot fails
  check F.tar|FOLDER                       content, BUILD_HASH of the bitstream, check of the sha256 of the manifest

A boot set holds system_top.bit (G2, build/fpga), zImage, zed-fmcomms3-xo.dtb and zed-fmcomms3-extref.dtb (G3,
build/boot). BUILD_HASH (key bit of the manifest) is read in the bitstream: USR_ACCESS value, the word that follows
the type 1 write into the AXSS register (0x3001A001), written by hdl/fpga_design/write_bitstream_hash.tcl. Default
version: <BUILD_HASH>-<UTC date>. Manifest: version, bit, date, then [files] with the sha256 of each file.
Standard library only, Python 3.8 or later (Ubuntu 22.04 of the VM: no tomllib, the manifest is read by
read_manifest). Exit codes: 0 OK, 1 file missing or unreadable, 2 check failed.
"""
import argparse
import hashlib
import io
import struct
import sys
import tarfile
import time
from pathlib import Path

FILES = ("system_top.bit", "zImage", "zed-fmcomms3-xo.dtb", "zed-fmcomms3-extref.dtb")


def usr_access(bit):
    """BUILD_HASH of a bitstream (.bit): USR_ACCESS value, or None if the bitstream does not write one."""
    i = bit.find(b"\xAA\x99\x55\x66")                  # sync word
    if i < 0:
        return None
    for k in range(i, len(bit) - 8, 4):
        if bit[k:k + 4] == b"\x30\x01\xA0\x01":
            return struct.unpack(">I", bit[k + 4:k + 8])[0]
    return None


def manifest(content, version=None):
    """Text of manifest.toml for {name: bytes}."""
    h = usr_access(content["system_top.bit"])
    if h is None:
        raise ValueError("system_top.bit without USR_ACCESS value (bitstream written without write_bitstream_hash.tcl)")
    bit = f"{h:08x}"
    version = version or f"{bit}-{time.strftime('%Y%m%dT%H%MZ', time.gmtime())}"
    return (f'# node boot set, written by pc/update_package.py\nversion = "{version}"\nbit = "{bit}"\n'
            f'date = "{time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}"\n\n[files]\n'
            + "".join(f'"{f}" = "{hashlib.sha256(content[f]).hexdigest()}"\n' for f in FILES))


def read_manifest(text):
    """manifest.toml as written by manifest(): comment lines, key = "value" lines, then the [files] section; returns
    the same dictionary as tomllib on the board."""
    m = {}
    section = m
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        if line == "[files]":
            section = m.setdefault("files", {})
            continue
        k, _, v = line.partition("=")
        section[k.strip().strip('"')] = v.strip().strip('"')
    return m


def read_folder(d):
    missing = [f for f in FILES if not (Path(d) / f).is_file()]
    if missing:
        raise FileNotFoundError(f"{d}: missing: {', '.join(missing)}")
    return {f: (Path(d) / f).read_bytes() for f in FILES}


def write_tar(content, man, out):
    with tarfile.open(out, "w", format=tarfile.USTAR_FORMAT) as t:
        for name, b in [("manifest.toml", man.encode())] + [(f, content[f]) for f in FILES]:
            ti = tarfile.TarInfo(name)
            ti.size, ti.mode, ti.mtime = len(b), 0o644, int(time.time())
            t.addfile(ti, io.BytesIO(b))
    d = Path(out).read_bytes()
    print(f"{out}: {len(d)} bytes, sha256 {hashlib.sha256(d).hexdigest()}")


def read_tar(f):
    with tarfile.open(f, "r:") as t:
        return {m.name: t.extractfile(m).read() for m in t.getmembers() if m.isfile()}


def cmd_manifest(a):
    man = manifest(read_folder(a.folder), a.version)
    (Path(a.folder) / "manifest.toml").write_text(man)
    print(man, end="")
    return 0


def cmd_package(a):
    content = read_folder(a.folder)
    man = manifest(content, a.version)
    (Path(a.folder) / "manifest.toml").write_text(man)
    print(man, end="")
    write_tar(content, man, a.o)
    return 0


def cmd_faulty(a):
    content = read_tar(a.package)
    old = read_manifest(content["manifest.toml"].decode())
    if a.bit:
        b = bytearray(content["system_top.bit"])
        m = len(b) // 2
        b[m:m + 65536] = bytes(65536)                  # frames of the middle at zero: wrong CRC, DONE stays low
        content["system_top.bit"] = bytes(b)
        what = "bitstream (64 KiB at zero in the middle)"
    else:
        for v in ("xo", "extref"):
            content[f"zed-fmcomms3-{v}.dtb"] = bytes(1024)
        what = "DTB (1 KiB of zeros)"
    man = manifest(content, f"{old['version']}-faulty-{'bit' if a.bit else 'dtb'}")
    print(f"{what}\n{man}", end="")
    write_tar(content, man, a.o)
    return 0


def cmd_check(a):
    p = Path(a.source)
    content = read_tar(p) if p.is_file() else {f.name: f.read_bytes() for f in p.iterdir() if f.is_file()}
    man = read_manifest(content["manifest.toml"].decode()) if "manifest.toml" in content else {}
    ok = bool(man)
    for f in FILES:
        b = content.get(f)
        sha = hashlib.sha256(b).hexdigest() if b is not None else None
        good = sha is not None and man.get("files", {}).get(f) == sha
        ok &= good
        print(f"  {f:<24} {len(b) if b is not None else '-':>9} bytes  {'OK' if good else 'MISMATCH'}")
    h = usr_access(content.get("system_top.bit", b""))
    print(f"version {man.get('version')}, bit of the manifest {man.get('bit')}, USR_ACCESS of the bitstream "
          f"{'missing' if h is None else f'{h:08x}'}")
    ok &= h is not None and f"{h:08x}" == man.get("bit")
    print("check OK" if ok else "check FAILED")
    return 0 if ok else 2


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="command", required=True)
    p = sp.add_parser("manifest")
    p.add_argument("folder")
    p.add_argument("--version")
    p.set_defaults(f=cmd_manifest)
    p = sp.add_parser("package")
    p.add_argument("folder")
    p.add_argument("-o", required=True)
    p.add_argument("--version")
    p.set_defaults(f=cmd_package)
    p = sp.add_parser("faulty")
    p.add_argument("package")
    p.add_argument("-o", required=True)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--bit", action="store_true")
    g.add_argument("--dtb", action="store_true")
    p.set_defaults(f=cmd_faulty)
    p = sp.add_parser("check")
    p.add_argument("source")
    p.set_defaults(f=cmd_check)
    a = ap.parse_args()
    try:
        return a.f(a)
    except (OSError, ValueError, KeyError, tarfile.TarError) as e:
        print(f"update_package: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())

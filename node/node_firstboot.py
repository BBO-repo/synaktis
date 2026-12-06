#!/usr/bin/env python3
"""Node identity derived from the Zynq DNA, and SSH access key, before the network.

Usage: node_firstboot.py [--root R] [--dna DNA]

Run at each boot by node-firstboot.service, before systemd-networkd, avahi and ssh.
- First boot (flag /etc/node/first-boot, set in the image): DNA read in the timebase (AXI bridge, without l_clk);
  host name node-<h>, MAC 02:5a:<h> (identity.py); SSH host keys; machine-id; root partition grown to the size of
  the SD card; /etc/node/identity.toml; flag removed.
- Next boots: DNA read again and compared with identity.toml. Different (SD card moved to another board): name, MAC
  and identity.toml redone; SSH host keys and machine-id kept.
- Each boot: if the FAT partition holds authorized_keys (public keys, one per line, put there from the PC), it is
  installed as /root/.ssh/authorized_keys (first SSH access; no key is built into the image).
The name and the MAC only depend on the DNA: the same board has the same network identity whatever the SD card;
the SSH host keys and the machine-id, drawn at random, belong to the SD card.

--root: working tree instead of / (tests off the board, nothing is run on the system; the FAT partition is
R/boot); --dna: DNA given instead of read.
Exit codes: 0 OK, 1 DNA unreadable (identity unchanged, new try at the next boot).
"""
import argparse
import os
import socket
import subprocess
import sys
import time
import tomllib
from pathlib import Path

import identity

DISK, PARTITION = "/dev/mmcblk0", "/dev/mmcblk0p2"


def write(p, text, mode=None):
    p.parent.mkdir(parents=True, exist_ok=True)
    tmp = p.with_name(p.name + ".tmp")
    tmp.write_text(text)
    if mode is not None:
        tmp.chmod(mode)
    tmp.replace(p)


def run(*cmd):
    r = subprocess.run(cmd, capture_output=True, text=True)
    print(f"  {' '.join(cmd)}: code {r.returncode}" + (f" ({r.stderr.strip()})" if r.returncode else ""), flush=True)
    return r.returncode


def network_identity(R, dna, on_board):
    """Host name and MAC; the MAC is applied by systemd-networkd (drop-in of the .network file)."""
    name, mac = identity.hostname(dna), identity.mac(dna)
    write(R / "etc/hostname", name + "\n")
    write(R / "etc/hosts", f"127.0.0.1 localhost\n127.0.1.1 {name}\n")
    write(R / "etc/systemd/network/20-eth0.network.d/node-mac.conf",
          f"# node-firstboot: MAC derived from the DNA {dna:015x}\n[Link]\nMACAddress={mac}\n")
    if on_board:
        socket.sethostname(name)
    return name, mac


def first_boot(R, on_board):
    for k in (R / "etc/ssh").glob("ssh_host_*"):
        k.unlink()
    if on_board:
        run("ssh-keygen", "-A")
        mid = R / "etc/machine-id"
        if not mid.exists() or mid.read_text().strip() in ("", "uninitialized"):
            run("systemd-machine-id-setup")
        # partition 2 grown to the end of the card, then its file system (online)
        r = subprocess.run(["sfdisk", "-N", "2", "--no-reread", "--force", DISK], input=", +\n",
                           capture_output=True, text=True)
        print(f"  sfdisk -N 2: code {r.returncode}", flush=True)
        if r.returncode == 0:
            run("partx", "-u", DISK)
            run("resize2fs", PARTITION)


def ssh_keys(R):
    """authorized_keys of the FAT partition installed for root, if present and different."""
    src = R / "boot/authorized_keys"
    if not src.is_file():
        return
    keys = "".join(line.strip() + "\n" for line in src.read_text(errors="replace").splitlines()
                   if line.strip() and not line.lstrip().startswith("#"))
    dst = R / "root/.ssh/authorized_keys"
    if dst.is_file() and dst.read_text() == keys:
        return
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.parent.chmod(0o700)
    write(dst, keys, 0o600)
    print(f"node-firstboot: {len(keys.splitlines())} SSH keys installed from {src}", flush=True)


def main():
    ap = argparse.ArgumentParser(description="Node identity derived from the Zynq DNA, SSH access key")
    ap.add_argument("--root", type=Path, default=Path("/"))
    ap.add_argument("--dna", help="DNA (15 hexadecimal digits), instead of the read in the timebase")
    a = ap.parse_args()
    R = a.root
    on_board = R == Path("/")
    ssh_keys(R)
    flag = R / "etc/node/first-boot"
    fid = R / "etc/node/identity.toml"
    if a.dna:
        dna, ok, h = int(a.dna, 16), True, 0
    else:
        try:
            dna, ok, h = identity.read(wait=20.0)
            end = time.monotonic() + 2.0
            while not ok and time.monotonic() < end:          # DNA read: 59 cycles after the reset
                time.sleep(0.1)
                dna, ok, h = identity.read()
        except OSError as e:
            print(f"node-firstboot: {e}", flush=True)
            return 1
        if not ok:
            print("node-firstboot: DNA not valid (timebase without DNA read?)", flush=True)
            return 1
    try:
        old = tomllib.loads(fid.read_text())
    except (OSError, tomllib.TOMLDecodeError):
        old = {}
    first = flag.exists()
    if not first and old.get("dna") == f"{dna:015x}":
        print(f"node-firstboot: identity unchanged ({old.get('hostname')}, DNA {dna:015x})", flush=True)
        return 0
    if first:
        print(f"node-firstboot: first boot, DNA {dna:015x}", flush=True)
        first_boot(R, on_board)
    else:
        print(f"node-firstboot: DNA {dna:015x} differs from identity.toml ({old.get('dna')}): "
              "SD card on another board, name and MAC redone", flush=True)
    name, mac = network_identity(R, dna, on_board)
    image = (R / "etc/node/image").read_text().strip() if (R / "etc/node/image").exists() else "unknown"
    write(fid, f'# node-firstboot\ndna = "{dna:015x}"\nmac = "{mac}"\nhostname = "{name}"\nimage = "{image}"\n'
               f'first_boot_build_hash = "{h:08x}"\ndate = "{time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}"\n')
    flag.unlink(missing_ok=True)
    os.sync()
    print(f"node-firstboot: {name}, MAC {mac}, {fid}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env bash
# G5 of the guide (docs/guide.html, "Install the node software") as a script: the same commands, in the same order,
# with the same comments. Each part is wrapped in { ... } 2>&1 | tee build/logs/G5/<step>.log, then checked against
# the guide's "Expected" lines (expect); a summary is printed at the end.
# Generated from the guide: change G5 in the guide first, then this script.
#
# Usage, from the repository folder, after G4 (root file system in build/rootfs/base):
#   scripts/G5_install_node.sh            full output of every command, then the summary
#   scripts/G5_install_node.sh --quiet    only one PASS / FAIL line per step, then the summary
# Asks for the sudo password at the start. Takes 2 to 5 minutes (Python of the board through qemu). Can be run again:
# the files are installed again over the previous ones. Exit code: 0 if every step passes, 1 otherwise.
set -u -o pipefail
cd "$(dirname "$0")/.."

[ -d build/rootfs/base/usr/bin ] || { echo "build/rootfs/base not found: run G4 first" >&2; exit 2; }
if mount | grep -q "build/rootfs/base/proc"; then
    echo "build/rootfs/base/proc is mounted (interrupted run?): sudo umount build/rootfs/base/proc" >&2
    exit 2
fi
sudo -v || exit 2
# /proc of the chroot is never left mounted, even if the script is interrupted
trap 'sudo umount build/rootfs/base/proc 2> /dev/null' EXIT

# --quiet: the commands' output only goes to the logs; the PASS / FAIL lines and the summary go to fd 3
exec 3>&1
QUIET=0
if [ "${1:-}" = "--quiet" ]; then
    QUIET=1
    exec 1> /dev/null
fi

n_pass=0
n_fail=0
failed=()

# step NAME: start of a step, its output goes to build/logs/G5/NAME.log
step() {
    STEP=$1
    OUT=build/logs/G5/$1.log
    mkdir -p build/logs/G5
    echo
    echo "==================== $1"
}

# expect [PATTERN...]: the step passes if every PATTERN (from the guide's Expected lines) is found in its output,
# and if no !PATTERN is found
expect() {
    local ok=1
    for p in "$@"; do
        if [ "${p:0:1}" = "!" ]; then
            grep -qE -- "${p:1}" "$OUT" && { ok=0; echo ">>> found: ${p:1}" >&3; }
        else
            grep -qE -- "$p" "$OUT" || { ok=0; echo ">>> missing: $p" >&3; }
        fi
    done
    if [ "$ok" = 1 ]; then
        n_pass=$((n_pass + 1))
        printf '>>> %-15s PASS\n' "$STEP:" >&3
    else
        n_fail=$((n_fail + 1))
        failed+=("$STEP")
        printf '>>> %-15s FAIL (see %s)\n' "$STEP:" "$OUT" >&3
    fi
}

ROOTFS_BASE=build/rootfs/base
IN_ROOTFS="sudo chroot $ROOTFS_BASE env LC_ALL=C.UTF-8"

# Board identity, installed in /opt/node, checked with the Python of the board
step identity
{
sudo install -D -m 644 node/python/identity.py $ROOTFS_BASE/opt/node/identity.py
$IN_ROOTFS python3 /opt/node/identity.py compute 1f2e3d4c5b6a798
# Expected: DNA 1f2e3d4c5b6a798: node-0e59f38f 02:5a:0e:59:f3:8f
$IN_ROOTFS python3 /opt/node/identity.py read
# Expected, off the board: identity: no UIO device named timebase
} 2>&1 | tee "$OUT"
expect 'node-0e59f38f 02:5a:0e:59:f3:8f$' 'identity: no UIO device named timebase$'

# Timebase registers: decoding of a test log entry (PPS lost, 2 s at 61.44 MHz), then status off the board
step timebase
{
sudo install -D -m 644 node/python/sys_timebase.py $ROOTFS_BASE/opt/node/sys_timebase.py
$IN_ROOTFS python3 -c "import sys; sys.path.insert(0, '/opt/node'); import sys_timebase as t; print(t.decode_entry(122880000, 0x00810003, 61440000))"
# Expected:            122880000       2.000000 s timebase PPS_LOST      error code=0x81 arg=3
$IN_ROOTFS python3 /opt/node/sys_timebase.py status
# Expected, off the board: sys_timebase: no UIO device named timebase
} 2>&1 | tee "$OUT"
expect 'timebase PPS_LOST +error code=0x81 arg=3$' 'sys_timebase: no UIO device named timebase$'

# Safety registers: decoding of a test SAFETY_STATUS (state at start-up: ILK and LCLK latched), then status off the board
step safety
{
sudo install -D -m 644 node/python/sys_safety.py $ROOTFS_BASE/opt/node/sys_safety.py
$IN_ROOTFS python3 -c "import sys; sys.path.insert(0, '/opt/node'); import sys_safety as s; print(s.decode_status(0x9B))"
# Expected: 0x0000009B: inputs ilk_ok 1, estop_n 1, gpi_spare 0, l_clk present; latched ILK 1, ESTOP 0, HPA_WDG 0,
#           LCLK 1; manual 0, forced 0, HPA armed 0; outputs 0x00, JD readback 0x00     (on one line)
$IN_ROOTFS python3 /opt/node/sys_safety.py status
# Expected, off the board: sys_safety: no UIO device named safety
} 2>&1 | tee "$OUT"
expect 'latched ILK 1, ESTOP 0, HPA_WDG 0, LCLK 1;' 'sys_safety: no UIO device named safety$'

# AD9361 in FDD: GPIO ioctl numbers (they hold the structure sizes, which must match the kernel's), then a run off the board
step txrx-enable
{
sudo install -D -m 644 node/python/ad9361_txrx_enable.py $ROOTFS_BASE/opt/node/ad9361_txrx_enable.py
$IN_ROOTFS python3 -c "import sys; sys.path.insert(0, '/opt/node'); import ad9361_txrx_enable as e; print(' '.join(f'0x{x:08X}' for x in (e.GET_CHIPINFO, e.GET_LINEINFO, e.GET_LINE, e.SET_VALUES)))"
# Expected: 0x8044B401 0xC100B405 0xC250B407 0xC010B40F
$IN_ROOTFS python3 /opt/node/ad9361_txrx_enable.py
# Expected, off the board: ad9361_txrx_enable: zynq_gpio chip or line not found
} 2>&1 | tee "$OUT"
expect '^0x8044B401 0xC100B405 0xC250B407 0xC010B40F$' 'ad9361_txrx_enable: zynq_gpio chip or line not found$'

# WTE: words of a test channel set (TX1 0.5 at 0 deg; TX2 0.5 at 90 deg, delay 3.7 samples), then status off the board
step wte
{
sudo install -D -m 644 node/python/tx_wte.py $ROOTFS_BASE/opt/node/tx_wte.py
$IN_ROOTFS python3 -c "import sys; sys.path.insert(0, '/opt/node'); import tx_wte as w; print(' '.join(f'{x:08X}' for x in w.cset_words(dict(amp1=0.5, phase1_deg=0, delay1=0, amp2=0.5, phase2_deg=90, delay2=3.7), 2.4e9, 15.625e6, 0)))"
# Expected: 40000000 00000000 00004000 00002D03
$IN_ROOTFS python3 /opt/node/tx_wte.py status
# Expected, off the board: tx_wte: no UIO device named wte
} 2>&1 | tee "$OUT"
expect '^40000000 00000000 00004000 00002D03$' 'tx_wte: no UIO device named wte$'

# RX beam: words of a test beam set (RX1 1.0 at 30 deg, delay 2.5; RX2 0.7 at -45 deg, delay 17.3; carrier rotation at 2.4 GHz), then status off the board
step rx-bf
{
sudo install -D -m 644 node/python/rx_bf.py $ROOTFS_BASE/opt/node/rx_bf.py
$IN_ROOTFS python3 -c "import sys; sys.path.insert(0, '/opt/node'); import rx_bf as r; print(' '.join(f'{x:08X}' for x in r.bset_words(dict(amp1=1.0, phase1_deg=30, delay1=2.5, amp2=0.7, phase2_deg=-45, delay2=17.3), 2.4e9, 15.625e6, 1)))"
# Expected: 6ED93FFF 00002002 D753B02B 00001311
$IN_ROOTFS python3 /opt/node/rx_bf.py status
# Expected, off the board: rx_bf: no UIO device named rx_bf
} 2>&1 | tee "$OUT"
expect '^6ED93FFF 00002002 D753B02B 00001311$' 'rx_bf: no UIO device named rx_bf$'

# AD9361 settings: schema check of an empty params file (no radio access)
step ad9361-config
{
sudo install -D -m 644 node/python/ad9361_config.py $ROOTFS_BASE/opt/node/ad9361_config.py
$IN_ROOTFS python3 /opt/node/ad9361_config.py /dev/null --check; echo "exit code $?"
# Expected: ad9361_config: /dev/null: missing section: [radio]
#           exit code 2
} 2>&1 | tee "$OUT"
expect 'missing section: \[radio\]$' '^exit code 2$'

# Updates: a package with a wrong sha256, then a package that is not a tar, are refused before any write
step update
{
sudo install -D -m 644 node/python/node_update.py $ROOTFS_BASE/opt/node/node_update.py
$IN_ROOTFS python3 -c "import sys, hashlib; sys.path.insert(0, '/opt/node'); import node_update as u
for data, sha in ((b'x', '0' * 64), (b'x', hashlib.sha256(b'x').hexdigest())):
    try: u.check_package(data, sha)
    except u.UpdateError as e: print(e.code, e)"
# Expected: SHA256 sha256 of the package 2d711642b726b04401627ca9fbac32f5c8530fb1903cc4db02258717921a4881, expected 0000…
#           PACKAGE unreadable tar: …
} 2>&1 | tee "$OUT"
expect '^SHA256 sha256 of the package 2d711642' '^PACKAGE unreadable tar'

# First boot: run in a test tree /tmp/fb of the root file system (given DNA, test key on its BOOT partition), then a
# second run (next boot); the test tree is removed at the end
step firstboot
{
sudo install -D -m 644 node/python/node_firstboot.py $ROOTFS_BASE/opt/node/node_firstboot.py
$IN_ROOTFS sh -c 'R=/tmp/fb; mkdir -p $R/etc/node $R/boot && touch $R/etc/node/first-boot \
  && echo "ssh-ed25519 AAAATEST user@pc" > $R/boot/authorized_keys \
  && python3 /opt/node/node_firstboot.py --root $R --dna 1f2e3d4c5b6a798 \
  && cat $R/etc/hostname $R/etc/systemd/network/20-eth0.network.d/node-mac.conf $R/root/.ssh/authorized_keys \
  && stat -c "%a %n" $R/root/.ssh $R/root/.ssh/authorized_keys \
  && python3 /opt/node/node_firstboot.py --root $R --dna 1f2e3d4c5b6a798; rm -rf $R'
# Expected: node-firstboot: 1 SSH keys installed from /tmp/fb/boot/authorized_keys
#           node-firstboot: first boot, DNA 1f2e3d4c5b6a798
#           node-firstboot: node-0e59f38f, MAC 02:5a:0e:59:f3:8f, /tmp/fb/etc/node/identity.toml
#           node-0e59f38f
#           # node-firstboot: MAC derived from the DNA 1f2e3d4c5b6a798
#           [Link]
#           MACAddress=02:5a:0e:59:f3:8f
#           ssh-ed25519 AAAATEST user@pc
#           700 /tmp/fb/root/.ssh
#           600 /tmp/fb/root/.ssh/authorized_keys
#           node-firstboot: identity unchanged (node-0e59f38f, DNA 1f2e3d4c5b6a798)
} 2>&1 | tee "$OUT"
expect 'first boot, DNA 1f2e3d4c5b6a798$' '^MACAddress=02:5a:0e:59:f3:8f$' '^ssh-ed25519 AAAATEST user@pc$' '^700 /tmp/fb/root/.ssh$' '^600 /tmp/fb/root/.ssh/authorized_keys$' 'identity unchanged \(node-0e59f38f, DNA 1f2e3d4c5b6a798\)$'

# Node service and its configuration; import of all its modules by the Python of the board
step noded
{
sudo install -D -m 644 node/python/noded.py $ROOTFS_BASE/opt/node/noded.py
sudo install -D -m 644 node/config/noded.toml $ROOTFS_BASE/etc/node/noded.toml
$IN_ROOTFS python3 /opt/node/noded.py --help
# Expected: usage: noded.py [-h] [--config CONFIG]
#           noded: node service
#           (then the options)
} 2>&1 | tee "$OUT"
expect '^usage: noded.py \[-h\] \[--config CONFIG\]$' '!Traceback'

# Services started at boot and default RX calibration (/proc mounted for systemctl, as in G4)
step services
{
sudo install -m 644 node/systemd/node-firstboot.service node/systemd/noded.service node/systemd/node-update-guard.service \
  node/systemd/node-update-guard.timer $ROOTFS_BASE/etc/systemd/system/
sudo install -D -m 644 node/config/cal_rx.toml $ROOTFS_BASE/etc/node/cal_rx.toml
sudo mount -t proc proc $ROOTFS_BASE/proc
$IN_ROOTFS systemctl enable node-firstboot.service noded.service node-update-guard.timer
$IN_ROOTFS systemctl is-enabled node-firstboot.service noded.service node-update-guard.timer
sudo umount $ROOTFS_BASE/proc
# Expected: 3 Created symlink lines (multi-user.target.wants, timers.target.wants), then enabled 3 times
} 2>&1 | tee "$OUT"
expect '^enabled$' '!disabled' '!Failed'

[ "$QUIET" = 1 ] || echo
echo "G5: $n_pass passed, $n_fail failed${failed[*]:+ (${failed[*]})}" >&3
[ "$n_fail" = 0 ]

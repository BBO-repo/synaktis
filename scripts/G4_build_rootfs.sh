#!/usr/bin/env bash
# G4 of the guide (docs/guide.html, "Build the root file system") as a script: the same commands, in the same order,
# with the same comments. Each part is wrapped in { ... } 2>&1 | tee build/logs/G4/<step>.log, then checked against
# the guide's "Expected" lines (expect); a summary is printed at the end. Variable assignments are placed just
# before their part, so that the next parts keep them.
# Generated from the guide: change G4 in the guide first, then this script.
#
# Usage, from the repository folder, after G3 (kernel modules in build/linux), with a fresh build/rootfs:
#   scripts/G4_build_rootfs.sh            full output of every command, then the summary
#   scripts/G4_build_rootfs.sh --quiet    only one PASS / FAIL line per step, then the summary
# Asks for the sudo password at the start, and for the root password of the nodes (typed twice) on the way.
# Takes 30 to 50 minutes. Output: build/rootfs/base. Exit code: 0 if every step passes, 1 otherwise.
set -u -o pipefail
cd "$(dirname "$0")/.."

if [ -e build/rootfs/base ]; then
    echo "build/rootfs/base already exists: check that nothing is mounted inside (mount | grep build/rootfs)," >&2
    echo "then remove it with: sudo rm -rf build/rootfs" >&2
    exit 2
fi
[ -d build/linux ] || { echo "build/linux not found: run G3 first (kernel modules)" >&2; exit 2; }
sudo -v || exit 2
# /proc and /dev/pts of the chroot are never left mounted, even if the script is interrupted
trap 'sudo umount build/rootfs/base/dev/pts build/rootfs/base/proc 2> /dev/null' EXIT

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

# step NAME: start of a step, its output goes to build/logs/G4/NAME.log
step() {
    STEP=$1
    OUT=build/logs/G4/$1.log
    mkdir -p build/logs/G4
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

mkdir -p build/rootfs

# Debian archive keys (Debian 13): Debian's package, checked, then unpacked into build/rootfs/keyring (not installed)
step keys
{
curl -fsSLo build/rootfs/debian-archive-keyring.deb \
  https://deb.debian.org/debian/pool/main/d/debian-archive-keyring/debian-archive-keyring_2025.1_all.deb
echo "9ea7778e443144ca490668737a8ab22dd3e748bb99e805e22ec055abeb3c7fac  build/rootfs/debian-archive-keyring.deb" | sha256sum -c
# Expected: build/rootfs/debian-archive-keyring.deb: OK
dpkg-deb -x build/rootfs/debian-archive-keyring.deb build/rootfs/keyring
} 2>&1 | tee "$OUT"
expect 'debian-archive-keyring[.]deb: OK$'

# Base system, Debian 13 for 32-bit ARM, in two stages: download, then installation through qemu-arm-static (10 to 20 minutes)
ROOTFS_BASE=build/rootfs/base
step base
{
sudo debootstrap --arch=armhf --foreign \
  --keyring=build/rootfs/keyring/usr/share/keyrings/debian-archive-keyring.gpg \
  trixie $ROOTFS_BASE http://deb.debian.org/debian
sudo cp /usr/bin/qemu-arm-static $ROOTFS_BASE/usr/bin/
sudo chroot $ROOTFS_BASE /debootstrap/debootstrap --second-stage
# Expected, at the end: I: Base system installed successfully.
} 2>&1 | tee "$OUT"
expect 'Base system installed successfully'

# Node packages (10 to 30 minutes): policy-rc.d keeps any service from starting inside the chroot; /proc and /dev/pts
# mounted during the installation; no question asked (default answers), C locale (the French locale of the VM is unknown there)
IN_ROOTFS="sudo chroot $ROOTFS_BASE env LC_ALL=C.UTF-8 DEBIAN_FRONTEND=noninteractive"
step packages
{
printf '#!/bin/sh\nexit 101\n' | sudo tee $ROOTFS_BASE/usr/sbin/policy-rc.d > /dev/null
sudo chmod 755 $ROOTFS_BASE/usr/sbin/policy-rc.d
sudo mount -t proc proc $ROOTFS_BASE/proc
sudo mount --bind /dev/pts $ROOTFS_BASE/dev/pts
$IN_ROOTFS apt-get update
$IN_ROOTFS apt-get install -y \
  systemd-sysv openssh-server avahi-daemon libnss-mdns chrony iiod libiio-utils \
  python3 python3-numpy python3-zmq python3-libiio iperf3 ethtool libubootenv-tool fdisk e2fsprogs
$IN_ROOTFS apt-get clean
$IN_ROOTFS python3 --version
sudo umount $ROOTFS_BASE/dev/pts $ROOTFS_BASE/proc
# Expected: no line starting with E: in the apt-get output, then Python 3.13.x
} 2>&1 | tee "$OUT"
expect '^Python 3[.]13[.]' '!^E: '

# Root password (serial console), the same for all the nodes: typed twice
step root-password
{
sudo chroot $ROOTFS_BASE passwd root
# Expected: passwd: password updated successfully
} 2>&1 | tee "$OUT" >&3
expect 'password updated successfully'

# Mounts: root file system on the 2nd partition of the SD card, FAT partition on /boot
IN_ROOTFS="sudo chroot $ROOTFS_BASE env LC_ALL=C.UTF-8 DEBIAN_FRONTEND=noninteractive"
step config
{
printf '/dev/mmcblk0p2 / ext4 defaults 0 1\n/dev/mmcblk0p1 /boot vfat defaults 0 2\n' | sudo tee $ROOTFS_BASE/etc/fstab > /dev/null
# Network: DHCP on end0 with link-local fallback (no other network file); NTP server: the PC
sudo rm -f $ROOTFS_BASE/etc/systemd/network/*.network
sudo install -m 644 rootfs/20-eth0.network $ROOTFS_BASE/etc/systemd/network/
sudo mkdir -p $ROOTFS_BASE/etc/chrony/sources.d
echo 'server 192.168.2.1 iburst' | sudo tee $ROOTFS_BASE/etc/chrony/sources.d/pc.sources > /dev/null
# Hooks of ifupdown for chrony removed: run at boot before the network has its address, they mark the PC offline for
# good (the network is set by systemd-networkd, which does not call them back); chrony then keeps polling the PC
sudo rm -f $ROOTFS_BASE/etc/network/if-up.d/chrony $ROOTFS_BASE/etc/network/if-post-down.d/chrony
# Provisional name, replaced at the first boot
echo node-new | sudo tee $ROOTFS_BASE/etc/hostname > /dev/null
printf '127.0.0.1 localhost\n127.0.1.1 node-new\n' | sudo tee $ROOTFS_BASE/etc/hosts > /dev/null
# U-Boot environment and hardware watchdog
sudo install -m 644 rootfs/fw_env.config $ROOTFS_BASE/etc/fw_env.config
sudo install -D -m 644 rootfs/node-watchdog.conf $ROOTFS_BASE/etc/systemd/system.conf.d/node-watchdog.conf
# Kernel modules (G3), installed with their index (depmod)
sudo make -C external/linux O=$PWD/build/linux ARCH=arm CROSS_COMPILE=arm-linux-gnueabihf- \
  INSTALL_MOD_PATH=$PWD/$ROOTFS_BASE modules_install > /dev/null
ls $ROOTFS_BASE/lib/modules
# Expected: 6.12.0-g40201abd70d8 (kernel version)
# Services enabled at boot; no questions on the console at the first boot (/proc mounted, C locale: no warnings)
sudo mount -t proc proc $ROOTFS_BASE/proc
$IN_ROOTFS systemctl enable systemd-networkd ssh avahi-daemon chrony iiod
$IN_ROOTFS systemctl mask systemd-firstboot.service
sudo umount $ROOTFS_BASE/proc
# Expected: Created symlink lines (networkd, then systemd-firstboot.service → /dev/null), no error
cat $ROOTFS_BASE/etc/fstab $ROOTFS_BASE/etc/hostname; ls $ROOTFS_BASE/etc/systemd/network
# Expected: the 2 lines of fstab, node-new, 20-eth0.network
} 2>&1 | tee "$OUT"
expect '^/dev/mmcblk0p1 /boot vfat' '^6[.]12[.]0-g40201abd70d8$' 'systemd-firstboot[.]service. → ./dev/null' '^node-new$' '^20-eth0[.]network$'

[ "$QUIET" = 1 ] || echo
echo "G4: $n_pass passed, $n_fail failed${failed[*]:+ (${failed[*]})}" >&3
[ "$n_fail" = 0 ]

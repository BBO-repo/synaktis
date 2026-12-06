#!/usr/bin/env bash
# G6 of the guide (docs/guide.html, "Assemble the SD card image") as a script: the same commands, in the same order,
# with the same comments. Each part is wrapped in { ... } 2>&1 | tee build/logs/G6/<step>.log, then checked against
# the guide's "Expected" lines (expect); a summary is printed at the end. The variables used by the next parts
# (IMAGE_VERSION, ROOTFS_BASE, IMAGE_ROOT, IMAGE_FILE) are set just before their part, so that the next parts keep
# them.
# Generated from the guide: change G6 in the guide first, then this script.
#
# Usage, from the repository folder, after G2 to G5 (build/fpga, build/boot, build/rootfs/base with the node
# software), with the shared folder mounted on /mnt/share:
#   scripts/G6_build_image.sh            full output of every command, then the summary
#   scripts/G6_build_image.sh --quiet    only one PASS / FAIL line per step, then the summary
# Asks for the sudo password at the start. Takes 2 to 5 minutes. Output: build/image/node-<date>-<commit>.img and its
# .sha256, copied into /mnt/share/out. Can be run again: build/image is redone. Exit code: 0 if every step passes,
# 1 otherwise.
set -u -o pipefail
cd "$(dirname "$0")/.."

for f in build/fpga/system_top.bit build/boot/BOOT.BIN build/boot/boot.scr build/boot/zImage \
         build/rootfs/base/opt/node/noded.py; do
    [ -f "$f" ] || { echo "$f not found: run G2 to G5 first" >&2; exit 2; }
done
mountpoint -q /mnt/share || { echo "/mnt/share is not mounted (shared folder of the VM, C3)" >&2; exit 2; }
if mount | grep -qE "build/(rootfs|image)"; then
    echo "something is mounted under build/rootfs or build/image (interrupted run?):" >&2
    mount | grep -E "build/(rootfs|image)" >&2
    exit 2
fi
sudo -v || exit 2
# mounts and loop devices of the image are always released, even if the script is interrupted
cleanup() {
    sudo umount build/image/mnt_boot build/image/mnt_root 2> /dev/null
    for l in $(losetup -a | grep "$PWD/build/image/" | cut -d: -f1); do sudo losetup -d "$l"; done
}
trap cleanup EXIT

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

# step NAME: start of a step, its output goes to build/logs/G6/NAME.log
step() {
    STEP=$1
    OUT=build/logs/G6/$1.log
    mkdir -p build/logs/G6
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

IMAGE_DIR=build/image

# 1. FAT partition: BOOT.BIN, boot.scr and the boot set current/ with its manifest; version of the image:
#    node-<UTC date>-<commit of the repository>
IMAGE_VERSION=node-$(date -u +%Y%m%d)-$(git rev-parse --short=8 HEAD)
step fat
{
rm -rf $IMAGE_DIR/fat
mkdir -p $IMAGE_DIR/fat/current
cp build/boot/BOOT.BIN build/boot/boot.scr $IMAGE_DIR/fat/
cp build/fpga/system_top.bit build/boot/zImage build/boot/zed-fmcomms3-xo.dtb build/boot/zed-fmcomms3-extref.dtb \
  $IMAGE_DIR/fat/current/
python3 pc/update_package.py manifest $IMAGE_DIR/fat/current --version $IMAGE_VERSION
python3 pc/update_package.py check $IMAGE_DIR/fat/current
ls $IMAGE_DIR/fat $IMAGE_DIR/fat/current
# Expected: the manifest (version node-<date>-<commit>, bit, date, [files]), then the 4 files OK,
#           bit of the manifest = USR_ACCESS of the bitstream = BIT_HASH of G2, check OK;
#           BOOT.BIN boot.scr current, then manifest.toml and the 4 files
} 2>&1 | tee "$OUT"
expect '^version node-[0-9]{8}-[0-9a-f]{8}, bit of the manifest [0-9a-f]{8}, USR_ACCESS of the bitstream [0-9a-f]{8}$' '^check OK$' '^BOOT.BIN$' '^zImage$' '!MISMATCH'

# 2. Root file system without identity: copy of build/rootfs/base (G4, G5), list of its Debian packages
ROOTFS_BASE=build/rootfs/base
IMAGE_ROOT=$IMAGE_DIR/root
IMAGE_VERSION=$(sed -n 's/^version = "\(.*\)"$/\1/p' $IMAGE_DIR/fat/current/manifest.toml)
step root
{
mount | grep build/rootfs                  # must print nothing
sudo rm -rf $IMAGE_ROOT
sudo cp -a $ROOTFS_BASE $IMAGE_ROOT
sudo chroot $IMAGE_ROOT dpkg-query -W -f '${Package} ${Version}\n' > $IMAGE_DIR/packages.txt
# No identity: empty machine-id, no SSH host keys (made in the VM by the package install), no random seed, logs or
# history; Python caches of the tests of G5 removed
sudo truncate -s 0 $IMAGE_ROOT/etc/machine-id
sudo sh -c "rm -f $IMAGE_ROOT/etc/ssh/ssh_host_* $IMAGE_ROOT/var/lib/systemd/random-seed $IMAGE_ROOT/root/.bash_history; \
  rm -rf $IMAGE_ROOT/var/log/journal/* $IMAGE_ROOT/var/cache/apt/*.bin $IMAGE_ROOT/tmp/*"
sudo find $IMAGE_ROOT/opt/node -name __pycache__ -prune -exec rm -rf {} +
# First-boot flag and version of the image (read by node_firstboot.py and noded)
sudo touch $IMAGE_ROOT/etc/node/first-boot
echo "$IMAGE_VERSION" | sudo tee $IMAGE_ROOT/etc/node/image > /dev/null
# Tools of the build removed: ARM emulator, ban on starting services
sudo rm -f $IMAGE_ROOT/usr/bin/qemu-arm-static $IMAGE_ROOT/usr/sbin/policy-rc.d
# Checks
echo "host keys: $(ls $IMAGE_ROOT/etc/ssh | grep -c ssh_host_), machine-id: $(stat -c %s $IMAGE_ROOT/etc/machine-id) bytes," \
  "caches: $(sudo find $IMAGE_ROOT/opt/node -name __pycache__ | wc -l), qemu: $(ls $IMAGE_ROOT/usr/bin | grep -c qemu)," \
  "SSH keys of root: $(sudo find $IMAGE_ROOT/root -name 'authorized_keys*' | wc -l), fixed addresses: $(grep -rlE '^\s*(Address|Gateway)=' $IMAGE_ROOT/etc/systemd/network | wc -l)"
cat $IMAGE_ROOT/etc/node/image $IMAGE_ROOT/etc/hostname; ls $IMAGE_ROOT/etc/node; wc -l < $IMAGE_DIR/packages.txt
# Expected: host keys: 0, machine-id: 0 bytes, caches: 0, qemu: 0, SSH keys of root: 0, fixed addresses: 0
#           (an empty /root/.ssh, made by the SSH packages, is normal: node_firstboot.py fills it)
#           node-<date>-<commit> (as in the manifest), node-new; cal_rx.toml first-boot image noded.toml;
#           about 220 (Debian packages)
} 2>&1 | tee "$OUT"
expect '^host keys: 0, machine-id: 0 bytes, caches: 0, qemu: 0, SSH keys of root: 0, fixed addresses: 0$' '^node-[0-9]{8}-[0-9a-f]{8}$' '^node-new$' '^first-boot$' '^noded.toml$'

# 3. Image: 3 GiB file (fits any 4 GB SD card; the root partition is grown at the first boot), DOS partition table:
#    FAT32 BOOT of 256 MiB (bootable), then ext4 rootfs; filled through a loop device, then its sha256
IMAGE_FILE=$IMAGE_DIR/$IMAGE_VERSION.img
step image
{
command -v sfdisk losetup mkfs.vfat mkfs.ext4
# Expected: 4 paths (mkfs.vfat missing: package dosfstools)
rm -f $IMAGE_FILE $IMAGE_FILE.sha256
truncate -s 3G $IMAGE_FILE
printf 'label: dos\n1MiB,256MiB,c,*\n,,83\n' | sfdisk -q $IMAGE_FILE
LOOP=$(sudo losetup -fP --show $IMAGE_FILE)
sudo mkfs.vfat -F 32 -n BOOT ${LOOP}p1 > /dev/null
sudo mkfs.ext4 -q -L rootfs ${LOOP}p2
mkdir -p $IMAGE_DIR/mnt_boot $IMAGE_DIR/mnt_root
sudo mount ${LOOP}p1 $IMAGE_DIR/mnt_boot
sudo mount ${LOOP}p2 $IMAGE_DIR/mnt_root
sudo cp -r $IMAGE_DIR/fat/. $IMAGE_DIR/mnt_boot/
sudo cp -a $IMAGE_ROOT/. $IMAGE_DIR/mnt_root/
df -h $IMAGE_DIR/mnt_boot $IMAGE_DIR/mnt_root | tail -2
sudo umount $IMAGE_DIR/mnt_boot $IMAGE_DIR/mnt_root
sudo losetup -d $LOOP
sfdisk -l $IMAGE_FILE | tail -2
(cd $IMAGE_DIR && sha256sum $IMAGE_VERSION.img | tee $IMAGE_VERSION.img.sha256)
# Expected: BOOT about 13 MiB used of 253 MiB, rootfs about 410 MiB used of 2.7 GiB; partitions .img1 (256M, W95 FAT32 (LBA),
#           boot flag *) and .img2 (about 2.7G, Linux); the sha256 of the image
} 2>&1 | tee "$OUT"
expect '^/usr/sbin/mkfs.vfat$' '\.img1 \* .* W95 FAT32 \(LBA\)$' '\.img2 .* Linux$' '^[0-9a-f]{64}  node-[0-9]{8}-[0-9a-f]{8}\.img$'

# Image and its sha256 into the shared folder (seen from Windows in D:\vm-share\out)
step share
{
mkdir -p /mnt/share/out
cp $IMAGE_FILE $IMAGE_FILE.sha256 /mnt/share/out/
ls -l /mnt/share/out
# Expected: node-<date>-<commit>.img (3 221 225 472 bytes) and its .sha256
} 2>&1 | tee "$OUT"
expect ' 3221225472 .*node-[0-9]{8}-[0-9a-f]{8}\.img$' 'node-[0-9]{8}-[0-9a-f]{8}\.img\.sha256$'

[ "$QUIET" = 1 ] || echo
echo "G6: $n_pass passed, $n_fail failed${failed[*]:+ (${failed[*]})}" >&3
[ "$n_fail" = 0 ]

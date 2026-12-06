#!/usr/bin/env bash
# G3 of the guide (docs/guide.html, "Build the boot files, kernel and device tree") as a script: the same commands,
# in the same order, with the same comments. Each part is wrapped in { ... } 2>&1 | tee build/logs/G3/<step>.log,
# then checked against the guide's "Expected" lines (expect); a summary is printed at the end.
# Generated from the guide: change G3 in the guide first, then this script.
#
# Usage, from the synaktis folder, in a terminal where the Vivado environment is loaded (E2), with the external
# sources (F1) and the XSA of G2 (build/fpga/system_top.xsa) ready:
#   scripts/G3_build_boot.sh            full output of every command, then the summary
#   scripts/G3_build_boot.sh --quiet    only one PASS / FAIL line per step, then the summary
# Takes 20 to 40 minutes (kernel). Outputs in build/boot. Exit code: 0 if every step passes, 1 otherwise.
set -u -o pipefail
cd "$(dirname "$0")/.."

command -v bootgen > /dev/null || { echo "bootgen not found: load the Vivado environment (E2)" >&2; exit 2; }
[ -f build/fpga/system_top.xsa ] || { echo "build/fpga/system_top.xsa not found: run G2 first" >&2; exit 2; }
# Same vitis command as in ~/.bashrc (E2): shell functions are not passed to scripts
vitis() { ( source /tools/Xilinx/2025.2/Vitis/settings64.sh && command vitis "$@" ); }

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

# step NAME: start of a step, its output goes to build/logs/G3/NAME.log
step() {
    STEP=$1
    OUT=build/logs/G3/$1.log
    mkdir -p build/logs/G3
    echo
    echo "==================== $1"
}

# expect [PATTERN...]: the step passes if every PATTERN (from the guide's Expected lines) is found in its output
expect() {
    local ok=1
    for p in "$@"; do
        grep -qE -- "$p" "$OUT" || { ok=0; echo ">>> missing: $p" >&3; }
    done
    if [ "$ok" = 1 ]; then
        n_pass=$((n_pass + 1))
        printf '>>> %-12s PASS\n' "$STEP:" >&3
    else
        n_fail=$((n_fail + 1))
        failed+=("$STEP")
        printf '>>> %-12s FAIL (see %s)\n' "$STEP:" "$OUT" >&3
    fi
}

mkdir -p build/boot

# Device tree, two variants: xo (crystal of the FMCOMMS3) and extref (external reference, -DSYNAKTIS_EXTREF)
step dtb
{
for v in xo extref; do
  def=""; [ $v = extref ] && def=-DSYNAKTIS_EXTREF
  cpp -nostdinc -undef -x assembler-with-cpp -D__DTS__ $def \
    -I external/linux/include -I external/linux/arch/arm/boot/dts -I external/linux/arch/arm/boot/dts/xilinx \
    kernel/zed-fmcomms3.dts -o build/boot/zed-fmcomms3-$v.pre.dts
  dtc -q -I dts -O dtb -@ -o build/boot/zed-fmcomms3-$v.dtb build/boot/zed-fmcomms3-$v.pre.dts
  echo "$v: $(dtc -q -I dtb -O dts build/boot/zed-fmcomms3-$v.dtb | grep -c xo-disable-use-ext-refclk) $(dtc -q -I dtb -O dts build/boot/zed-fmcomms3-$v.dtb | grep -c 'compatible = "generic-uio"')"
done
# Expected: xo: 0 5, then extref: 1 5
} 2>&1 | tee "$OUT"
expect '^xo: 0 5$' '^extref: 1 5$'

# Kernel (ADI, external/linux), built out of the source tree into build/linux (15 to 30 minutes)
step kernel
{
KERNEL_BUILD_DIR=$PWD/build/linux
KMAKE="make -C external/linux O=$KERNEL_BUILD_DIR ARCH=arm CROSS_COMPILE=arm-linux-gnueabihf-"
$KMAKE zynq_xcomm_adv7511_defconfig
external/linux/scripts/kconfig/merge_config.sh -m -O $KERNEL_BUILD_DIR $KERNEL_BUILD_DIR/.config kernel/synaktis.config
$KMAKE olddefconfig
grep -c -x -f <(grep '^CONFIG_' kernel/synaktis.config) $KERNEL_BUILD_DIR/.config
# Expected: 17 (all the options of kernel/synaktis.config kept)
$KMAKE -j$(nproc) zImage modules > build/linux.log 2>&1 && echo "kernel OK" || tail -20 build/linux.log
cp $KERNEL_BUILD_DIR/arch/arm/boot/zImage build/boot/ && ls -l build/boot/zImage
# Expected: kernel OK (full log in build/linux.log), then build/boot/zImage of about 8.5 MiB
} 2>&1 | tee "$OUT"
expect '^17$' '^kernel OK$'

# U-Boot (AMD, external/u-boot-xlnx), built out of the source tree into build/u-boot (about 5 minutes)
step u-boot
{
UBOOT_BUILD_DIR=$PWD/build/u-boot
UMAKE="make -C external/u-boot-xlnx O=$UBOOT_BUILD_DIR ARCH=arm CROSS_COMPILE=arm-linux-gnueabihf-"
$UMAKE xilinx_zynq_virt_defconfig
external/u-boot-xlnx/scripts/config --file $UBOOT_BUILD_DIR/.config \
  -e CMD_FPGA_LOADB -e BOOTCOUNT_LIMIT -e BOOTCOUNT_ENV --set-str DEFAULT_DEVICE_TREE zynq-zed -d TOOLS_MKEFICAPSULE
$UMAKE olddefconfig
grep -E "^CONFIG_(CMD_FPGA_LOADB|BOOTCOUNT_LIMIT|BOOTCOUNT_ENV|DEFAULT_DEVICE_TREE)=" $UBOOT_BUILD_DIR/.config
# Expected: the 4 options, DEFAULT_DEVICE_TREE="zynq-zed"
$UMAKE DEVICE_TREE=zynq-zed -j$(nproc) > build/u-boot.log 2>&1 && echo "u-boot OK" || tail -20 build/u-boot.log
cp $UBOOT_BUILD_DIR/u-boot.elf build/boot/ && ls -l build/boot/u-boot.elf
# Expected: u-boot OK (full log in build/u-boot.log), then build/boot/u-boot.elf of about 1 MiB
} 2>&1 | tee "$OUT"
expect '^CONFIG_DEFAULT_DEVICE_TREE="zynq-zed"$' '^CONFIG_CMD_FPGA_LOADB=y$' '^CONFIG_BOOTCOUNT_LIMIT=y$' '^CONFIG_BOOTCOUNT_ENV=y$' '^u-boot OK$'

# FSBL, generated by Vitis from the XSA of G2 (new Vitis workspace each time, about 5 minutes)
step fsbl
{
rm -rf build/vitis_fsbl
vitis -s boot/fsbl.py > build/fsbl.log 2>&1 && echo "fsbl OK" || tail -20 build/fsbl.log
cp build/vitis_fsbl/synaktis_platform/export/synaktis_platform/sw/boot/fsbl.elf build/boot/ && ls -l build/boot/fsbl.elf
# Expected: fsbl OK (full log in build/fsbl.log), then build/boot/fsbl.elf of about 570 KiB
} 2>&1 | tee "$OUT"
expect '^fsbl OK$' 'build/boot/fsbl[.]elf$'

# BOOT.BIN (FSBL + U-Boot) and boot.scr (U-Boot script)
step boot-bin
{
bootgen -arch zynq -image boot/boot.bif -o build/boot/BOOT.BIN -w on | grep -i "success\|error"
# Expected: [INFO]   : Bootimage generated successfully
mkimage -A arm -T script -C none -n "SYNAKTIS boot" -d boot/boot.cmd build/boot/boot.scr | head -2
# Expected: Image Name:   SYNAKTIS boot, then Created: ...
ls build/boot
# Expected: BOOT.BIN boot.scr fsbl.elf u-boot.elf zImage zed-fmcomms3-extref.dtb zed-fmcomms3-xo.dtb (and the two .pre.dts)
} 2>&1 | tee "$OUT"
expect 'Bootimage generated successfully' '^Image Name: +SYNAKTIS boot$' '^BOOT[.]BIN$' '^boot[.]scr$'

[ "$QUIET" = 1 ] || echo
echo "G3: $n_pass passed, $n_fail failed${failed[*]:+ (${failed[*]})}" >&3
[ "$n_fail" = 0 ]

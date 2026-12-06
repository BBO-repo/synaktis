# U-Boot script (boot.scr, built by mkimage), at the root of the FAT partition.
# Boot set ${bootset}: current, or previous when altbootcmd runs (bootcount > bootlimit while an update is tried);
# DTB ${refclk}: xo (crystal of the FMCOMMS3) or extref (external reference). The first boot of a new SD card
# creates the environment (uboot.env and uboot-redund.env). Any load error reboots the board: while an update is
# tried, U-Boot counts this failed boot.
# The kernel receives node.bootset and node.refclk, read by the node software (update, rollback, refclk).
if test -z "${bootlimit}"; then
    setenv bootlimit 3
    setenv altbootcmd 'setenv bootset previous; run bootcmd'
    setenv refclk xo
    setenv upgrade_available 0
    setenv bootcount 0
    echo "boot: environment initialised (bootlimit ${bootlimit}, refclk ${refclk})"
    saveenv
    saveenv
fi
if test -z "${bootset}"; then
    setenv bootset current
fi
if test "${refclk}" != "extref"; then
    setenv refclk xo
fi
if test ! -e mmc 0 ${bootset}/system_top.bit; then
    echo "boot: ${bootset}/system_top.bit missing"
    if test "${bootset}" = "current"; then setenv bootset previous; else setenv bootset current; fi
fi
echo "boot: boot set ${bootset}, DTB ${refclk}, upgrade_available ${upgrade_available}, bootcount ${bootcount}"
setenv bootargs "console=ttyPS0,115200 root=/dev/mmcblk0p2 rw rootwait earlycon uio_pdrv_genirq.of_id=generic-uio panic=10 node.bootset=${bootset} node.refclk=${refclk}"
echo "boot: loading the bitstream"
fatload mmc 0 0x4000000 ${bootset}/system_top.bit || reset
fpga loadb 0 0x4000000 ${filesize} || reset
fatload mmc 0 0x3000000 ${bootset}/zImage || reset
fatload mmc 0 0x2A00000 ${bootset}/zed-fmcomms3-${refclk}.dtb || reset
bootz 0x3000000 - 0x2A00000
echo "boot: bootz failed"
reset

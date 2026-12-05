# U-Boot script (boot.scr, built by mkimage), at the root of the FAT partition.
# Boot set ${jeu}: current, or previous when altbootcmd runs (bootcount > bootlimit while an update is tried);
# DTB ${refclk}: xo (crystal of the FMCOMMS3) or extref (external reference). The first boot of a new SD card
# creates the environment (uboot.env and uboot-redund.env). Any load error reboots the board: while an update is
# tried, U-Boot counts this failed boot.
# The names jeu, radar.jeu and radar.refclk are read by the node software (update and rollback): they will be
# renamed together with it.
if test -z "${bootlimit}"; then
    setenv bootlimit 3
    setenv altbootcmd 'setenv jeu previous; run bootcmd'
    setenv refclk xo
    setenv upgrade_available 0
    setenv bootcount 0
    echo "SYNAKTIS: environment initialised (bootlimit ${bootlimit}, refclk ${refclk})"
    saveenv
    saveenv
fi
if test -z "${jeu}"; then
    setenv jeu current
fi
if test "${refclk}" != "extref"; then
    setenv refclk xo
fi
if test ! -e mmc 0 ${jeu}/system_top.bit; then
    echo "SYNAKTIS: ${jeu}/system_top.bit missing"
    if test "${jeu}" = "current"; then setenv jeu previous; else setenv jeu current; fi
fi
echo "SYNAKTIS: boot set ${jeu}, DTB ${refclk}, upgrade_available ${upgrade_available}, bootcount ${bootcount}"
setenv bootargs "console=ttyPS0,115200 root=/dev/mmcblk0p2 rw rootwait earlycon uio_pdrv_genirq.of_id=generic-uio panic=10 radar.jeu=${jeu} radar.refclk=${refclk}"
echo "SYNAKTIS: loading the bitstream"
fatload mmc 0 0x4000000 ${jeu}/system_top.bit || reset
fpga loadb 0 0x4000000 ${filesize} || reset
fatload mmc 0 0x3000000 ${jeu}/zImage || reset
fatload mmc 0 0x2A00000 ${jeu}/zed-fmcomms3-${refclk}.dtb || reset
bootz 0x3000000 - 0x2A00000
echo "SYNAKTIS: bootz failed"
reset

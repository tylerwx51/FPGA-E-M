# U-Boot (SPL + proper) for the DE10-Nano, set up for FPGA-to-SDRAM streaming
# without Linux. Built by the flake as packages.x86_64-linux.uboot-de10-nano;
# hw/hps_ddr/Makefile (`make sdcard`) packs it into an SD card image.
#
# Changes from stock socfpga_de10_nano_defconfig:
#
# * qts/sdram_config.h: CFG_HPS_SDR_CTRLCFG_FPGAPORTRST is set to the
#   F2SDRAM_RESET_PORT_USED value from our Quartus handoff
#   (hw/hps_ddr/hps_isw_handoff/soc_system_hps_0/hps.xml). The SPL stores it
#   in sysmgr ISWGRP handoff register 3, and `bridge enable` writes it to
#   sdr.ctrlgrp.fpgaportrst and sets staticcfg.applycfg. Stock value 0x1FF
#   releases command port 0 + 4 read + 4 write FIFOs only; our two Avalon
#   ports (256-bit read-only + 256-bit write-only) use command ports 0 AND 1,
#   so the stock value would leave the write port in reset.
#   All other SDRAM settings (timings, CPORT* maps) stay as upstream: they
#   match the GHRD memory parameters we use, and Quartus' handoff does not
#   carry CPORT* register values at all (Intel's own generator,
#   tools/cv_bsp_generator/emif.py, hardcodes the same constants for every
#   design). The f2sdram port width/type/FIFO mapping is configured by the
#   FPGA image itself and latched by applycfg.
#
# * SPL finds U-Boot proper by MBR partition type 0xA2 (the partition the
#   Boot ROM loads the SPL from; u-boot.img sits 4 x 64 KiB into it), plus
#   the upstream board.c guard fix for that offset (see preConfigure).
#
# * Environment: never read from / written to the SD card (ENV_IS_NOWHERE),
#   so the built-in boot command always runs:
#     load fpga.rbf from FAT partition 1 (if present) and configure the FPGA,
#     then loop forever every 10 ms on the FPGA Manager's mode:
#       FPGA in user mode, ports in reset -> `bridge enable` (fpgaportrst
#         release + applycfg, latching the port setup of the design now loaded)
#       FPGA not in user mode, ports out of reset -> fpgaportrst = 0
#     JTAG configuration (quartus_pgm) never completes (CONF_DONE stays low)
#     while the FPGA-to-SDRAM ports are out of reset; with this loop the
#     ports drop into reset as soon as a reconfiguration starts and come back
#     when the new design is running, so `make program` just works.
#     (`bridge disable` is not used: on this build it crashes U-Boot.)
#     Linux is never booted. Ctrl-C on the UART breaks out to the prompt.
{ lib, pkgsCross, fpgaPortRst ? "0x3FF", debug ? false }:

pkgsCross.armv7l-hf-multiplatform.buildUBoot {
  defconfig = "socfpga_de10_nano_defconfig";
  extraMeta.platforms = [ "armv7l-linux" ];
  filesToInstall = [ "u-boot-with-spl.sfp" "u-boot.img" "spl/u-boot-spl.bin" ".config" "u-boot" "spl/u-boot-spl" "u-boot.map" "spl/u-boot-spl.map" ];

  # nixpkgs' cc-wrapper adds -fno-omit-frame-pointer; in Thumb-2 that reserves
  # r7, which drivers/fpga/socfpga.c's ldmia/stmia {r0-r7} copy loop clobbers.
  extraMakeFlags = [ "KCFLAGS=-fomit-frame-pointer" ];

  # (preConfigure, not postPatch: buildUBoot's own postPatch runs patchShebangs)
  preConfigure = ''
    substituteInPlace board/terasic/de10-nano/qts/sdram_config.h \
      --replace-fail "#define CFG_HPS_SDR_CTRLCFG_FPGAPORTRST			0x1FF" \
                     "#define CFG_HPS_SDR_CTRLCFG_FPGAPORTRST			${fpgaPortRst}"
    # Upstream fix "ARM: socfpga: fix dead guard on
    # board_spl_mmc_get_uboot_raw_sector()" (Aug 2026, not in v2026.10):
    # without it SPL loads "U-Boot" from the start of the 0xA2 partition,
    # i.e. itself, and hangs.
    substituteInPlace arch/arm/mach-socfpga/board.c \
      --replace-fail "defined(CONFIG_TARGET_SOCFPGA_ARRIA10)" "defined(CONFIG_ARCH_SOCFPGA_ARRIA10)" \
      --replace-fail "defined(CONFIG_TARGET_SOCFPGA_GEN5)" "defined(CONFIG_ARCH_SOCFPGA_GEN5)"
  '';

  extraConfig = ''
    CONFIG_USE_BOOTCOMMAND=y
    CONFIG_BOOTCOMMAND="if fatload mmc 0:1 0x01000000 fpga.rbf; then fpga load 0 0x01000000 ''${filesize}; fi; while true; do setexpr.l st *0xff706000; setexpr m ''${st} % 8; setexpr.l pr *0xffc25080; if itest ''${m} == 4; then if itest ''${pr} == 0; then bridge enable; echo FPGA in user mode: bridge enabled; fi; else if itest ''${pr} != 0; then mw.l 0xffc25080 0; echo FPGA reconfiguring: f2sdram ports held in reset; fi; fi; sleep 0.01; done"
    CONFIG_BOOTDELAY=1
    # CONFIG_ENV_IS_IN_MMC is not set
    CONFIG_ENV_IS_NOWHERE=y
    CONFIG_SYS_MMCSD_RAW_MODE_U_BOOT_USE_PARTITION_TYPE=y
  '' + lib.optionalString debug ''
    CONFIG_DEBUG_UART=y
    CONFIG_DEBUG_UART_NS16550=y
    CONFIG_DEBUG_UART_BASE=0xffc02000
    CONFIG_DEBUG_UART_CLOCK=100000000
    CONFIG_DEBUG_UART_SHIFT=2
    CONFIG_DEBUG_UART_SKIP_INIT=y
    CONFIG_DEBUG_UART_ANNOUNCE=y
    # CONFIG_SPL_DEBUG_UART is not set
    CONFIG_PANIC_HANG=y
  '';

  # Fail the build if Kconfig dropped any of the settings above.
  postConfigure = ''
    make olddefconfig
    for s in CONFIG_USE_BOOTCOMMAND=y CONFIG_ENV_IS_NOWHERE=y CONFIG_CMD_FAT=y \
             CONFIG_FPGA_SOCFPGA=y CONFIG_CMD_FPGA=y CONFIG_CMD_SLEEP=y \
             CONFIG_SYS_MMCSD_RAW_MODE_U_BOOT_USE_PARTITION_TYPE=y \
             CONFIG_SYS_MMCSD_RAW_MODE_U_BOOT_PARTITION_TYPE=0xa2; do
      grep -qx "$s" .config || { echo "missing $s in .config"; exit 1; }
    done
    grep -q '^CONFIG_BOOTCOMMAND=.*bridge enable' .config
    grep -q '^CONFIG_CMD_SETEXPR=y' .config && grep -q '^CONFIG_CMD_ITEST=y' .config
  '';
}

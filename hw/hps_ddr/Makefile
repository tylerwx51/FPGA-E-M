# HPS DDR3 over the f2sdram bridge: test design + U-Boot SD card.
# Run inside the dev shell (nix develop ../..).
#
#   make qsys      make_soc.tcl -> soc_system.qsys -> qsys-generate -> soc_system/
#   make pins      analysis & synthesis, then the HPS SDRAM pin-assignment script
#                  (adds the __hps_sdram_p0 I/O standard/OCT lines to ddr_test.qsf;
#                  only needed again if soc_system's memory interface changes)
#   make build     full compile -> output_files/ddr_test.sof, hps_isw_handoff/
#   make rbf       output_files/ddr_test.rbf (compressed, for U-Boot `fpga load`)
#   make uboot     nix build ../..#uboot-de10-nano -> build/uboot/
#   make sdcard    sdcard.img from build/uboot + RBF (default output_files/ddr_test.rbf)
#                  e.g. make sdcard RBF=../fdtd2d/output_files/fdtd2d.rbf
#   make program   load output_files/ddr_test.sof over JTAG
#   make status    decode the DDRT probe
#   make run       one run: make run MODE=0 BURST=32 MIB=4 SEED=0xA5
#   make sweep     write+verify, then read/write/both throughput at bursts 1..128
#   make sim       Verilator test of rtl/ddr_tester.sv against a behavioural f2sdram model

CABLE ?= DE-SoC [1-10.3]
RBF   ?= output_files/ddr_test.rbf
MODE  ?= 0
BURST ?= 32
MIB   ?= 4
SEED  ?= 0xA5

GEN := soc_system/synthesis/soc_system.qip

.PHONY: qsys pins build rbf uboot sdcard program status run sweep sim clean

qsys: $(GEN)
soc_system.qsys: make_soc.tcl
	qsys-script --script=make_soc.tcl
$(GEN): soc_system.qsys
	qsys-generate soc_system.qsys --synthesis=VERILOG --output-directory=soc_system \
	  --family="Cyclone V" --part=5CSEBA6U23I7

pins: $(GEN)
	quartus_map ddr_test
	quartus_sta -t soc_system/synthesis/submodules/hps_sdram_p0_pin_assignments.tcl ddr_test

output_files/ddr_test.sof: $(GEN) rtl/ddr_tester.sv rtl/ddr_test_top.sv ddr_test.qsf ddr_test.sdc
	QUARTUS_FULL_FIT=1 quartus_sh --flow compile ddr_test
build: output_files/ddr_test.sof

output_files/ddr_test.rbf: output_files/ddr_test.sof
	quartus_cpf -c -o bitstream_compression=on $< $@
rbf: output_files/ddr_test.rbf

uboot:
	nix build ../..#uboot-de10-nano -o build/uboot

sdcard: uboot $(RBF)
	scripts/mk_sdcard.sh build/uboot/u-boot-with-spl.sfp $(RBF) sdcard.img

program: output_files/ddr_test.sof
	quartus_pgm -c "$(CABLE)" -m JTAG -o "p;output_files/ddr_test.sof@2"

status:
	quartus_stp -t scripts/ddr_test.tcl status
run:
	quartus_stp -t scripts/ddr_test.tcl run $(MODE) $(BURST) $(MIB) $(SEED)
sweep:
	quartus_stp -t scripts/ddr_test.tcl sweep

sim:
	verilator --binary --timing -Wno-fatal -Wno-lint -Wno-style --top-module tb_tester \
	  -Mdir build/tb sim/tb_tester.sv rtl/ddr_tester.sv
	build/tb/Vtb_tester

clean:
	rm -rf db incremental_db output_files build soc_system soc_system.sopcinfo hps_sdram_p0_all_pins.txt sdcard.img

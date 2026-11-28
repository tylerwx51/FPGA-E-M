# Run inside the dev shell:  nix develop ../..  (or from the repo root: nix develop)
#
#   make gen       generate gen/*.hex and gen/fdtd_pkg.sv from scripts/params.py and scripts/scenes/
#   make test      Verilator run + bit-exact comparison against the NumPy model (SCENE=0|1)
#   make test-live same, with host-link frames (scene uploads, swaps, parameters)
#                  shifted in through the JTAG receiver mid-run (scripts/live_scenario.py)
#   make model     render the reference model only (build/model.png)
#   make build     incremental fit with qfit (tools/qfit, seconds) on top of the last
#                  Quartus compile -> build/qfit/fdtd2d.jam. When qfit cannot do the change
#                  it warns and runs the Quartus compile -> output_files/fdtd2d.sof (then
#                  records that as the next qfit base). FORCE_QUARTUS=1 skips qfit.
#                  If only ROM contents (gen/*.mif, e.g. the scene layout) changed since
#                  the last full fit, the dev shell's quartus_sh wrapper skips the fitter.
#   make fit       Quartus compile with the full fitter, always
#   make program   load the last build over JTAG (volatile; power-cycle restores flash
#                  image): the qfit build if it is the newest, else the .sof
#   make status    read the on-chip status probe (HDMI init, hot-plug, step counter)
#   make qfit-base record output_files/fdtd2d.sof as the qfit base (build does this itself)
#   make serve     web UI (tools/fdtd2d-server) for uploading scenes and setting parameters while it runs
#                  (http://localhost:$(PORT); add SERVE_ARGS=--dry-run to try it without a board).
#                  Waits for the board and loads output_files/fdtd2d.sof whenever the board is
#                  not running it (SERVE_ARGS=--no-program to only report that)

STEPS  ?= 600
BRIGHT ?= 0
SCENE  ?= 0
CABLE  ?= DE-SoC [1-10.3]
PORT   ?= 8000

RTL  := gen/fdtd_pkg.sv rtl/host_if.sv rtl/snap.sv rtl/ram_tdp.sv rtl/rom.sv rtl/fifo.sv \
        rtl/fdtd_engine.sv rtl/fdtd_srcgen.sv rtl/fdtd_core.sv rtl/video.sv
GEN  := gen/fdtd_pkg.sv $(foreach r,map_rle mat_lut srctab sine ramp pal,gen/$(r).hex gen/$(r).mif)
BID  := gen/build_id.hex

.PHONY: gen test test-live model sim lint qsys pins build fit rbf sdcard program status turbo serve clean qfit-base

gen: $(GEN)
$(GEN) &: scripts/params.py scripts/scenes/*.py scripts/gen_tables.py
	cd scripts && python3 gen_tables.py ../gen

# Fingerprint of the bitstream inputs (scripts/build_id.py); rewritten only
# when it changes, so it is checked every time but rarely triggers a rebuild.
$(BID): $(GEN) $(RTL) rtl/adv7513_init.sv rtl/fdtd2d_top.sv fdtd2d.qsf fdtd2d.sdc
	python3 scripts/build_id.py gen

build/obj/Vsim_top: $(GEN) $(BID) $(RTL) sim/ddr_model.sv sim/sim_top.sv sim/tb.cpp
	mkdir -p build
	verilator --cc --exe --build -O3 -j 0 --top-module sim_top \
	  -Wall -Wno-MULTIDRIVEN -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM \
	  -Mdir build/obj -o Vsim_top $(RTL) sim/ddr_model.sv sim/sim_top.sv sim/tb.cpp

sim: build/obj/Vsim_top
	./build/obj/Vsim_top $(STEPS) $(BRIGHT) $(SCENE)

test: sim
	cd scripts && python3 compare.py $(STEPS) $(BRIGHT) $(SCENE)

build/events.txt: scripts/live_scenario.py scripts/hostproto.py scripts/scenes/*.py
	mkdir -p build
	cd scripts && python3 live_scenario.py ../build/events.txt

# Two stops: step 716 checks the phased array's per-row source table (two
# wavelengths, steering, gains, an uncommitted table, a mid-run retune: steps
# 600-716) before the size change at 720 clears the fields, with long DDR
# stalls (+ddr_stalls, sim/ddr_model.sv) so the engines' row-start source
# capture is exercised the way the board's bridge does; step 800 checks the rest.
test-live: STEPS := 800
test-live: build/obj/Vsim_top build/events.txt
	./build/obj/Vsim_top 716 $(BRIGHT) 0 build/events.txt +ddr_stalls
	cd scripts && python3 compare.py 716 $(BRIGHT) 0 ../build/events.txt
	./build/obj/Vsim_top $(STEPS) $(BRIGHT) 0 build/events.txt
	cd scripts && python3 compare.py $(STEPS) $(BRIGHT) 0 ../build/events.txt

model: $(GEN)
	mkdir -p build
	cd scripts && python3 model.py $(STEPS) ../build/model.png $(SCENE)

lint: $(GEN) $(BID)
	verilator --lint-only -Wall -Wno-MULTIDRIVEN -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM -Wno-UNDRIVEN \
	  --top-module fdtd2d_top $(RTL) rtl/adv7513_init.sv rtl/fdtd2d_top.sv

# The HPS (only its FPGA-to-SDRAM bridge and DDR3 interface) comes from
# Platform Designer: ../hps_ddr/make_soc.tcl, shared with the DDR test design.
QSYS := soc_system/synthesis/soc_system.qip
qsys: $(QSYS)
soc_system.qsys: ../hps_ddr/make_soc.tcl
	qsys-script --script=../hps_ddr/make_soc.tcl
$(QSYS): soc_system.qsys
	qsys-generate soc_system.qsys --synthesis=VERILOG --output-directory=soc_system \
	  --family="Cyclone V" --part=5CSEBA6U23I7

# Re-run only if the memory interface changes; the result is already in fdtd2d.qsf.
pins: $(QSYS) $(GEN) $(BID)
	quartus_map fdtd2d
	quartus_sta -t soc_system/synthesis/submodules/hps_sdram_p0_pin_assignments.tcl fdtd2d

# scripts/build.sh. A Quartus compile records the build ID next to the .sof so
# `make serve` can tell whether the board runs it. A qfit build leaves
# output_files/ alone (the board keeps reporting the base's build ID).
# qfit: tools/qfit/README.md. QFIT is the qfit binary, YOSYS/SLANG Yosys and
# the yosys-slang plugin.
export QFIT  ?= $(abspath ../../tools/qfit/build/qfit)
export YOSYS ?= yosys
export SLANG
export FORCE_QUARTUS
build: $(QSYS) $(GEN) $(BID)
	@scripts/build.sh

fit: $(QSYS) $(GEN) $(BID)
	@scripts/build.sh fit

# SD card for the board: U-Boot sets up the DDR, loads this bitstream and
# enables the FPGA-to-SDRAM bridge (../hps_ddr/README, nix/uboot-de10-nano.nix).
rbf: output_files/fdtd2d.rbf
output_files/fdtd2d.rbf: output_files/fdtd2d.sof
	quartus_cpf -c -o bitstream_compression=on $< $@
sdcard: output_files/fdtd2d.rbf
	@[ ! -f build/qfit/active ] || echo "warning: the SD card gets the last Quartus build, not the qfit build in build/qfit (FORCE_QUARTUS=1 make build first)" >&2
	$(MAKE) -C ../hps_ddr sdcard RBF=$(CURDIR)/output_files/fdtd2d.rbf

program:
	@if [ -f build/qfit/active ]; then \
	  echo "program: build/qfit/fdtd2d.jam (qfit build)"; \
	  ../../tools/qfit/scripts/qfit-program.sh build/qfit/fdtd2d.jam; \
	else \
	  echo "program: output_files/fdtd2d.sof"; \
	  quartus_pgm -c "$(CABLE)" -m jtag -o "p;output_files/fdtd2d.sof@2"; \
	fi

status:
	quartus_stp -t scripts/read_status.tcl

qfit-base:
	../../tools/qfit/scripts/qfit-base.sh . build/qfit-base

turbo:   # TURBO=1 runs unlimited steps (measures full speed), TURBO=0 restores the switches
	quartus_stp -t scripts/read_status.tcl $(TURBO)

serve:
	cd ../../tools/fdtd2d-server && python3 server.py --port $(PORT) $(SERVE_ARGS)

clean:
	rm -rf build gen db incremental_db output_files soc_system soc_system.sopcinfo

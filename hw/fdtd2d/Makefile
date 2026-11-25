# Run inside the dev shell:  nix develop ../..  (or from the repo root: nix develop)
#
#   make gen       generate gen/*.hex and gen/fdtd_pkg.sv from scripts/params.py and scripts/scenes/
#   make test      Verilator run + bit-exact comparison against the NumPy model (SCENE=0|1)
#   make test-live same, with host-link frames (scene uploads, swaps, parameters)
#                  shifted in through the JTAG receiver mid-run (scripts/live_scenario.py)
#   make model     render the reference model only (build/model.png)
#   make build     Quartus compile -> output_files/fdtd2d.sof. If only ROM contents
#                  (gen/*.mif, e.g. the scene layout) changed since the last full fit,
#                  the dev shell's quartus_sh wrapper skips the fitter and patches them in.
#   make fit       Quartus compile with the full fitter, always
#   make program   load the .sof over JTAG (volatile; power-cycle restores flash image)
#   make status    read the on-chip status probe (HDMI init, hot-plug, step counter)
#   make serve     web UI (tools/fdtd2d-server) for uploading scenes and setting parameters while it runs
#                  (http://localhost:$(PORT); add SERVE_ARGS=--dry-run to try it without a board).
#                  Waits for the board and loads output_files/fdtd2d.sof whenever the board is
#                  not running it (SERVE_ARGS=--no-program to only report that)

STEPS  ?= 600
BRIGHT ?= 0
SCENE  ?= 0
CABLE  ?= DE-SoC [1-10.3]
PORT   ?= 8000

RTL  := gen/fdtd_pkg.sv rtl/host_if.sv rtl/snap.sv rtl/ram_tdp.sv rtl/rom.sv rtl/fdtd_core.sv rtl/video.sv
GEN  := gen/fdtd_pkg.sv $(foreach r,mat_map mat_lut sine ramp cmap,gen/$(r).hex gen/$(r).mif)
BID  := gen/build_id.hex

.PHONY: gen test test-live model sim lint build fit program status turbo serve clean

gen: $(GEN)
$(GEN) &: scripts/params.py scripts/scenes/*.py scripts/gen_tables.py
	cd scripts && python3 gen_tables.py ../gen

# Fingerprint of the bitstream inputs (scripts/build_id.py); rewritten only
# when it changes, so it is checked every time but rarely triggers a rebuild.
$(BID): $(GEN) $(RTL) rtl/adv7513_init.sv rtl/fdtd2d_top.sv fdtd2d.qsf fdtd2d.sdc
	python3 scripts/build_id.py gen

build/obj/Vsim_top: $(GEN) $(BID) $(RTL) sim/sim_top.sv sim/tb.cpp
	mkdir -p build
	verilator --cc --exe --build -O3 -j 0 --top-module sim_top \
	  -Wall -Wno-MULTIDRIVEN -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM \
	  -Mdir build/obj -o Vsim_top $(RTL) sim/sim_top.sv sim/tb.cpp

sim: build/obj/Vsim_top
	./build/obj/Vsim_top $(STEPS) $(BRIGHT) $(SCENE)

test: sim
	cd scripts && python3 compare.py $(STEPS) $(BRIGHT) $(SCENE)

build/events.txt: scripts/live_scenario.py scripts/hostproto.py scripts/scenes/*.py
	mkdir -p build
	cd scripts && python3 live_scenario.py ../build/events.txt

# The scenario's last events (phased array steering) are at steps 600 and 680.
test-live: STEPS := 800
test-live: build/obj/Vsim_top build/events.txt
	./build/obj/Vsim_top $(STEPS) $(BRIGHT) 0 build/events.txt
	cd scripts && python3 compare.py $(STEPS) $(BRIGHT) 0 ../build/events.txt

model: $(GEN)
	mkdir -p build
	cd scripts && python3 model.py $(STEPS) ../build/model.png $(SCENE)

lint: $(GEN) $(BID)
	verilator --lint-only -Wall -Wno-MULTIDRIVEN -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM \
	  --top-module fdtd2d_top $(RTL) rtl/adv7513_init.sv rtl/fdtd2d_top.sv

# Both record the build ID next to the .sof so `make serve` can tell whether
# the board runs it.
build: $(GEN) $(BID)
	quartus_sh --flow compile fdtd2d
	cp $(BID) output_files/fdtd2d.build_id

fit: $(GEN) $(BID)
	QUARTUS_FULL_FIT=1 quartus_sh --flow compile fdtd2d
	cp $(BID) output_files/fdtd2d.build_id

program:
	quartus_pgm -c "$(CABLE)" -m jtag -o "p;output_files/fdtd2d.sof@2"

status:
	quartus_stp -t scripts/read_status.tcl

turbo:   # TURBO=1 runs unlimited steps (measures full speed), TURBO=0 restores the switches
	quartus_stp -t scripts/read_status.tcl $(TURBO)

serve:
	cd ../../tools/fdtd2d-server && python3 server.py --port $(PORT) $(SERVE_ARGS)

clean:
	rm -rf build gen db incremental_db output_files

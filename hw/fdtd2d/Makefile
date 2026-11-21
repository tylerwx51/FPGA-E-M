# Run inside the dev shell:  nix develop ../..  (or from the repo root: nix develop)
#
#   make gen       generate gen/*.hex and gen/fdtd_pkg.sv from scripts/params.py
#   make test      Verilator run + bit-exact comparison against the NumPy model
#   make model     render the reference model only (build/model.png)
#   make build     Quartus compile -> output_files/fdtd2d.sof
#   make program   load the .sof over JTAG (volatile; power-cycle restores flash image)
#   make status    read the on-chip status probe (HDMI init, hot-plug, step counter)

STEPS  ?= 600
BRIGHT ?= 0
CABLE  ?= DE-SoC [1-10.3]

RTL  := gen/fdtd_pkg.sv rtl/ram_tdp.sv rtl/ram_sdp.sv rtl/rom.sv rtl/fdtd_core.sv rtl/video.sv
GEN  := gen/fdtd_pkg.sv gen/mat_map.hex gen/sine.hex gen/ramp.hex gen/cmap.hex

.PHONY: gen test model sim lint build program status turbo clean

gen: $(GEN)
$(GEN) &: scripts/params.py scripts/gen_tables.py
	cd scripts && python3 gen_tables.py ../gen

build/obj/Vsim_top: $(GEN) $(RTL) sim/sim_top.sv sim/tb.cpp
	mkdir -p build
	verilator --cc --exe --build -O3 -j 0 --top-module sim_top \
	  -Wall -Wno-MULTIDRIVEN -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM \
	  -Mdir build/obj -o Vsim_top $(RTL) sim/sim_top.sv sim/tb.cpp

sim: build/obj/Vsim_top
	./build/obj/Vsim_top $(STEPS) $(BRIGHT)

test: sim
	cd scripts && python3 compare.py $(STEPS) $(BRIGHT)

model: $(GEN)
	mkdir -p build
	cd scripts && python3 model.py $(STEPS) ../build/model.png

lint: $(GEN)
	verilator --lint-only -Wall -Wno-MULTIDRIVEN -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM \
	  --top-module fdtd2d_top $(RTL) rtl/adv7513_init.sv rtl/fdtd2d_top.sv

build: $(GEN)
	quartus_sh --flow compile fdtd2d

program:
	quartus_pgm -c "$(CABLE)" -m jtag -o "p;output_files/fdtd2d.sof@2"

status:
	quartus_stp -t scripts/read_status.tcl

turbo:   # TURBO=1 runs unlimited steps (measures full speed), TURBO=0 restores the switches
	quartus_stp -t scripts/read_status.tcl $(TURBO)

clean:
	rm -rf build gen db incremental_db output_files

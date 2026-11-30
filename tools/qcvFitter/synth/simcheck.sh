#!/usr/bin/env bash
# System simulation of fdtd2d with fdtd_core replaced by its Yosys netlist.
#
#   nix develop -c tools/qcvFitter/synth/simcheck.sh [project-dir] [out-dir]
#
# Synthesizes fdtd_core (all 32 engines, srcgen, FIFOs, ROMs) with the same
# flow as run.sh (flow.sh), writes it out as Verilog over the MISTRAL_* cells,
# and builds the project's own Verilator testbench (sim/sim_top.sv, sim/tb.cpp)
# with that netlist and Yosys's cell models (share/yosys/intel_alm/common) in
# place of rtl/fdtd_core.sv, fdtd_engine.sv and fdtd_srcgen.sv. Then runs it
# and scripts/compare.py, which checks the fields and display frames bit for
# bit against the NumPy model. Everything happens in out-dir/sim (a copy of
# gen/ and scripts/), so the project tree is not written.
#
# STEPS (default 64), SCENE (0), BRIGHT (0); MODE=rtl builds the same sandbox
# with the RTL core instead (reference run); QCV_BASELINE=1 as in run.sh.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../.." && pwd)
PROJ=$(realpath "${1:-$ROOT/hw/fdtd2d}")
O=$(realpath -m "${2:-$PROJ/build/qcv-synth}")
SLANG=${SLANG:-/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}
STEPS=${STEPS:-64} SCENE=${SCENE:-0} BRIGHT=${BRIGHT:-0} MODE=${MODE:-netlist}
S=$O/sim-$MODE
CELLS=$(dirname "$(command -v yosys)")/../share/yosys/intel_alm/common

cd "$PROJ"
[ -f gen/fdtd_pkg.sv ] || make gen
rm -rf "$S"; mkdir -p "$S/build"
cp -r gen scripts "$S/"
# build_id.hex needs the Qsys output; a placeholder only changes a status word
[ -f "$S/gen/build_id.hex" ] || printf '00000001\n00000001\n' > "$S/gen/build_id.hex"

common="rtl/host_if.sv rtl/snap.sv rtl/ram_tdp.sv rtl/rom.sv rtl/fifo.sv rtl/video.sv"
if [ "$MODE" = netlist ]; then
    sed 's/`ifdef VERILATOR/`ifdef QCV_HEXROM/' rtl/rom.sv > "$S/rom_syn.sv"
    . "$ROOT/tools/qcvFitter/synth/flow.sh"
    export QCV_NOIOPAD=1 SYNTH_ARGS="${SYNTH_ARGS:-} -noiopad -noclkbuf"
    cat > "$S/core.ys" <<YS
read_verilog -lib +/intel_alm/common/alm_sim.v +/intel_alm/common/misc_sim.v
read_slang -DQCV_HEXROM --top fdtd_core gen/fdtd_pkg.sv rtl/ram_tdp.sv $S/rom_syn.sv rtl/fifo.sv rtl/fdtd_engine.sv rtl/fdtd_srcgen.sv rtl/fdtd_core.sv
$(qcv_flow fdtd_core)
tee -q -o $S/core_stat.txt stat
write_verilog -noattr $S/core_syn.v
YS
    /usr/bin/env time -f 'yosys (fdtd_core) wall=%es' yosys -m "$SLANG" -l "$S/core.log" -q -s "$S/core.ys"
    core="$S/core_syn.v $CELLS/alm_sim.v $CELLS/dff_sim.v $ROOT/tools/qcvFitter/synth/mem_sim_vl.v $CELLS/dsp_sim.v $CELLS/misc_sim.v"
    nowarn="-Wno-fatal -Wno-lint -Wno-style -Wno-MULTIDRIVEN -Wno-UNOPTFLAT -Wno-SPECIFYIGN"
else
    core="rtl/fdtd_engine.sv rtl/fdtd_srcgen.sv rtl/fdtd_core.sv"
    nowarn="-Wno-MULTIDRIVEN -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM"
fi

/usr/bin/env time -f 'verilator build wall=%es' \
verilator --cc --exe --build -O1 -j 0 --top-module sim_top $nowarn \
    -Mdir "$S/obj" -o Vsim_top \
    "$S/gen/fdtd_pkg.sv" $common $core sim/ddr_model.sv sim/sim_top.sv sim/tb.cpp > "$S/verilator.log" 2>&1 \
    || { tail -30 "$S/verilator.log"; exit 1; }
cd "$S"
/usr/bin/env time -f 'sim wall=%es' ./obj/Vsim_top "$STEPS" "$BRIGHT" "$SCENE" | tail -5
cd scripts
python3 compare.py "$STEPS" "$BRIGHT" "$SCENE"

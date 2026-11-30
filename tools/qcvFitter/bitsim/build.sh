#!/usr/bin/env bash
# bitsim: Verilator build of the pin-level harness around <work>/dut.v
# (written by prep.py). Run inside the dev shell.
#
#   build.sh <work> <project-dir> <gen-dir>
#
# project-dir: the design checkout (its sim/ddr_model.sv is the DDR model);
# gen-dir: its generated files (fdtd_pkg.sv). Writes <work>/obj/Vbs_top.
# BITSIM_JOBS (default 4) parallel jobs; BITSIM_THREADS: Verilator threads of the model; peak memory is the Verilator pass
# (docs/bitsim.md, section 6).
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
Q=$(dirname "$HERE")
work=$(realpath "$1") proj=$(realpath "$2") gen=$(realpath "$3")
jobs=${BITSIM_JOBS:-4}
cd "$work"
# DUT-specific sources (prep.py), then the harness and the models outside the fabric.
mapfile -t dut < sources.f
models=(
  "$gen/fdtd_pkg.sv"
  "$HERE/models/bs_top.sv" "$HERE/models/bs_pll.sv" "$HERE/models/bs_jtag.sv"
)
# The HPS and the DDR model only for designs with the HPS (prep.py defines BS_HPS).
if grep -q '^+define+BS_HPS' sources.f; then
  models+=("$Q/src/blocks/hps/soc_system_sim.sv" "$proj/sim/ddr_model.sv")
fi
start=$(date +%s)
verilator --cc --exe --build -j "$jobs" -O3 ${BITSIM_THREADS:+--threads $BITSIM_THREADS} --x-assign 0 --x-initial 0 \
  -Wno-fatal -Wno-lint -Wno-style -Wno-MULTIDRIVEN -Wno-PINMISSING \
  --top-module bs_top --output-split 20000 --output-split-cfuncs 2000 \
  -CFLAGS "-O1" -Mdir obj -o Vbs_top \
  "${models[@]}" "${dut[@]}" ${BITSIM_EXTRA_V:-} "$HERE/tb.cpp" > build.log 2>&1 || { tail -30 build.log; exit 1; }
echo "bitsim build: $(( $(date +%s) - start )) s, $(grep -c '^%Warning' build.log || true) warnings (build.log)"

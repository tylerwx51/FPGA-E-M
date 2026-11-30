#!/usr/bin/env bash
# fdtd_engine synthesized alone with the qcvFitter flow (no I/O buffers).
#
#   nix develop -c tools/qcvFitter/synth/engine.sh [project-dir] [out-dir]
#
# Writes engine.json, engine.v, engine_stat.txt and engine.log to out-dir.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../.." && pwd)
PROJ=$(realpath "${1:-$ROOT/hw/fdtd2d}")
O=$(realpath -m "${2:-$PROJ/build/qcv-synth}")
SLANG=${SLANG:-/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}
mkdir -p "$O"
cd "$PROJ"
[ -f gen/fdtd_pkg.sv ] || make gen
. "$ROOT/tools/qcvFitter/synth/flow.sh"
export QCV_NOIOPAD=1 SYNTH_ARGS="${SYNTH_ARGS:-} -noiopad -noclkbuf"
cat > "$O/engine.ys" <<YS
read_verilog -lib +/intel_alm/common/alm_sim.v +/intel_alm/common/misc_sim.v
read_slang --top fdtd_engine gen/fdtd_pkg.sv rtl/ram_tdp.sv rtl/fifo.sv rtl/fdtd_engine.sv
$(qcv_flow fdtd_engine)
tee -q -o $O/engine_stat.txt stat
write_json $O/engine.json
write_verilog -noattr $O/engine.v
YS
/usr/bin/env time -f 'yosys wall=%es' yosys -m "$SLANG" -l "$O/engine.log" -q -s "$O/engine.ys"
grep -E "cells|MISTRAL" "$O/engine_stat.txt"

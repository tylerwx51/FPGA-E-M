#!/usr/bin/env bash
# Synthesis of a small block design (work package F2a, docs/flow.md 8) with
# qcvFitter's own flow, as synth/run.sh runs it on fdtd2d: qcv_flow (M10K,
# DSP mapping), vendor black boxes with full string parameters (altera_pll),
# the JTAG IP library and the SLD hub (synth/jtag.sh).
#
#   synth_blocks.sh <design-dir> <out-dir>
#
# Reads every *.v and *.sv in <design-dir>; top = TOP_LEVEL_ENTITY of its
# .qsf. Writes <out-dir>/<top>.json, stat.txt, yosys.log.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../../.." && pwd)
SLANG=${SLANG:-/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}
DIR=$(realpath "$1")
O=$(realpath -m "$2")
mkdir -p "$O"
q=$(ls "$DIR"/*.qsf | head -1)
TOP=$(sed -n 's/^set_global_assignment -name TOP_LEVEL_ENTITY *"\{0,1\}\([^" ]*\).*/\1/p' "$q" | head -1)
shopt -s nullglob
rtl="$(echo "$DIR"/*.sv "$DIR"/*.v)"
bb=; STUBS=
. "$ROOT/tools/qcvFitter/synth/flow.sh"
. "$ROOT/tools/qcvFitter/synth/jtag.sh"
cat > "$O/synth.ys" <<YS
read_verilog -lib +/intel_alm/common/alm_sim.v +/intel_alm/common/misc_sim.v
read_slang --top $TOP $bb $STUBS $rtl
read_verilog -sv -lib $STUBS
hierarchy -top $TOP
$(qcv_jtag_hub $TOP "$O")
setattr -set keep 1 t:altera_pll
$(qcv_flow $TOP)
tee -q -o $O/stat.txt stat
write_json $O/$TOP.json
YS
yosys -m "$SLANG" -q -l "$O/yosys.log" -s "$O/synth.ys" 2>&1 | grep -v -E 'Wunconnected|^\.\./.*Warning' || true
test -s "$O/$TOP.json"
echo "$O/$TOP.json"

#!/usr/bin/env bash
# Synthesizes a small test design (one SystemVerilog file, top module `top`)
# with qcvFitter's flow: library, SLD hub (synth/jtag.sh), qcv_flow.
#   synth_small.sh <top.sv> <out-dir>     (QCV_HUB_ARGS, QCV_HUB_BB as in jtag.sh)
# Writes <out-dir>/top.json, stat.txt, qcv_sld_hub.{v,ys,txt}, yosys.log.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../../.." && pwd)
SLANG=${SLANG:-/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}
rtl=$(realpath "$1")
O=$(realpath -m "$2")
mkdir -p "$O"
bb=; STUBS=
. "$ROOT/tools/qcvFitter/synth/flow.sh"
. "$ROOT/tools/qcvFitter/synth/jtag.sh"
cat > "$O/synth.ys" <<YS
read_verilog -lib +/intel_alm/common/alm_sim.v +/intel_alm/common/misc_sim.v
read_slang --top top $bb $STUBS $rtl
read_verilog -sv -lib $STUBS
hierarchy -top top
$(qcv_jtag_hub top "$O")
$(qcv_flow top)
tee -q -o $O/stat.txt stat
write_json $O/top.json
YS
yosys -m "$SLANG" -q -l "$O/yosys.log" -s "$O/synth.ys" 2>&1 | grep -v -E 'Wunconnected|^\.\./.*Warning' || true
test -s "$O/top.json"

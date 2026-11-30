#!/usr/bin/env bash
# The qcvFitter Yosys flow (flow.sh) on any SystemVerilog design, without the
# fdtd2d specifics of run.sh (no .qsf, no vendor IP, no JTAG hub). Used for the
# D1 generality test (tests/d1).
#
#   nix develop -c tools/qcvFitter/synth/generic.sh <top> <out-dir> <file.sv>...
#
# QCV_HIER=1 selects the hierarchical mode as in run.sh (docs/modules.md).
# Writes <out-dir>/design.json (and design.raw.json, hier_* in hierarchical
# mode), stat.txt, yosys.log and summary.txt.
set -euo pipefail
ulimit -v "${QCV_VMEM:-8000000}"
[ $# -ge 3 ] || { sed -n '2,10p' "$0"; exit 1; }
TOP=$1 O=$(realpath -m "$2"); shift 2
SRC=$(realpath "$@" | tr '\n' ' ')
SLANG=${SLANG:-/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}
D=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$O"
. "$D/flow.sh"
cat > "$O/synth.ys" <<YS
$(qcv_cells_lib)
read_slang $(qcv_hier_slang) --top $TOP $SRC
hierarchy -top $TOP
$(qcv_hier_plan $TOP "$O")
$(qcv_flow $TOP)
tee -q -o $O/stat.txt stat
write_json $O/$(qcv_hier_out design.json)
YS
/usr/bin/env time -f 'yosys wall=%es maxrss=%MkB' yosys -m "$SLANG" -l "$O/yosys.log" -q -s "$O/synth.ys"
qcv_hier_ties "$O" design.json
python3 "$D/summary.py" "$O/design.json" | tee "$O/summary.txt"

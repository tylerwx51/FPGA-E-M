#!/usr/bin/env bash
# Yosys synthesis of a plain-Verilog design (no vendor IP) for qcvFitter.
#
#   nix develop -c tools/qcvFitter/tests/synth.sh <design-dir> <out-dir> [top]
#
# Reads every *.v in <design-dir>; the top module is the third argument, else
# TOP_LEVEL_ENTITY of the .qsf there, else "top". Runs synth_intel_alm for
# Cyclone V and writes <out-dir>/<top>.json and <out-dir>/yosys.log.
# For hw/fdtd2d (SystemVerilog, vendor IP) use tools/qcvFitter/synth/run.sh.
set -euo pipefail
DIR=$(realpath "$1")
OUT=$(realpath -m "$2")
TOP=${3:-}
if [ -z "$TOP" ]; then
  q=$(ls "$DIR"/*.qsf 2>/dev/null | head -1 || true)
  [ -n "$q" ] && TOP=$(sed -n 's/^set_global_assignment -name TOP_LEVEL_ENTITY *"\{0,1\}\([^" ]*\).*/\1/p' "$q" | head -1)
  TOP=${TOP:-top}
fi
mkdir -p "$OUT"
shopt -s nullglob
src=("$DIR"/*.v)
[ ${#src[@]} -gt 0 ] || { echo "no .v files in $DIR" >&2; exit 1; }
yosys -q -l "$OUT/yosys.log" -p "
  read_verilog ${src[*]}
  synth_intel_alm -family cyclonev -top $TOP
  tee -q -o $OUT/stat.txt stat
  write_json $OUT/$TOP.json"
echo "$OUT/$TOP.json"

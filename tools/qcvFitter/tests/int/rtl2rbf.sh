#!/usr/bin/env bash
# RTL (plain Verilog) to bitstream with Yosys and qcvFitter (docs/flow.md).
#
#   nix develop -c tools/qcvFitter/tests/int/rtl2rbf.sh <design-dir> <out-dir> [build options...]
#
# <design-dir> holds the *.v files, one .qsf (TOP_LEVEL_ENTITY, pins, I/O
# standards) and one .sdc. Build options go to `qcvfitter build`, e.g.
# `--qsf other.qsf` (replaces the design's .qsf), `--seed 3`. Writes
# <out-dir>/syn/<top>.json (Yosys) and <out-dir>/<top>.{pack,place,route,
# sta,rbf,pin,drc} plus <out-dir>/report.txt.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
Q=${QCVFITTER:-$HERE/../../build/qcvfitter}
DIR=$(realpath "$1")
OUT=$(realpath -m "$2")
shift 2
qsf=$(ls "$DIR"/*.qsf | head -1)
sdc=$(ls "$DIR"/*.sdc | head -1)
args=()
while [ $# -gt 0 ]; do
  case "$1" in
    --qsf) qsf=$(realpath "$2"); shift 2 ;;
    --sdc) sdc=$(realpath "$2"); shift 2 ;;
    *) args+=("$1"); shift ;;
  esac
done
top=$(sed -n 's/^set_global_assignment -name TOP_LEVEL_ENTITY *"\{0,1\}\([^" ]*\).*/\1/p' "$qsf" | head -1)
mkdir -p "$OUT"
start=$(date +%s.%N)
"$HERE/../synth.sh" "$DIR" "$OUT/syn" "$top" >/dev/null
mid=$(date +%s.%N)
awk -v a="$start" -v b="$mid" 'BEGIN { printf "rtl2rbf: yosys %.2f s\n", b - a }'
"$Q" build "$OUT/syn/$top.json" --qsf "$qsf" --sdc "$sdc" -o "$OUT" --name "$top" "${args[@]}"

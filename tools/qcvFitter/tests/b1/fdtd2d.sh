#!/usr/bin/env bash
# B1 on Quartus's fdtd2d bitstream (344 M10K blocks in use):
#   1. unfit: every M10K block becomes a cell (none opaque, none in the side file);
#   2. asm of those files gives the same configuration (0 differing bits);
#   3. the cells agree with Quartus's fit report and the known ROM contents
#      (report_check.py), when the report is present.
#
#   fdtd2d.sh <qcvfitter> <base.rbf> <workdir> [<fit.rpt> <gen dir>]
# Exits 77 (ctest: skipped) without the bitstream.
set -euo pipefail
q=$1 rbf=$2 work=$3 rpt=${4:-} gen=${5:-}
here=$(cd "$(dirname "$0")" && pwd)
if [ ! -f "$rbf" ]; then
  echo "reference bitstream $rbf not present: skipped"
  exit 77
fi
ulimit -v 8000000
mkdir -p "$work"
"$q" unfit "$rbf" -o "$work/x" > "$work/unfit.log" 2>&1
grep -E '^unfit:|^ +hints' "$work/unfit.log"
cells=$(grep -cE '"type": "(QCV|MISTRAL)_M10K"' "$work/x.json" || true)
opaque=$(grep -c '"type": "QCV_OPAQUE_M10K"' "$work/x.json" || true)
sidefile=$(grep -c '^block M10K' "$work/x.bits" || true)
left=$(grep -c 'left opaque' "$work/unfit.log" || true)
echo "M10K: $cells cells, $opaque opaque cells, $sidefile blocks in the side file, $left left opaque"
"$q" asm "$work/x.json" "$work/x.pack" "$work/x.place" "$work/x.route" -o "$work/x.rbf" > "$work/asm.log" 2>&1
set +e
"$q" asm --compare "$rbf" "$work/x.rbf" > "$work/compare.txt"
set -e
total=$(awk '/^total differing bits/ { print $4 }' "$work/compare.txt")
echo "configuration bits differing from the source: $total"
extrap=$(grep -c 'extrapolated' "$work/asm.log" || true)
echo "asm: $extrap M10K blocks with extrapolated settings"
ok=1
[ "$cells" = 344 ] && [ "$opaque" = 0 ] && [ "$sidefile" = 0 ] && [ "$left" = 0 ] && [ "$total" = 0 ] && [ "$extrap" = 0 ] || ok=0
if [ -n "$rpt" ] && [ -f "$rpt" ]; then
  python3 "$here/report_check.py" "$work/x.json" "$rpt" "$gen" || ok=0
else
  echo "fit report not present: report check skipped"
fi
if [ $ok = 1 ]; then echo "b1 fdtd2d: PASS"; else echo "b1 fdtd2d: FAIL"; exit 1; fi

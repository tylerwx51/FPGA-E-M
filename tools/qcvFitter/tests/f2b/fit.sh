#!/usr/bin/env bash
# F2b on a Quartus bitstream (the live-view or the 8-lane fit, docs/m10k.md 8):
#   1. unfit: every M10K block becomes a cell (none opaque, none in the side file);
#   2. asm of those files: no M10K bit differs from the source, and at most
#      <other> bits of other blocks (known, listed in docs/m10k.md 7);
#   3. the cells agree with Quartus's fit report and the init files.
#
#   fit.sh <qcvfitter> <x.rbf> <workdir> <m10k blocks> <other> <fit.rpt> <init dirs>
# Exits 77 (ctest: skipped) without the bitstream.
set -euo pipefail
q=$1 rbf=$2 work=$3 want=$4 other=$5 rpt=$6 dirs=$7
here=$(cd "$(dirname "$0")" && pwd)
if [ ! -f "$rbf" ]; then
  echo "reference bitstream $rbf not present: skipped"
  exit 77
fi
ulimit -v 8000000
mkdir -p "$work"
urc=0
"$q" unfit "$rbf" -o "$work/x" > "$work/unfit.log" 2>&1 || urc=$?
# 3: unfit's own re-encoding check found problems (live: LAB(67,3), docs/m10k.md 7);
# accepted only where differing bits outside M10K are allowed
if [ $urc != 0 ] && { [ $urc != 3 ] || [ "$other" = 0 ]; }; then
  echo "unfit failed ($urc)"; tail -5 "$work/unfit.log"; echo "f2b fit: FAIL"; exit 1
fi
grep -E '^unfit:|^ +hints' "$work/unfit.log"
cells=$(grep -cE '"type": "(QCV|MISTRAL)_M10K"' "$work/x.json" || true)
opaque=$(grep -c '"type": "QCV_OPAQUE_M10K"' "$work/x.json" || true)
sidefile=$(grep -c '^block M10K' "$work/x.bits" || true)
echo "M10K: $cells cells (want $want), $opaque opaque cells, $sidefile blocks in the side file"
"$q" asm "$work/x.json" "$work/x.pack" "$work/x.place" "$work/x.route" -o "$work/x.rbf" > "$work/asm.log" 2>&1
set +e
"$q" asm --compare "$rbf" "$work/x.rbf" > "$work/compare.txt"
set -e
total=$(awk '/^total differing bits/ { print $4 }' "$work/compare.txt")
m10kdiff=$(grep -c 'M10K' "$work/compare.txt" || true)
echo "configuration bits differing from the source: $total (M10K: $m10kdiff lines; allowed elsewhere: $other)"
{ grep -E '^    ' "$work/compare.txt" || true; } | head -10
extrap=$(grep -c 'extrapolated' "$work/asm.log" || true)
echo "asm: $extrap M10K blocks with extrapolated settings"
ok=1
[ "$cells" = "$want" ] && [ "$opaque" = 0 ] && [ "$sidefile" = 0 ] && [ "$m10kdiff" = 0 ] && [ "$total" -le "$other" ] &&
  [ "$extrap" = 0 ] || ok=0
if [ -f "$rpt" ]; then
  python3 "$here/../b1/report_check.py" "$work/x.json" "$rpt" "$dirs" | tail -4 || ok=0
  python3 "$here/../b1/report_check.py" "$work/x.json" "$rpt" "$dirs" > /dev/null || ok=0
else
  echo "fit report not present: report check skipped"
fi
if [ $ok = 1 ]; then echo "f2b fit: PASS"; else echo "f2b fit: FAIL"; exit 1; fi

#!/usr/bin/env bash
# B2 on Quartus's fdtd2d bitstream (224 LABs in memory mode):
#   1. unfit: every memory LAB becomes MISTRAL_MLAB cells (none opaque, none
#      in the side file);
#   2. asm of those files gives the same configuration (0 differing bits);
#   3. the cells agree with the fit report and the RTL (report_check.py);
#   4. the older fits A and C (G3), when present: all memory LABs decode.
#
#   fdtd2d.sh <qcvfitter> <base.rbf> <workdir> [<fit.rpt> [<older rbf>...]]
# Exits 77 (ctest: skipped) without the bitstream.
set -euo pipefail
q=$1 rbf=$2 work=$3 rpt=${4:-}
shift 4 || shift $#
here=$(cd "$(dirname "$0")" && pwd)
if [ ! -f "$rbf" ]; then
  echo "reference bitstream $rbf not present: skipped"
  exit 77
fi
ulimit -v 8000000
mkdir -p "$work"
"$q" unfit "$rbf" -o "$work/x" > "$work/unfit.log" 2>&1
grep -E '^unfit:|^ +hints|decoded MLAB' "$work/unfit.log"
cells=$(grep -c '"type": "MISTRAL_MLAB"' "$work/x.json" || true)
regs=$(grep '^alm .*mlab' "$work/x.pack" | grep -o 't\.ff0=\|b\.ff1=' | wc -l)
labs=$(grep -c '^lab .* mlab' "$work/x.pack" || true)
opaque=$(grep -c '"type": "QCV_OPAQUE_MLAB"' "$work/x.json" || true)
sidefile=$(grep -c '^block MLAB' "$work/x.bits" || true)
left=$(grep -c 'MLAB_.* left opaque' "$work/unfit.log" || true)
problems=$(sed -n 's/.*problems \([0-9]*\).*/\1/p' "$work/unfit.log")
echo "MLAB memory: $labs LABs, $cells MISTRAL_MLAB cells, $regs read registers, $opaque opaque cells, $sidefile MLAB blocks in the side file, $left left opaque, unfit problems $problems"
"$q" asm "$work/x.json" "$work/x.pack" "$work/x.place" "$work/x.route" --bits "$work/x.bits" -o "$work/x.rbf" > "$work/asm.log" 2>&1
set +e
"$q" asm --compare "$rbf" "$work/x.rbf" > "$work/compare.txt"
set -e
total=$(awk '/^total differing bits/ { print $4 }' "$work/compare.txt")
echo "configuration bits differing from the source: $total"
extrap=$(grep -c 'MLAB memory.*not seen in a Quartus bitstream' "$work/asm.log" || true)
echo "asm: $extrap memory LABs with extrapolated settings"
ok=1
[ "$labs" = 224 ] && [ "$cells" = 3048 ] && [ "$regs" = 548 ] && [ "$opaque" = 0 ] && [ "$sidefile" = 0 ] && [ "$left" = 0 ] &&
  [ "$problems" = 0 ] && [ "$total" = 0 ] && [ "$extrap" = 0 ] || ok=0
if [ -n "$rpt" ] && [ -f "$rpt" ]; then
  python3 -I "$here/report_check.py" "$work/x" "$rpt" || ok=0
else
  echo "fit report not present: report check skipped"
fi
for old in "$@"; do
  [ -f "$old" ] || { echo "$old not present: skipped"; continue; }
  n=$(basename "$old" .rbf)
  # K6's logic-LAB codec reports problems on these fits (exit 3); only the
  # memory LABs are B2's.
  "$q" unfit "$old" -o "$work/$n" > "$work/$n.log" 2>&1 || true
  d=$(sed -n 's/^ *decoded MLAB \([0-9]*\)/\1/p' "$work/$n.log")
  l=$(grep -c 'MLAB_.* left opaque' "$work/$n.log" || true)
  o=$(grep -c '"type": "QCV_OPAQUE_MLAB"' "$work/$n.json" || true)
  echo "older fit $n: ${d:-0} memory LABs decoded, $l left opaque, $o opaque MLAB cells"
  [ "${d:-0}" -gt 0 ] && [ "$l" = 0 ] && [ "$o" = 0 ] || ok=0
done
if [ $ok = 1 ]; then echo "b2 fdtd2d: PASS"; else echo "b2 fdtd2d: FAIL"; exit 1; fi

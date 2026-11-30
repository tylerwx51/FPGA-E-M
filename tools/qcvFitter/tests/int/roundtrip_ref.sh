#!/usr/bin/env bash
# asm(unfit(x)) == x for a reference bitstream that unfit may decode with
# listed problems (exit 3), e.g. ddr_test's HPS-side inverter Mistral cannot
# map to a port. Passes when every class of bits is identical.
#
#   roundtrip_ref.sh <qcvfitter> <in.rbf> <workdir> [--pin f.pin]
set -uo pipefail
q=$1 in=$2 work=$3
shift 3
[ -f "$in" ] || { echo "reference bitstream $in not present: skipped"; exit 77; }
mkdir -p "$work"
"$q" unfit "$in" -o "$work/x" "$@" > "$work/unfit.log" 2>&1
rc=$?
grep -E "^unfit:|problem" "$work/unfit.log"
echo "unfit exit $rc"
[ $rc -eq 0 ] || [ $rc -eq 3 ] || { tail -5 "$work/unfit.log"; exit 1; }
"$q" asm "$work/x.json" "$work/x.pack" "$work/x.place" "$work/x.route" -o "$work/x.rbf" > "$work/asm.log" 2>&1 || {
  tail -10 "$work/asm.log"; exit 1; }
"$q" asm --compare "$in" "$work/x.rbf" 100 > "$work/compare.txt"
cat "$work/compare.txt" | grep -E "^ +[a-e]:|total"
if grep -q "total differing bits 0 " "$work/compare.txt"; then echo "round trip: identical -> PASS"; else echo "round trip: FAIL"; exit 1; fi

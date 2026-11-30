#!/usr/bin/env bash
# An edit survives the round trip: decode a calibration bitstream, invert a
# few LUTs in the .pack (tests/k6/edit_luts.py), assemble, decode again, and
# check by simulation that
#   - the new netlist behaves exactly like the predicted one (the unfit
#     netlist with the same LUTs inverted in its cells), and
#   - it no longer behaves like the RTL.
#   edit_test.sh <qcvfitter> <calib.rbf> <calib.pin> <calib.v> <workdir> [cycles]
set -euo pipefail
q=$1 rbf=$2 pin=$3 rtl=$4 work=$5 cycles=${6:-1000}
here=$(cd "$(dirname "$0")" && pwd)
[ -f "$rbf" ] || { echo "reference bitstream $rbf not present: skipped"; exit 77; }
mkdir -p "$work"
"$q" unfit "$rbf" -o "$work/a" --pin "$pin" >/dev/null
python3 -I "$here/edit_luts.py" "$work/a.json" "$work/a.pack" "$work/pred.json" "$work/a_edit.pack" 3
"$q" asm "$work/a.json" "$work/a_edit.pack" "$work/a.place" "$work/a.route" --bits "$work/a.bits" -o "$work/edit.rbf"
"$q" unfit "$work/edit.rbf" -o "$work/b" --pin "$pin" | head -2
set +e
"$q" asm --compare "$rbf" "$work/edit.rbf" 20 | grep -v "oram\[5\]"
set -e
echo "--- re-decoded edit vs prediction (must match)"
"$here/sim_calib.sh" "$work/pred.json" "$work/b.json" "$cycles" "$work/sim_pred"
echo "--- re-decoded edit vs RTL (must differ)"
"$here/sim_calib.sh" "$rtl" "$work/b.json" "$cycles" "$work/sim_rtl" --expect-diff

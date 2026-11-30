#!/usr/bin/env bash
# End-to-end test of one design (ctest int_*): RTL -> Yosys -> qcvfitter build
# (drc included) -> bitsim against the RTL -> unfit + asm reproduce the
# bitstream bit for bit.
#
#   e2e.sh <qcvfitter> <design-dir> <work> <seed> <cycles> [build options...]
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
Q=$1 DIR=$(realpath "$2") W=$(realpath -m "$3") SEED=$4 CYC=$5
shift 5
export QCVFITTER=$Q
rm -rf "$W"
mkdir -p "$W"
qsf=$(ls "$DIR"/*.qsf | head -1)
for ((i = 1; i <= $#; i++)); do
  [ "${!i}" = --qsf ] && { j=$((i + 1)); qsf=$(realpath "${!j}"); }
done
sdc=$(ls "$DIR"/*.sdc | head -1)
top=$(sed -n 's/^set_global_assignment -name TOP_LEVEL_ENTITY *"\{0,1\}\([^" ]*\).*/\1/p' "$qsf" | head -1)
name=$(basename "$DIR")
"$HERE/rtl2rbf.sh" "$DIR" "$W/out" --seed "$SEED" --threads 4 "$@" > "$W/build.log" 2>&1 || {
  tail -40 "$W/build.log"; echo "e2e $name seed $SEED: FAIL (build)"; exit 1; }
grep -E "^(stage|total|result|rtl2rbf)" "$W/build.log"
"$Q" bitsim "$W/out/$top.rbf" --rtl "$DIR" --top "$top" --sdc "$sdc" --pins "$W/out/$top.pin" --cycles "$CYC" \
  -o "$W/sim" > "$W/bitsim.log" 2>&1 || { tail -20 "$W/bitsim.log"; echo "e2e $name seed $SEED: FAIL (bitsim)"; exit 1; }
grep "^bitsim: [0-9]* inputs" "$W/bitsim.log"
"$Q" asm "$W/sim/dec.json" "$W/sim/dec.pack" "$W/sim/dec.place" "$W/sim/dec.route" -o "$W/rt.rbf" > "$W/rt.log" 2>&1 || {
  tail -20 "$W/rt.log"; echo "e2e $name seed $SEED: FAIL (asm of the decoded files)"; exit 1; }
if ! cmp -s "$W/out/$top.rbf" "$W/rt.rbf"; then
  "$Q" asm --compare "$W/out/$top.rbf" "$W/rt.rbf" | tail -8
  echo "e2e $name seed $SEED: FAIL (unfit + asm do not reproduce the bitstream)"
  exit 1
fi
echo "round trip: unfit + asm reproduce the bitstream byte for byte"
echo "e2e $name seed $SEED: PASS"

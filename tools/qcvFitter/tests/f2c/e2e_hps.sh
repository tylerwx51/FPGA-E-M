#!/usr/bin/env bash
# F2c end-to-end test of a design with soc_system (ctest f2c_hps; docs/flow.md 9):
# qcvFitter's synthesis flow -> qcvfitter build with the recorded shell,
# chosen from the .qsys's sha256 (drc D15-D17 included) -> bitsim of the
# decoded bitstream against the RTL with a deterministic HPS model
# (tests/f2c/soc_system_tb.v) for both -> unfit + asm reproduce the bitstream
# byte for byte -> the shell unfit reads back from the bitstream has the
# recorded key, and so has the shell of Quartus's base.rbf when it is at hand.
#
# A project directory with rtl/ (hw/hps_ddr) is staged first (rtl/*.sv, the
# .qsf and .sdc into <work>/src). --ref-netlist simulates against the pre-fit
# netlist instead of the RTL (designs with JTAG IP, as F2a's blk_jtag).
#
#   e2e_hps.sh <qcvfitter> <design-dir> <work> <seed> <cycles> <soc_system.qsys> <base.rbf|-> [--ref-netlist]
#              [build options...]
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
Q=$1 DIR=$(realpath "$2") W=$(realpath -m "$3") SEED=$4 CYC=$5 QSYS=$6 BASE=${7:-}
shift 7
REFNL=0
if [ "${1:-}" = --ref-netlist ]; then REFNL=1; shift; fi
[ -f "$QSYS" ] || { echo "no $QSYS (a generated soc_system.qsys): skipped"; exit 77; }
ulimit -v 8000000
rm -rf "$W"
mkdir -p "$W"
name=$(basename "$DIR")
if [ -d "$DIR/rtl" ]; then
  mkdir -p "$W/src"
  cp "$DIR"/rtl/*.sv "$DIR"/*.qsf "$DIR"/*.sdc "$W/src/"
  DIR=$W/src
fi
qsf=$(ls "$DIR"/*.qsf | head -1)
sdc=$(ls "$DIR"/*.sdc | head -1)
top=$(sed -n 's/^set_global_assignment -name TOP_LEVEL_ENTITY *"\{0,1\}\([^" ]*\).*/\1/p' "$qsf" | head -1)
SHELLF=$HERE/../../shell/soc_system.shell
KEY=$(sed -n 's/^key //p' "$SHELLF")
"$HERE/../f2a/synth_blocks.sh" "$DIR" "$W/syn" > "$W/synth.log" 2>&1 || { tail -20 "$W/synth.log"; echo "e2e $name: FAIL (synthesis)"; exit 1; }
"$Q" build "$W/syn/$top.json" --qsf "$qsf" --sdc "$sdc" -o "$W/out" --name "$top" --seed "$SEED" --threads 4 --qsys "$QSYS" "$@" \
  > "$W/build.log" 2>&1 || { tail -40 "$W/build.log"; echo "e2e $name: FAIL (build)"; exit 1; }
grep -E "^(stage|total|result)|^build: soc_system|^clock buffer|^rule D1[5-7]" "$W/build.log"
ref=()
[ "$REFNL" = 1 ] && ref=(--ref-netlist "$W/syn/$top.json")
"$Q" bitsim "$W/out/$top.rbf" --rtl "$DIR" --top "$top" --sdc "$sdc" --pins "$W/out/$top.pin" --cycles "$CYC" \
  "${ref[@]}" --models "$HERE/soc_system_tb.v" -o "$W/sim" > "$W/bitsim.log" 2>&1 || { tail -20 "$W/bitsim.log"; echo "e2e $name: FAIL (bitsim)"; exit 1; }
if grep -q "protocol error" "$W/bitsim.log"; then grep "protocol error" "$W/bitsim.log" | head -3; echo "e2e $name: FAIL (HPS model)"; exit 1; fi
grep "^bitsim: [0-9]* inputs" "$W/bitsim.log"
"$Q" asm "$W/sim/dec.json" "$W/sim/dec.pack" "$W/sim/dec.place" "$W/sim/dec.route" -o "$W/rt.rbf" > "$W/rt.log" 2>&1 || {
  tail -20 "$W/rt.log"; echo "e2e $name: FAIL (asm of the decoded files)"; exit 1; }
if ! cmp -s "$W/out/$top.rbf" "$W/rt.rbf"; then
  "$Q" asm --compare "$W/out/$top.rbf" "$W/rt.rbf" | tail -8
  echo "e2e $name: FAIL (unfit + asm do not reproduce the bitstream)"
  exit 1
fi
echo "round trip: unfit + asm reproduce the bitstream byte for byte"
got=$(sed -n 's/^key //p' "$W/sim/dec.shell")
[ "$got" = "$KEY" ] || { echo "e2e $name: FAIL (decoded shell key $got, recorded $KEY)"; exit 1; }
"$Q" shell check "$SHELLF" "$W/out/$top.rbf" > "$W/shellcheck.log" 2>&1 || { tail -5 "$W/shellcheck.log"; echo "e2e $name: FAIL (shell check)"; exit 1; }
echo "shell: decoded key $got = recorded; shell check of the bitstream: $(tail -1 "$W/shellcheck.log")"
if [ "$BASE" != - ] && [ -f "$BASE" ]; then
  mkdir -p "$W/base"
  "$Q" unfit "$BASE" -o "$W/base/b" > "$W/base.log" 2>&1 || true
  bk=$(sed -n 's/^key //p' "$W/base/b.shell" 2>/dev/null)
  [ "$bk" = "$KEY" ] || { echo "e2e $name: FAIL (base.rbf's shell key $bk)"; exit 1; }
  echo "shell: Quartus's base.rbf decodes to the same key $bk"
fi
echo "e2e $name seed $SEED: PASS"

#!/usr/bin/env bash
# F2a end-to-end test of one block design (ctest f2a_*; docs/flow.md 8):
# qcvFitter's synthesis flow (tests/f2a/synth_blocks.sh) -> qcvfitter build
# (drc included) -> bitsim of the decoded bitstream against the RTL (or, with
# --ref-netlist, against the pre-fit netlist) -> unfit + asm reproduce the
# bitstream byte for byte. With --jtag, the TCK domain of the decoded
# bitstream is also compared with the pre-fit netlist's, TDO stream by TDO
# stream (tests/b5/jtag_bfm.py: hub enumeration, source/probe reads and
# writes, random scans).
#
#   e2e_blocks.sh <qcvfitter> <design-dir> <work> <seed> <cycles> [--ref-netlist] [--jtag CFG] [build options...]
# E2E_RTL=a.sv,b.v overrides the RTL bitsim compares with (default: the design directory).
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
Q=$1 DIR=$(realpath "$2") W=$(realpath -m "$3") SEED=$4 CYC=$5
shift 5
REFNL=0 JTAG=
while [ $# -gt 0 ]; do
  case "$1" in
    --ref-netlist) REFNL=1; shift ;;
    --jtag) JTAG=$2; shift 2 ;;
    *) break ;;
  esac
done
ulimit -v 8000000
rm -rf "$W"
mkdir -p "$W"
qsf=$(ls "$DIR"/*.qsf | head -1)
sdc=$(ls "$DIR"/*.sdc | head -1)
top=$(sed -n 's/^set_global_assignment -name TOP_LEVEL_ENTITY *"\{0,1\}\([^" ]*\).*/\1/p' "$qsf" | head -1)
name=$(basename "$DIR")
"$HERE/synth_blocks.sh" "$DIR" "$W/syn" > "$W/synth.log" 2>&1 || { tail -20 "$W/synth.log"; echo "e2e $name seed $SEED: FAIL (synthesis)"; exit 1; }
grep -E "MISTRAL_(M10K|MUL|CLKBUF|IO)|altera_pll|cyclonev_jtag|TBUF" "$W/syn/stat.txt" | sed 's/^ */synth: /' || true
"$Q" build "$W/syn/$top.json" --qsf "$qsf" --sdc "$sdc" -o "$W/out" --name "$top" --seed "$SEED" --threads 4 "$@" \
  > "$W/build.log" 2>&1 || { tail -40 "$W/build.log"; echo "e2e $name seed $SEED: FAIL (build)"; exit 1; }
grep -E "^(stage|total|result)|^(clock buffer|PLL) .*->|^PLL .*: FPLL" "$W/build.log"
ref=()
[ "$REFNL" = 1 ] && ref=(--ref-netlist "$W/syn/$top.json")
"$Q" bitsim "$W/out/$top.rbf" --rtl "${E2E_RTL:-$DIR}" --top "$top" --sdc "$sdc" --pins "$W/out/$top.pin" --cycles "$CYC" \
  "${ref[@]}" -o "$W/sim" > "$W/bitsim.log" 2>&1 || { tail -20 "$W/bitsim.log"; echo "e2e $name seed $SEED: FAIL (bitsim)"; exit 1; }
grep "^bitsim: [0-9]* inputs" "$W/bitsim.log"
if [ -n "$JTAG" ]; then
  B5=$HERE/../b5
  python3 "$B5/cut_tck.py" "$W/syn/$top.json" "$W/jtag_ref.json" --module mine > "$W/jtag.log" 2>&1
  python3 "$B5/cut_tck.py" "$W/sim/dec.json" "$W/jtag_dec.json" >> "$W/jtag.log" 2>&1
  echo "$JTAG" > "$W/jtag_cfg.json"
  for run in "c0" "c1 --random 5,400"; do
    set -- $run
    python3 "$B5/jtag_bfm.py" compare "$W/jtag_ref.json" "$W/jtag_dec.json" --cfg "$W/jtag_cfg.json" --work "$W/$1" "${@:2}" \
      >> "$W/jtag.log" 2>&1 || { tail -20 "$W/jtag.log"; echo "e2e $name seed $SEED: FAIL (JTAG TDO streams)"; exit 1; }
  done
  grep -E "identical|TCK|scans" "$W/jtag.log" | sed 's/^/jtag: /' | tail -4
fi
"$Q" asm "$W/sim/dec.json" "$W/sim/dec.pack" "$W/sim/dec.place" "$W/sim/dec.route" -o "$W/rt.rbf" > "$W/rt.log" 2>&1 || {
  tail -20 "$W/rt.log"; echo "e2e $name seed $SEED: FAIL (asm of the decoded files)"; exit 1; }
if ! cmp -s "$W/out/$top.rbf" "$W/rt.rbf"; then
  "$Q" asm --compare "$W/out/$top.rbf" "$W/rt.rbf" | tail -8
  echo "e2e $name seed $SEED: FAIL (unfit + asm do not reproduce the bitstream)"
  exit 1
fi
echo "round trip: unfit + asm reproduce the bitstream byte for byte"
echo "e2e $name seed $SEED: PASS"

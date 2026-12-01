#!/usr/bin/env bash
# A1 (docs/area.md): the area passes' absorptions through the whole flow, and
# mutants that must fail.
#
#   e2e_a1.sh <qcvfitter> <work> [cycles]
#
# 1. tests/designs/a1_area through tests/f2a/e2e_blocks.sh: qcvFitter's
#    synthesis flow (with the A1 passes), qcvfitter build (drc included), bitsim
#    of the decoded bitstream against the RTL, round trip. Must PASS.
# 2. The synthesis log and the build's prepack must show each absorption:
#    two M10K output registers (one with CE), cleared/saturated multiplier
#    operands rewritten and absorbed into the DSP block, true-polarity
#    registers, LUTs folded into adders.
# 3. One mutant per absorption (QCV_A1_MUTATE, synth/qcv_area.cc): the same
#    flow with that pass deliberately wrong. Each must build and FAIL bitsim,
#    which shows that step 1 would have caught a wrong absorption.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
Q=$(realpath "$1") W=$(realpath -m "$2") CYC=${3:-3000}
D=$(realpath "$HERE/../designs/a1_area")
E2E=$HERE/../f2a/e2e_blocks.sh
mkdir -p "$W"
fail=0

out=$("$E2E" "$Q" "$D" "$W/good" 1 "$CYC" 2>&1) || true
echo "$out" | sed 's/^/good: /'
echo "$out" | grep -q "e2e a1_area seed 1: PASS" || { echo "a1: the design itself does not pass"; fail=1; }

log=$W/good/syn/yosys.log
blog=$W/good/build.log
need() { # need <what> <regex over the logs> <min>
  local n
  n=$(grep -hoE "$2" "$log" "$blog" | grep -oE '(^|[ (])[0-9]+' | tr -dc '0-9\n' | head -1 || true)
  if [ -z "$n" ] || [ "$n" -lt "$3" ]; then echo "a1: missing: $1 (${n:-none} < $3)"; fail=1; else echo "a1: $1: $n"; fi
}
need "M10K blocks with output register" 'qcv_m10k_outreg: [0-9]+ blocks' 2
need "of them with CE" 'blocks \([0-9]+ with CE\)' 1
need "multiplier operands with a sync reset rewritten" 'qcv_dsp_sclr: [0-9]+ operands' 2
need "true-polarity registers" 'qcv_ff_truepol: [0-9]+ registers' 1
need "LUTs folded into adders" 'qcv_arith_fold: [0-9]+ LUTs' 1
need "operand registers absorbed into the DSP block" 'absorbed: [0-9]+ operand registers' 36

for m in outreg-ce dsp-sclr truepol fold; do
  out=$(QCV_A1_MUTATE=$m "$E2E" "$Q" "$D" "$W/mut-$m" 1 "$CYC" 2>&1) || true
  if echo "$out" | grep -q "e2e a1_area seed 1: FAIL (bitsim)"; then
    echo "a1: mutant $m: caught by bitsim ($(grep -c 'differ' "$W/mut-$m/bitsim.log" || true) lines of differences)"
  else
    echo "$out" | tail -5 | sed "s/^/mutant $m: /"
    echo "a1: mutant $m: NOT caught"
    fail=1
  fi
done
[ "$fail" = 0 ] && echo "a1 e2e: PASS" || echo "a1 e2e: FAIL"
exit $fail

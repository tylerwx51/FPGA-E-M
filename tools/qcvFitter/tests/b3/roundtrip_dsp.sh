#!/usr/bin/env bash
# B3: asm(unfit(base.rbf)) == base.rbf with the DSP blocks as cells. Runs
# tests/k6/roundtrip.sh and checks that unfit decoded every DSP block, left
# none opaque and wrote no DSP block into the side file.
#
#   roundtrip_dsp.sh <qcvfitter> <in.rbf> <workdir>
set -euo pipefail
q=$1 in=$2 work=$3
here=$(cd "$(dirname "$0")" && pwd)
[ -f "$in" ] || { echo "reference bitstream $in not present: skipped"; exit 77; }
out=$("$here/../k6/roundtrip.sh" "$q" "$in" "$work")
echo "$out" | grep -E 'decoded|opaque DSP|round trip' || true
dec=$(echo "$out" | sed -n 's/^  decoded DSP \([0-9]*\)$/\1/p')
opq=$(echo "$out" | sed -n 's/^  opaque DSP \([0-9]*\)$/\1/p')
side=$(grep -c '^block DSP_' "$work/x.bits" || true)
rt=$(echo "$out" | sed -n 's/^round trip: \(a .* e [0-9]*\) -> .*/\1/p')
pass=$(echo "$out" | grep -c 'round trip: .* PASS' || true)
verdict=FAIL
[ "${dec:-0}" = 112 ] && [ -z "$opq" ] && [ "$side" = 0 ] && [ "$pass" = 1 ] && verdict=PASS
echo "dsp round trip: ${dec:-0} decoded, ${opq:-0} opaque, $side in the side file, $rt -> $verdict"
[ $verdict = PASS ]

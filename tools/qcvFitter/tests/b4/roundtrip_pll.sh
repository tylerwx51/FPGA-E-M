#!/usr/bin/env bash
# B4: asm(unfit(base.rbf)) with the FPLL decoded into an altera_pll cell.
# Runs K6's round trip, then requires that the .pack has the PLL as a cell
# (block ... FPLL pll=...) and no opaque FPLL, and that the side file has no
# FPLL block left.
#   roundtrip_pll.sh <qcvfitter> <in.rbf> <workdir>
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
q=$1 in=$2 work=$3
[ -f "$in" ] || { echo "reference bitstream $in not present: skipped"; exit 77; }
"$here/../k6/roundtrip.sh" "$q" "$in" "$work" | tee "$work.log"
grep -q 'round trip: .* PASS' "$work.log"
grep -E '^block [^ ]+ FPLL ' "$work/x.pack"
if grep -E '^block [^ ]+ FPLL .*x\.opaque=1' "$work/x.pack"; then echo "opaque FPLL left: FAIL"; exit 1; fi
grep -qE '^block [^ ]+ FPLL pll=' "$work/x.pack" || { echo "no altera_pll block: FAIL"; exit 1; }
if grep -E '^block FPLL_' "$work/x.bits"; then echo "FPLL raw settings left in the side file: FAIL"; exit 1; fi
echo "pll round trip: PASS"

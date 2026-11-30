#!/usr/bin/env bash
# One board test, one command (work package BRD, docs/board.md):
#
#   nix develop -c tools/qcvFitter/board/run.sh <design> [--rebuild] [--no-load]
#
# <design> is a directory under board/designs/ or tests/designs/. Steps:
#   1. synthesis + build + bitsim (+ JTAG TDO comparison) + round trip
#      (tests/f2a/e2e_blocks.sh) into build/board/<design>, recorded by
#      bitsim-gate.sh;                          skipped if done and not --rebuild
#   2. scripts/board-test.sh (drc rerun, sha256, load, log);
#   3. the host check board/checks/<design>.tcl through quartus_stp, its
#      output judged by board/check.py against the expected values.
# Results go to board/logs/<design>.txt (appended).
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
QROOT=$(cd "$HERE/.." && pwd)
Q=${QCVFITTER:-$QROOT/build/qcvfitter}
d=$1; shift
rebuild=0 load=1
for a in "$@"; do
  case "$a" in --rebuild) rebuild=1 ;; --no-load) load=0 ;; esac
done
if [ -d "$HERE/designs/$d" ]; then DIR=$HERE/designs/$d; else DIR=$QROOT/tests/designs/$d; fi
[ -d "$DIR" ] || { echo "run.sh: no design $d" >&2; exit 1; }
W=$QROOT/build/board/$d
qsf=$(ls "$DIR"/*.qsf | head -1)
top=$(sed -n 's/^set_global_assignment -name TOP_LEVEL_ENTITY *"\{0,1\}\([^" ]*\).*/\1/p' "$qsf" | head -1)
LOG=$HERE/logs/$d.txt
# Per-design options: e2e options (--ref-netlist, --jtag CFG) and cycles.
E2E=() CYC=2000
if [ -f "$HERE/checks/$d.env" ]; then . "$HERE/checks/$d.env"; fi
export SLANG=${SLANG:-/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}

if [ "$rebuild" = 1 ] || [ ! -f "$W/out/bitsim.ok" ]; then
  echo "== $d: synthesis, build, bitsim ($CYC cycles), round trip"
  "$HERE/bitsim-gate.sh" "$W/out/$top.rbf" -- \
    "$QROOT/tests/f2a/e2e_blocks.sh" "$Q" "$DIR" "$W" 1 "$CYC" "${E2E[@]}" || {
      # e2e_blocks.sh removes $W first; the gate log went with it.
      echo "run.sh: $d failed before the board"; exit 1; }
fi
[ "$load" = 1 ] || exit 0
echo "== $d: load"
"$QROOT/scripts/board-test.sh" "$W/out" --name "$top"
sleep 2
echo "== $d: host check"
chk=$HERE/checks/$d.tcl; [ -f "$chk" ] || chk=$HERE/checks/probe.tcl
out=$W/check.out
{ jtagconfig -n 2>&1 | sed -n '/^1)/,$p' | sed 's/^/R jtagconfig /'; } > "$out.raw"
quartus_stp -t "$chk" >> "$out.raw" 2>&1 || true
grep -E '^(R|E) ' "$out.raw" > "$out" || true
{ echo "### $(date -Is) $d sha256 $(sha256sum "$W/out/$top.rbf" | cut -c1-64)"; cat "$out"; } >> "$LOG"
python3 "$HERE/check.py" "$d" "$out" | tee -a "$LOG"

#!/usr/bin/env bash
# G1b: synthesize all ten fdtd2d commits before and after, and write table.md.
#
#   nix develop -c tools/qcvFitter/gates/G1b/run_all.sh [work-dir]     (default /tmp/qcv-g1b)
#
# For each commit: git archive its hw/fdtd2d into <work>/commits/<sha> (once),
# then
#   before: gates/G4/synth.sh with FLOW=fixed (stock synth_intel_alm, vendor-stub fix)
#           -> <work>/before/<sha>
#   after:  synth/run.sh (the qcvFitter flow: G1 maps + G1b memory mapping)
#           -> <work>/after/<sha>
# and table.py -> table.md in this directory. JOBS (default 2) Yosys runs at a
# time, ~2.3 GB each (the desktop is shared); about 40 min. A commit whose
# fdtd2d.json is already there is not run again (delete the directory to redo). SKIP_BEFORE=1 / SKIP_AFTER=1
# reuse earlier results. SIM=1 also runs synth/simcheck.sh on every commit
# (netlist in the commit's own testbench; ~10-25 min per commit), one at a time,
# results in <work>/sim-<sha>.txt.
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../../../.." && pwd)
W=$(realpath -m "${1:-/tmp/qcv-g1b}")
SHAS="8703173 3742404 464b3d3 4e11b2c c4cd91c 4beca2d ba384c5 3e99f5d 018451f d204602"
JOBS=${JOBS:-2}
mkdir -p "$W/commits"

for s in $SHAS; do
  d=$W/commits/$s
  if [ ! -d "$d/hw/fdtd2d" ]; then
    mkdir -p "$d" && git -C "$ROOT" archive "$s" hw/fdtd2d | tar -x -C "$d"
  fi
  [ -f "$d/hw/fdtd2d/gen/fdtd_pkg.sv" ] || make -C "$d/hw/fdtd2d" gen > "$W/gen-$s.log" 2>&1
done

if [ -z "${SKIP_BEFORE:-}" ]; then
  printf '%s\n' $SHAS | xargs -P "$JOBS" -I{} sh -c \
    "ulimit -v 8000000; [ -f '$W/before/{}/fdtd2d.json' ] || FLOW=fixed '$ROOT/tools/qcvFitter/gates/G4/synth.sh' '$W/commits/{}/hw/fdtd2d' '$W/before/{}' > '$W/before-{}.txt' 2>&1"
fi
if [ -z "${SKIP_AFTER:-}" ]; then
  printf '%s\n' $SHAS | xargs -P "$JOBS" -I{} sh -c \
    "[ -f '$W/after/{}/fdtd2d.json' ] || QCV_NO_BYMODULE=1 '$ROOT/tools/qcvFitter/synth/run.sh' '$W/commits/{}/hw/fdtd2d' '$W/after/{}' > '$W/after-{}.txt' 2>&1; echo \"after {}: rc=\$?\""
fi
if [ -n "${SIM:-}" ]; then
  for s in $SHAS; do
    "$ROOT/tools/qcvFitter/synth/simcheck.sh" "$W/commits/$s/hw/fdtd2d" "$W/sim/$s" > "$W/sim-$s.txt" 2>&1
    echo "sim $s: rc=$? ($(grep -E '^make .*: (PASS|FAIL)' "$W/sim-$s.txt" | tr '\n' ' '))"
  done
fi

python3 "$HERE/table.py" "$W" $SHAS > "$HERE/table.md"
cat "$HERE/table.md"

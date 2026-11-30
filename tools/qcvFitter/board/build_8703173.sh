#!/usr/bin/env bash
# BRD step 4: the first project commit, 8703173, as the flow builds it
# (docs/flow.md 8.1), then the pin-level proof (tests/f2a/bs_8703173.sh fit)
# recorded by bitsim-gate.sh. About 15 min build + 10 min harness.
#
#   nix develop -c tools/qcvFitter/board/build_8703173.sh [--harness-only]
# Then: scripts/board-test.sh build/board/f2a_8703173/out --name fdtd2d --allow-timing-fail
#       and the commit's own `make status` in build/board/f2a_8703173/tree/hw/fdtd2d.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
QROOT=$(cd "$HERE/.." && pwd)
ROOT=$(cd "$QROOT/../.." && pwd)
Q=${QCVFITTER:-$QROOT/build/qcvfitter}
W=$QROOT/build/board/f2a_8703173
ulimit -v 8000000
mkdir -p "$W/tree"
[ -d "$W/tree/hw/fdtd2d" ] || git -C "$ROOT" archive 8703173 hw/fdtd2d | tar -x -C "$W/tree"
P=$W/tree/hw/fdtd2d
if [ "${1:-}" != --harness-only ]; then
  "$QROOT/synth/run.sh" "$P" "$W/out/syn" > "$W/synth.log" 2>&1
  "$Q" build "$W/out/syn/fdtd2d.json" --qsf "$P/fdtd2d.qsf" --sdc "$P/fdtd2d.sdc" -o "$W/out" --name fdtd2d \
    --threads 4 --allow-timing-fail > "$W/build.log" 2>&1
  grep -E "^(stage|total|result)" "$W/build.log"
fi
"$HERE/bitsim-gate.sh" "$W/out/fdtd2d.rbf" -- "$QROOT/tests/f2a/bs_8703173.sh" fit "$W/harness" "$Q" "$W/out"

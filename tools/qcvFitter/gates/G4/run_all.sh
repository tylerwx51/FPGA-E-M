#!/usr/bin/env bash
# G4: reproduce the per-commit inventory.
#
#   nix develop -c tools/qcvFitter/gates/G4/run_all.sh [work-dir]      (default /tmp/qcv)
#
# For each fdtd2d commit: git archive its hw/fdtd2d into <work>/commits/<sha>,
# `make gen`, `make test` and `make test-live` where it exists (Verilator + NumPy compare), synth.sh with the
# baseline flow (<work>/out/<sha>) and the fixed flow (<work>/outfix/<sha>),
# d1.sh on the HPS commits, then inventory.py -> inventory.json and report.py
# -> table.md in this directory. About 25 min on 16 cores (synthesis runs
# 5 at a time, ~3 min each per flow, ~2.4 GB each). Set SKIP_TEST=1 / SKIP_SYNTH=1 to
# reuse earlier results.
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../../../.." && pwd)
W=$(realpath -m "${1:-/tmp/qcv}")
SHAS="8703173 3742404 464b3d3 4e11b2c c4cd91c 4beca2d ba384c5 3e99f5d 018451f d204602"
HPS="3e99f5d 018451f d204602"
mkdir -p "$W/commits"

for s in $SHAS; do
  d=$W/commits/$s
  if [ ! -d "$d/hw/fdtd2d" ]; then
    mkdir -p "$d" && git -C "$ROOT" archive "$s" hw/fdtd2d | tar -x -C "$d"
  fi
  make -C "$d/hw/fdtd2d" gen > "$W/$s.gen.log" 2>&1; echo $? > "$W/$s.gen.rc"
done

if [ -z "${SKIP_TEST:-}" ]; then
  for s in $SHAS; do
    p=$W/commits/$s/hw/fdtd2d
    # The HPS commits' `make test` depends on gen/build_id.hex, whose generator
    # hashes the untracked soc_system/synthesis/soc_system.qip and fails without it.
    # Run as-is first; on that failure, retry with a placeholder ID (a generated file).
    timeout 1800 make -C "$p" test > "$W/test-$s.log" 2>&1; rc=$?
    r="rc=$rc"
    if [ $rc -ne 0 ] && grep -q 'soc_system.qip' "$W/test-$s.log"; then
      echo 00000001 > "$p/gen/build_id.hex"; touch "$p/gen/build_id.hex"
      timeout 1800 make -C "$p" test > "$W/test-$s.placeholder.log" 2>&1
      r="$r (build_id.py needs soc_system.qip); with placeholder gen/build_id.hex rc=$?"
    fi
    echo "$r" > "$W/test-$s.rc"
    if grep -q '^test-live:' "$p/Makefile"; then
      timeout 1800 make -C "$p" test-live > "$W/testlive-$s.log" 2>&1; echo "rc=$?" > "$W/testlive-$s.rc"
    fi
  done
fi

if [ -z "${SKIP_SYNTH:-}" ]; then
  for flow in baseline fixed; do
    o=out; [ $flow = fixed ] && o=outfix
    printf '%s\n' $SHAS | xargs -P 5 -I{} sh -c \
      "FLOW=$flow '$HERE/synth.sh' '$W/commits/{}/hw/fdtd2d' '$W/$o/{}' > '$W/$o-{}.txt' 2>&1"
  done
fi
for s in $HPS; do
  "$HERE/d1.sh" "$W/commits/$s/hw/fdtd2d" "$W/outfix/$s"
done

python3 "$HERE/inventory.py" "$W" $SHAS > "$HERE/inventory.json"
python3 "$HERE/report.py" "$HERE/inventory.json" > "$HERE/table.md"
echo "wrote $HERE/inventory.json and $HERE/table.md"

#!/usr/bin/env bash
# M1: a small subset of the experiments in a few minutes (docs/m1.md 9).
#
#   nix develop -c tools/qcvFitter/experiments/m1/run_small.sh [workdir]
#
# Needs a built qcvfitter (tools/qcvFitter/build.sh). Work files go to
# $M1_WORK (default /tmp/m1-small); CSVs and tables to $M1_WORK/results.
#   1. the 14-bit adder and the clock-enable cluster examples, seed 1;
#   2. calib1 free and at 80% fill in E1s, E2/E3 and E4/E34, seed 1;
#   3. E3 on calib_arith at the 46-input limit (the congestion case).
# Every heavy command runs under `ulimit -v 8000000`, two jobs at a time.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
export M1_WORK=${1:-${M1_WORK:-/tmp/m1-small}}
R=$M1_WORK/results
mkdir -p "$R"
for d in calib1 calib_logic calib_arith; do
  [ -f "$M1_WORK/syn/$d/calib.json" ] || "$HERE/../../tests/synth.sh" "$HERE/../../tests/designs/$d" "$M1_WORK/syn/$d" >/dev/null
done
python3 "$HERE/exp1.py" --quick --jobs 2 -o "$R/exp1.csv"
python3 "$HERE/sweep.py" --designs calib1 --fills free,0.8 --modes E1s,E3,E34 --seeds 1 --jobs 2 -o "$R/flow.csv"
python3 "$HERE/e3_loop.py" "$M1_WORK/syn/calib_arith/calib.json" --qsf "$HERE/../../tests/int/calib_board.qsf" \
  --sdc "$HERE/../../tests/designs/calib_arith/calib.sdc" -o "$M1_WORK/e3_arith46" --lab-inputs 46 \
  --route-opt="--max-iters 40"
python3 "$HERE/analyze.py" exp1 "$R/exp1.csv" > "$R/exp1.md"
python3 "$HERE/analyze.py" flow "$R/flow.csv" > "$R/flow.md"
cat "$R/exp1.md" "$R/flow.md"

#!/usr/bin/env bash
# K3b: the placer inside `qcvfitter build` on the calibration designs
# (docs/placer.md 8): LABs, routing nodes, router iterations, worst setup
# slack (our sta on our routing) per seed, for given place options.
#
#   tools/qcvFitter/tests/place_flow_bench.sh <build tests dir> <out dir> <seeds> ["place options"]
#
# Inputs: the Yosys netlists ctest's place_<design> tests leave in
# <build tests dir>/k3_<design>/calib.json; board pins from tests/int.
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
B=${1:?build tests dir}; OUT=${2:?out dir}; SEEDS=${3:-3}; POPT=${4:-}
Q=$B/../qcvfitter
printf "%-12s %4s %6s %8s %6s %9s %7s %s\n" design seed LABs nodes iters "wns(ns)" "place s" result
for d in calib1 calib_logic calib_arith; do
  sdc=$(ls "$HERE/designs/$d"/*.sdc | head -1)
  for s in $(seq 1 "$SEEDS"); do
    o=$OUT/${d}_s$s
    mkdir -p "$o"
    "$Q" build "$B/k3_$d/calib.json" --qsf "$HERE/int/calib_board.qsf" --sdc "$sdc" -o "$o" --name calib --seed "$s" \
      --threads 4 --place-opt "$POPT" > "$o/build.log" 2>&1
    rc=$?
    log=$o/build.log
    labs=$(awk '/^LABs .* used/{print $2; exit}' "$log")
    nodes=$(grep -o 'connections, [0-9]* routing nodes' "$log" | awk '{print $2}')
    iters=$(grep -o 'converged after [0-9]* iterations' "$log" | awk '{print $3}')
    wns=$(awk '/^clk /{print $3; exit}' "$log")
    tp=$(grep -o '^stage place  *rc [0-9]*  *[0-9.]* s' "$log" | awk '{print $5}')
    printf "%-12s %4s %6s %8s %6s %9s %7s %s\n" "$d" "$s" "${labs:--}" "${nodes:--}" "${iters:--}" "${wns:--}" "${tp:--}" "rc $rc"
  done
done

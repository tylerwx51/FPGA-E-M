#!/usr/bin/env bash
# K3 benchmark: place the calibration designs in E2, E2+E4 and E1 over seeds
# 1..N and print one line per run plus a mean per design and mode.
#
#   tools/qcvFitter/tests/place_bench.sh <build dir with k3_<design>/calib.{json,pack}> [seeds] [extra place args]
#
# The inputs are what ctest's place_<design> tests leave in
# build/tests/k3_<design>. Every run includes the placer's legality check;
# a run that fails it is reported as ILLEGAL.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
B=${1:?build tests dir, e.g. tools/qcvFitter/build/tests}
SEEDS=${2:-5}
shift 2 || true
EXTRA=("$@")
Q=$B/../qcvfitter
printf "%-12s %-8s %4s %6s %9s %9s %7s %s\n" design mode seed LABs hpwl wl time check
for d in calib1 calib_logic calib_arith; do
  dir=$B/k3_$d
  pin=/tmp/fitlab/$d/output_files/calib.pin
  pinarg=()
  [ -f "$pin" ] && pinarg=(--pins "$pin")
  # e2/e4/e1: the K3 experiment settings (timing weight 1, no bypass), spelled
  # out because the command's defaults changed in K3b; new: the defaults.
  k3=(--chain-bypass off --timing-weight 1)
  for mode in e2 e4 e1 new; do
    case $mode in
      e2) margs=(--chain-spare empty --chain-head 0 "${k3[@]}") ;;
      e4) margs=(--chain-spare fill --chain-head 0,5 "${k3[@]}") ;;
      e1) margs=(--mode e1 --chain-spare empty --chain-head 0 "${k3[@]}") ;;
      new) margs=() ;;
    esac
    tl=0 th=0 tt=0
    for s in $(seq 1 "$SEEDS"); do
      out=$("$Q" place "$dir/calib.json" "$dir/calib.pack" --qsf "$HERE/designs/$d/calib.qsf" "${pinarg[@]}" \
        --quiet --seed "$s" "${margs[@]}" "${EXTRA[@]}" -o "$dir/bench_${mode}_$s.place" 2>&1) || true
      labs=$(echo "$out" | awk '/^LABs/{print $2}')
      hp=$(echo "$out" | awk '/^wire/{gsub(",","",$3); print $3}')
      wl=$(echo "$out" | awk '/^wire/{gsub(";","",$5); print $5}')
      t=$(echo "$out" | awk '/^time  *init/{print $9}')
      ok=$(echo "$out" | grep -q ': legal' && echo legal || echo ILLEGAL)
      printf "%-12s %-8s %4s %6s %9s %9s %7s %s\n" "$d" "$mode" "$s" "$labs" "$hp" "$wl" "$t" "$ok"
      tl=$((tl + labs)); th=$((th + hp)); tt=$(echo "$tt + $t" | bc)
    done
    printf "%-12s %-8s %4s %6.1f %9.0f %9s %7.2f\n" "$d" "$mode" mean "$(echo "$tl / $SEEDS" | bc -l)" \
      "$(echo "$th / $SEEDS" | bc -l)" - "$(echo "$tt / $SEEDS" | bc -l)"
  done
done

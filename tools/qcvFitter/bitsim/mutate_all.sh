#!/usr/bin/env bash
# bitsim: every mutation of mutate.py against the decoded Quartus bitstream,
# one after another (each is a rebuild of about 6 minutes and a run of 4-15).
# Needs the RTL control's test run with --trace in <work>/rtl/test-64 (the
# cycle-level reference) and <prefix> from unfit. Run inside the dev shell.
#
#   mutate_all.sh <unfit prefix> <work> [mutation ...]
# Prints one line per mutation and writes <work>/mutations.txt.
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
prefix=$1 work=$2
shift 2
list=("$@")
[ ${#list[@]} -gt 0 ] || mapfile -t list < <(python3 "$HERE/mutate.py" --list | awk '{print $1}')
ref=$work/rtl/test-64
[ -f "$ref/ddr_trace.txt" ] || { echo "no $ref/ddr_trace.txt: run run.py test --dut rtl --trace first"; exit 2; }
for m in "${list[@]}"; do
  start=$(date +%s)
  python3 "$HERE/mutate.py" "$m" test --prefix "$prefix" --work "$work" --trace --against "$ref" \
    > "$work/mut_$m.log" 2>&1
  rc=$?
  res=$(grep '^mutate: .*\(CAUGHT\|NOT CAUGHT\)' "$work/mut_$m.log" | tail -1)
  [ -n "$res" ] || res="mutate: $m: ERROR (exit $rc, $work/mut_$m.log)"
  echo "$res ($(( $(date +%s) - start )) s)" | tee -a "$work/mutations.txt"
done

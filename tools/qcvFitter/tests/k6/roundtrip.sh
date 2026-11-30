#!/usr/bin/env bash
# asm(unfit(x)) == x: decodes a bitstream into stage files, assembles them
# again, and compares the two configurations bit by bit (by G3 class).
#
#   roundtrip.sh <qcvfitter> <in.rbf> <workdir> [--pin <file.pin>]
#
# Passes when classes a (logic), b (routing) and c (I/O) are identical and
# the only other differences are the two that an uncompressed output must
# have when the source was compressed (Quartus's calibration files):
#   d: OPT.COMPRESSION_DIS (1 bit),
#   e: option RAM strip 5 bits 22..39 (a field of the compressed stream, G3).
# Exits 77 (ctest: skipped) when the input file is absent.
set -euo pipefail
q=$1 in=$2 work=$3
shift 3
pin=()
[ "${1:-}" = --pin ] && pin=(--pin "$2")
if [ ! -f "$in" ]; then
  echo "reference bitstream $in not present: skipped"
  exit 77
fi
mkdir -p "$work"
start=$(date +%s.%N)
"$q" unfit "$in" -o "$work/x" "${pin[@]}"
mid=$(date +%s.%N)
"$q" asm "$work/x.json" "$work/x.pack" "$work/x.place" "$work/x.route" -o "$work/x.rbf"
end=$(date +%s.%N)
awk -v a="$start" -v b="$mid" -v c="$end" 'BEGIN { printf "times: unfit %.1f s, asm %.1f s\n", b - a, c - b }'
set +e
"$q" asm --compare "$in" "$work/x.rbf" 100000 > "$work/compare.txt"
set -e
cat "$work/compare.txt" | head -20
awk '
  /^  [a-e]:[a-z]+ +differing/ { cls = substr($1, 1, 1); n[cls] = $3 }
  /^    d:periphery / { if ($2 != "OPT.COMPRESSION_DIS") bad_d++ }
  /^    e:unattributed / {
    e_listed++
    if (match($2, /^oram\[5\]\[([0-9]+)\]/, m) && m[1] >= 22 && m[1] <= 39) next
    bad_e++
  }
  /^    [abc]:/ { bad_abc++ }
  END {
    ok = e_listed + 0 == n["e"] + 0 && n["a"] == 0 && n["b"] == 0 && n["c"] == 0 && n["d"] <= 1 && !bad_d && !bad_e && !bad_abc
    printf "round trip: a %d b %d c %d d %d e %d -> %s\n", n["a"], n["b"], n["c"], n["d"], n["e"], ok ? "PASS" : "FAIL"
    exit ok ? 0 : 1
  }' "$work/compare.txt"

#!/usr/bin/env bash
# The stitch: the shell extracted from one Quartus bitstream, assembled with
# the stage files of another design (unfit of it, its own shell deleted).
#   stitch.sh <qcvfitter> <shell-src.rbf> <shell-src.pin> <design.rbf> <design.pin> <work> [--no-labs]
# Must reproduce <design.rbf> (all classes; without LABs: classes b-e).
set -euo pipefail
q=$1 srb=$2 spin=$3 drb=$4 dpin=$5 work=$6 nolabs=${7:-}
here=$(cd "$(dirname "$0")" && pwd)
for f in "$srb" "$drb"; do [ -f "$f" ] || { echo "$f not present: skipped"; exit 77; }; done
mkdir -p "$work"
"$q" shell extract "$srb" --pin "$spin" -o "$work/src.shell" | head -1
"$q" unfit "$drb" -o "$work/d" --pin "$dpin" > "$work/unfit.log" || true
prefix=$work/d
classes=abcde
if [ "$nolabs" = --no-labs ]; then
  mkdir -p "$work/nolabs"
  python3 "$here/strip_labs.py" "$work/d" "$work/nolabs/d"
  prefix=$work/nolabs/d
  classes=bcde
fi
rm -f "$prefix.shell" "$work/d.shell"   # only the other design's shell is available
"$q" asm "$prefix.json" "$prefix.pack" "$prefix.place" "$prefix.route" --shell "$work/src.shell" -o "$work/s.rbf" | tail -1
set +e
"$q" asm --compare "$drb" "$work/s.rbf" 20 > "$work/compare.txt"
set -e
awk -v CLASSES=$classes -v WHAT="h1 stitch" -f "$here/compare.awk" "$work/compare.txt"

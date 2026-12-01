#!/usr/bin/env bash
# T1: two builds of one design with the same seed and thread count must give
# byte-identical results (.place, .route, .rbf). ctest det_mid_twice.
#
#   det_twice.sh <qcvfitter> <design-dir> <work> <seed> <threads>
#
# Synthesizes once (tests/synth.sh), then runs `qcvfitter build` twice.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
Q=$1 DIR=$(realpath "$2") W=$(realpath -m "$3") SEED=$4 TH=$5
rm -rf "$W"
mkdir -p "$W"
qsf=$(ls "$DIR"/*.qsf | head -1)
sdc=$(ls "$DIR"/*.sdc | head -1)
top=$(sed -n 's/^set_global_assignment -name TOP_LEVEL_ENTITY *"\{0,1\}\([^" ]*\).*/\1/p' "$qsf" | head -1)
name=$(basename "$DIR")
"$HERE/../synth.sh" "$DIR" "$W/syn" "$top" > /dev/null
for r in a b; do
  "$Q" build "$W/syn/$top.json" --qsf "$qsf" --sdc "$sdc" -o "$W/$r" --name "$top" --seed "$SEED" --threads "$TH" \
    > "$W/$r.log" 2>&1 || { tail -30 "$W/$r.log"; echo "det $name: FAIL (build $r)"; exit 1; }
  grep -E "^(stage (place|route)|total|result)" "$W/$r.log" | sed "s/^/$r: /"
done
bad=0
# The .place header names its input file (a/ or b/): compared without that line.
body() { if [ "$1" = place ]; then grep -v '^meta source ' "$2"; else cat "$2"; fi; }
for f in place route rbf; do
  if cmp -s <(body $f "$W/a/$top.$f") <(body $f "$W/b/$top.$f"); then
    echo "$top.$f: identical ($(body $f "$W/a/$top.$f" | sha256sum | cut -c1-16))"
  else
    echo "$top.$f: DIFFERENT"; bad=1
  fi
done
[ "$bad" = 0 ] || { echo "det $name seed $SEED threads $TH: FAIL"; exit 1; }
echo "det $name seed $SEED threads $TH: PASS"

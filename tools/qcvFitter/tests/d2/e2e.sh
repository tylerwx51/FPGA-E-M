#!/usr/bin/env bash
# D2-D4 end-to-end test (docs/tiles.md 6) on tests/d2/d2_tiles.json, the
# hierarchical netlist of tests/designs/d2_tiles (pe x4 with M10K and DSP,
# mix x3, LAB-only):
#   1. build --tiles: floorplan, tile fits, stamping, glue place and route,
#      sta, asm, drc; both modules stamped at every instance, 0 stamp errors;
#   2. bitsim of the bitstream against the RTL (2,000 cycles);
#   3. stamped copies identical: the bitstream decoded (bitsim's unfit files),
#      each class's members compared with its representative up to
#      translation (the tile's own routing nodes and every placed object);
#   4. cache: the same build again fits nothing; a LUT bit flipped in mix
#      refits mix's class only.
#   e2e.sh <qcvfitter> <work-dir>          prints "d2 e2e: PASS"
set -uo pipefail
ulimit -v 8000000
Q=$1 W=$(realpath -m "$2")
H=$(cd "$(dirname "$0")" && pwd)
DES=$H/../designs/d2_tiles
NL=$H/d2_tiles.json
rm -rf "$W"; mkdir -p "$W"
fail() { echo "d2 e2e: FAIL ($*)"; exit 1; }
B=(--qsf "$DES/d2_tiles.qsf" --sdc "$DES/d2_tiles.sdc" --name d2_tiles --tiles --tile-period 20 --tile-cache "$W/cache")

"$Q" build "$NL" "${B[@]}" -o "$W/b1" > "$W/b1.log" 2>&1 || { tail -30 "$W/b1.log"; fail "build"; }
grep -E "^class [0-9]|^stamp|^route \(tiles\)|^route check|^result" "$W/b1.log"
grep -q "^stamp .*: 7 instances; .* 0 errors" "$W/b1.log" || fail "expected 7 stamped instances without stamp errors"
grep -q "^route (tiles): 7 stamped instances (0 stamp errors, 0 nets repaired)" "$W/b1.log" || fail "glue route"
grep -q "^route check: check OK" "$W/b1.log" || fail "route check"

"$Q" bitsim "$W/b1/d2_tiles.rbf" --rtl "$DES" --top d2_tiles --sdc "$DES/d2_tiles.sdc" --pins "$W/b1/d2_tiles.pin" \
  --cycles 2000 -o "$W/sim" > "$W/bitsim.log" 2>&1 || { tail -10 "$W/bitsim.log"; fail "bitsim"; }
grep "^bitsim: [0-9]* inputs" "$W/bitsim.log"

# 3. members against representatives, decoded from the bitstream
while read -r cls dir key; do
  rep=; while read -r _ path mod c x0 y0 x1 y1 _ dy; do
    [ "$c" = "$cls" ] || continue
    if [ -z "$rep" ]; then rep=$x0,$y0,$x1,$y1; continue; fi
    out=$("$Q" tile compare "$W/sim/dec.json" "$W/sim/dec.pack" "$W/sim/dec.place" "$W/sim/dec.route" \
          --a "$rep" --b "$x0,$y0,$x1,$y1" --tile "$(printf '%b' "${dir//%/\\x}")")
    echo "class $cls: $path against the representative: $(echo "$out" | grep -E '^(routing|logic):' | tr '\n' ' ')"
    echo "$out" | grep -q "IDENTICAL up to translation" || fail "class $cls member $path differs"
  done < <(grep "^inst" "$W/b1/d2_tiles.floorplan")
done < <(sed -n 's/^class //p' "$W/b1/d2_tiles.tiles")

# 4. cache
"$Q" build "$NL" "${B[@]}" -o "$W/b2" > "$W/b2.log" 2>&1 || fail "second build"
grep "^tiles: [0-9]* classes" "$W/b2.log"
grep -q "^tiles: 2 classes, 2 from the cache, 0 to fit" "$W/b2.log" || fail "second build refitted a class"
python3 "$H/../d1/variants.py" "$NL" mix "$W/perm.json" "$W/mut.json" > /dev/null
"$Q" build "$W/mut.json" "${B[@]}" -o "$W/b3" > "$W/b3.log" 2>&1 || fail "build of the changed design"
grep "^tiles: [0-9]* classes" "$W/b3.log"
grep -q "^tiles: 2 classes, 1 from the cache, 1 to fit" "$W/b3.log" || fail "a change in mix should refit only mix's class"
grep -q "^class [0-9]* (mix.*: fitted" "$W/b3.log" || fail "mix was not the class refitted"
for b in b1 b2 b3; do echo "$b: $(grep -E '^stage tiles|^total' "$W/$b.log" | tr -s ' ' | tr '\n' ' ')"; done
echo "d2 e2e: PASS"

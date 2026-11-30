#!/usr/bin/env bash
# H1 round trip with the shell as a file: unfit writes <x>.shell (the HPS/DDR
# periphery) and a soc_system cell; asm reads the shell back (meta shell in
# the .pack) and must reproduce the bitstream. Also: no HPS/DDR block left
# opaque, the recorded project shell has the same key, and the refusals.
#   roundtrip.sh <qcvfitter> <in.rbf> <file.pin> <recorded.shell> <work> [--no-labs]
# --no-labs: assemble without the LAB logic (class a not compared; ddr_test).
# Exits 77 when the bitstream is absent.
set -euo pipefail
q=$1 in=$2 pin=$3 rec=$4 work=$5 nolabs=${6:-}
here=$(cd "$(dirname "$0")" && pwd)
[ -f "$in" ] || { echo "$in not present: skipped"; exit 77; }
mkdir -p "$work"
"$q" unfit "$in" -o "$work/x" --pin "$pin" > "$work/unfit.log" || true   # ddr_test: LAB problems (exit 3)
grep -E "^unfit:|soc_system|opaque" "$work/unfit.log" | head -20
[ -s "$work/x.shell" ] || { echo "no shell written"; exit 1; }
# Nothing of the HPS or the DDR periphery stays opaque.
gpio=$(awk '$1=="gpio"{printf "|GPIO_%s_%s", $2, $3}' "$work/x.shell")
left=$(grep -cE "^block (HPS_|DQS16_|DLL_|TERM_|SERPAR_|LVL_${gpio})" "$work/x.bits" || true)
echo "HPS/DDR blocks left in the side file: $left"
[ "$left" = 0 ]
key=$(awk '$1=="key"{print $2}' "$work/x.shell")
rkey=$(awk '$1=="key"{print $2}' "$rec")
echo "shell key $key, recorded project shell $rkey"
[ "$key" = "$rkey" ]
prefix=$work/x
classes=abcde
if [ "$nolabs" = --no-labs ]; then
  mkdir -p "$work/nolabs"
  python3 "$here/strip_labs.py" "$work/x" "$work/nolabs/x"
  prefix=$work/nolabs/x
  classes=bcde
fi
"$q" asm "$prefix.json" "$prefix.pack" "$prefix.place" "$prefix.route" -o "$work/x.rbf" | tail -2
set +e
"$q" asm --compare "$in" "$work/x.rbf" 20 > "$work/compare.txt"
set -e
awk -v CLASSES=$classes -v WHAT="h1 round trip" -f "$here/compare.awk" "$work/compare.txt"

# Refusals. (1) soc_system and no shell.
grep -v "^meta shell" "$prefix.pack" > "$work/noshell.pack"
if "$q" asm "$prefix.json" "$work/noshell.pack" "$prefix.place" "$prefix.route" --bits "$prefix.bits" \
     -o "$work/r1.rbf" > "$work/r1.log" 2>&1; then echo "refusal without shell: FAIL"; exit 1; fi
grep -q "give the HPS/DDR shell image" "$work/r1.log" || { echo "refusal without shell: FAIL"; exit 1; }; echo "refusal without shell: ok"
# (2) a shell whose configuration differs (one DQS16 setting changed, key recomputed).
python3 "$here/reshell.py" "$work/x.shell" "$work/other.shell"
if "$q" asm "$prefix.json" "$prefix.pack" "$prefix.place" "$prefix.route" --shell "$work/other.shell" \
     -o "$work/r2.rbf" > "$work/r2.log" 2>&1; then echo "refusal of a different shell: FAIL"; exit 1; fi
grep -q "differs from the shell these stage files were decoded with" "$work/r2.log" || { echo "refusal of a different shell: FAIL"; exit 1; }; echo "refusal of a different shell: ok"
# (3) no .pack key: only a matching --qsys binds the shell.
if "$q" asm "$prefix.json" "$work/noshell.pack" "$prefix.place" "$prefix.route" --bits "$prefix.bits" --shell "$rec" \
     -o "$work/r3.rbf" > "$work/r3.log" 2>&1; then echo "refusal without a .qsys check: FAIL"; exit 1; fi
grep -q "pass --qsys" "$work/r3.log" || { echo "refusal without a .qsys check: FAIL"; exit 1; }; echo "refusal without a .qsys check: ok"
echo "h1 refusals: PASS"

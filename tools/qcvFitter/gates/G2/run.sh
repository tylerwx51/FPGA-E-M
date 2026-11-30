#!/usr/bin/env bash
# Reproduce every G2 result into tools/qcvFitter/gates/G2/out/.
#   nix develop -c tools/qcvFitter/gates/G2/run.sh        (about 6 minutes)
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
"$here/build.sh" >/dev/null
xz=$(nix build --inputs-from "$here/../../../.." nixpkgs#xz.out --no-link --print-out-paths)
export LD_LIBRARY_PATH="$xz/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
g=$here/build/g2tiles
out=$here/out
mkdir -p "$out"

"$g" sigmap "$out/sigmap.csv"
"$g" columns >"$out/columns.txt"
"$g" clocks >"$out/clocks.txt"
"$g" regions "$out/regions.csv" 6 20:11:25 32:26:43 54:45:66 86:67:88 >"$out/regions.txt"

{
  for xd in 20 32 54 86; do "$g" grow $xd 6 1 88 2 31; done
  for xd in 20 32; do "$g" grow $xd 6 1 88 33 76; "$g" grow $xd 6 1 88 38 76; done
} >"$out/grow.txt"

{
  for w in "11 25" "26 43" "45 66" "67 88" "11 50" "11 88"; do "$g" window $w 6; done
} >"$out/windows.txt"

{
  "$g" xshift 20 32 8 6
  "$g" xshift 32 20 40 6
  "$g" xshift 54 86 8 6
  "$g" xshift 20 54 8 6
  "$g" xshift 32 86 8 6
  "$g" xshift 20 86 8 6
  "$g" xshift 32 54 8 6
  # same column-type sequence, LAB-only strips
  "$g" why 16 40 18 45 6 0
  "$g" why 11 8 19 13 44 0
  "$g" why 63 8 70 13 7 0
  "$g" why 22 8 24 13 2 0
} >"$out/xshift.txt"

# Full check (clocks, timing causes) of every class pair in regions.csv:
# each member against the first member of its class.
awk -F, 'NR>1 && $8>1 { if (!($7 in f)) { f[$7]=$0; next } split(f[$7],a,",");
  print a[2], a[4], a[3], a[5], 0, $4-a[4] }' "$out/regions.csv" |
  while read -r x0 y0 x1 y1 dx dy; do "$g" why $x0 $y0 $x1 $y1 $dx $dy; done >"$out/timing.txt"

# What breaks the pattern: one region check per break, with the first cause.
{
  "$g" why 11 36 25 41 0 2     # period is 4, not 2
  "$g" why 20 26 20 31 0 7     # across row 32 (DSP column alone)
  "$g" why 11 2 25 7 0 31      # lower span onto upper span
  "$g" why 11 69 25 74 0 4     # top edge: region reaching row 77+
  "$g" why 11 0 25 5 0 4       # bottom edge: rows 0..1
  "$g" why 10 7 25 12 0 8      # left: x=10 next to the I/O column gaps
  "$g" why 26 33 43 38 0 8     # upper span rows 33..37, right of x=34
  "$g" why 11 39 51 44 0 4     # x=51 next to the HPS
} >"$out/breaks.txt"

# Verification: random routes inside a box, translated by the shift and
# checked node by node and edge by edge on the routing graph.
N=3000
{
  echo "# claimed valid"
  "$g" verify 11 2 25 7 0 4 $N 1
  "$g" verify 11 2 25 7 0 24 $N 2
  "$g" verify 11 4 25 9 0 20 $N 3
  "$g" verify 11 33 25 38 0 4 $N 4
  "$g" verify 11 33 25 38 0 36 $N 5
  "$g" verify 11 35 25 40 0 36 $N 6
  "$g" verify 26 2 43 7 0 24 $N 7
  "$g" verify 26 39 43 44 0 32 $N 8
  "$g" verify 26 41 43 46 0 28 $N 9
  "$g" verify 45 2 66 7 0 24 $N 10
  "$g" verify 45 4 66 9 0 20 $N 11
  "$g" verify 67 2 88 7 0 24 $N 12
  "$g" verify 67 4 88 9 0 20 $N 13
  "$g" verify 11 39 50 44 0 32 $N 14
  "$g" verify 11 2 88 7 0 24 $N 15
  echo "# claimed invalid"
  "$g" verify 11 36 25 41 0 2 $N 21
  "$g" verify 11 26 25 31 0 7 $N 22
  "$g" verify 11 2 25 7 0 31 $N 23
  "$g" verify 11 69 25 74 0 4 $N 24
  "$g" verify 26 33 43 38 0 8 $N 25
  "$g" verify 10 7 25 12 0 8 $N 26
  "$g" verify 18 8 22 13 12 0 $N 27
  "$g" verify 52 8 56 13 32 0 $N 28
  "$g" verify 16 40 18 45 6 0 $N 29
  "$g" verify 11 8 19 13 44 0 $N 30
} >"$out/verify.txt"
grep -E "^#|^signature|^verify" "$out/verify.txt"

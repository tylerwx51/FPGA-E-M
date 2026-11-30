#!/usr/bin/env bash
# qcvFitter gate G3: reproduce every number in REPORT.md.
#
#   tools/qcvFitter/gates/G3/run.sh [WORK]      (default WORK=/tmp/g3work)
#
# Reads Quartus output that already exists (no fit, no assembler). The only
# Quartus tool used is quartus_cpf, to turn the .sof files (the only copies of
# most fits) into uncompressed .rbf files in WORK; it converts, it does not
# compile. Results go to WORK/out and a copy of the summaries to results/.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../../.." && pwd)
WORK=${1:-/tmp/g3work}
P=/home/tyler/.t3/projects/fpga-cpu
F=/tmp/fitlab
mkdir -p "$WORK/rbf" "$WORK/out" "$here/results"

[ -x "$here/build/shellbits" ] || "$here/build.sh"
SB="$here/build/shellbits"

# name  source                                              kind
inputs="
A   $F/fdtd2d/output_files/fdtd2d.sof                       sof
B   $F/base/output_files/fdtd2d.sof                         sof
C   $F/e2e/hw/fdtd2d/output_files/fdtd2d.sof                sof
D   $F/bt/hw/fdtd2d/output_files/fdtd2d.sof                 sof
E   $P/hw/fdtd2d/output_files/fdtd2d.sof                    sof
H   $P/hw/hps_ddr/output_files/ddr_test.sof                 sof
F   $P/hw/fdtd2d/output_files/fdtd2d.rbf                    rbf
Hq  $P/hw/hps_ddr/output_files/ddr_test.rbf                 rbf
calib1       $F/calib1/output_files/calib.rbf               rbf
calib_logic  $F/calib_logic/output_files/calib.rbf          rbf
calib_arith  $F/calib_arith/output_files/calib.rbf          rbf
"
echo "$inputs" | while read -r n src kind; do
  [ -n "$n" ] || continue
  if [ "$kind" = sof ]; then
    if [ ! -f "$WORK/rbf/$n.rbf" ]; then
      cp "$src" "$WORK/rbf/$n.sof"
      (cd "$WORK/rbf" && nix develop "$repo" -c quartus_cpf -c "$n.sof" "$n.rbf" > "$n.cpf.log" 2>&1)
    fi
  else
    cp "$src" "$WORK/rbf/$n.rbf"
  fi
  printf '%-12s %s  %s\n' "$n" "$(sha256sum < "$src" | cut -c1-64)" "$src"
done > "$WORK/out/inputs.txt"
(cd "$WORK/rbf" && sha256sum ./*.rbf) > "$WORK/out/rbf_sha256.txt"
cp "$P/hw/fdtd2d/output_files/fdtd2d.pin" "$WORK/rbf/E.pin"
cp "$P/hw/hps_ddr/output_files/ddr_test.pin" "$WORK/rbf/H.pin"

cd "$WORK/rbf"
o="$WORK/out"
$SB roundtrip A.rbf C.rbf E.rbf H.rbf F.rbf Hq.rbf calib1.rbf > "$o/roundtrip.txt"
$SB rawlost   A.rbf C.rbf E.rbf H.rbf F.rbf Hq.rbf calib1.rbf > "$o/rawlost.txt"
$SB classes   A.rbf C.rbf E.rbf H.rbf F.rbf calib1.rbf calib_logic.rbf calib_arith.rbf > "$o/classes.txt"
for p in A:C A:E C:E A:F A:H A:calib1 H:calib1 calib1:calib_logic H:Hq; do
  a=${p%%:*}; b=${p##*:}
  $SB diff "$a.rbf" "$b.rbf" > "$o/diff_${a}_${b}.txt"
done
$SB mlabbit 43 45 A.rbf C.rbf E.rbf H.rbf calib1.rbf > "$o/mlabbit.txt"
$SB portmux A.rbf C.rbf E.rbf H.rbf > "$o/portmux_ACEH.txt"
$SB ports HPS A.rbf C.rbf E.rbf H.rbf calib1.rbf > "$o/ports_HPS.txt"
$SB unattr A.rbf C.rbf E.rbf H.rbf F.rbf calib1.rbf calib_logic.rbf calib_arith.rbf > "$o/unattr.txt"
$SB opts A.rbf C.rbf E.rbf H.rbf F.rbf calib1.rbf calib_logic.rbf > "$o/opts.txt"
$SB shell "$o/shell_bits.txt" E.pin A.rbf C.rbf E.rbf H.rbf F.rbf > "$o/shell_ACEHF.txt"
$SB shell - H.pin H.rbf A.rbf > "$o/shell_Hpins.txt"
$SB shell - E.pin A.rbf calib1.rbf > "$o/shell_vs_calib.txt"
$SB shell - E.pin A.rbf $F/eco/e1/out.rbf $F/eco/e2/out.rbf $F/eco/e3/fdtd2d.rbf \
  $F/edit1/out/fdtd2d.rbf $F/edit2/out/fdtd2d.rbf $F/rt_test.rbf $F/bt/hw/fdtd2d/build/qfit/fdtd2d.rbf \
  > "$o/shell_qfit_outputs.txt"

# Summaries for the repo (no bitstreams).
r="$here/results"
cp "$o/inputs.txt" "$o/rbf_sha256.txt" "$o/roundtrip.txt" "$o/rawlost.txt" "$o/classes.txt" \
   "$o/mlabbit.txt" "$o/opts.txt" "$o/ports_HPS.txt" "$o/portmux_ACEH.txt" "$r/"
for f in "$o"/diff_*.txt; do
  # header, class counts, and every periphery / unattributed line (fabric owners are summarised)
  grep -v -E '^e:unattributed tile' "$f" > "$r/$(basename "$f")"
done
grep -v '^OUT ' "$o/shell_ACEHF.txt" > "$r/shell_ACEHF.txt"
grep '^OUT ' "$o/shell_ACEHF.txt" > "$r/shell_outside_ACEHF.txt" || true
for f in shell_Hpins shell_vs_calib shell_qfit_outputs; do grep -v '^OUT ' "$o/$f.txt" > "$r/$f.txt"; done
gzip -9c "$o/shell_bits.txt" > "$r/shell_bits.txt.gz"
echo "done: $o (summaries in $r)"

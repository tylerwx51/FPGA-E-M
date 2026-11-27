#!/usr/bin/env bash
# Record what qfit needs from a finished Quartus compile (once per full build):
#   qfit-base.sh <project dir> <base dir>
# Writes into <base dir>:
#   base.rbf   uncompressed bitstream of output_files/fdtd2d.sof
#   base.svf   the same as a JTAG SVF (rbf2jam.py takes the option header from it)
#   ba.qsf     the project with every LAB cell and register location (back-annotation)
#   map.rpt    Quartus synthesis report (state machine encodings, inverted registers)
#   base.json  coarse Yosys netlist of the RTL that was compiled
#   inputs.sha256  the Quartus settings (qsf, sdc, Platform Designer system); a
#              change to them makes qfit-eco.sh decline
#   sof.sha256 the .sof this base belongs to (written last: a base without it is incomplete)
# Back-annotation runs on a copy of the project, so the project itself is untouched.
# The sources must still be the ones the .sof was compiled from (the build ID
# in output_files/fdtd2d.build_id), since base.json is made from them.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
proj=$(cd "$1" && pwd)
mkdir -p "$2"
base=$(cd "$2" && pwd)
rev=fdtd2d
t0=$(date +%s.%N)
step() { printf '%6.1fs  %s\n' "$(echo "$(date +%s.%N) - $t0" | bc)" "$*"; }

[ -f "$proj/output_files/$rev.sof" ] || { echo "qfit-base: no output_files/$rev.sof (run the Quartus compile first)" >&2; exit 1; }
if [ -f "$proj/scripts/build_id.py" ]; then
  have=$(head -1 "$proj/output_files/$rev.build_id" 2>/dev/null || true)
  now=$(cd "$proj" && python3 scripts/build_id.py --print)
  if [ "$have" != "$now" ]; then
    echo "qfit-base: the sources (build ID $now) are not the ones output_files/$rev.sof was compiled from (${have:-unknown}); compile them with Quartus first" >&2
    exit 1
  fi
fi
rm -f "$base/sof.sha256"
step "copying the compiled project"
(cd "$proj" && sha256sum $(ls fdtd2d.qsf fdtd2d.sdc soc_system.qsys 2>/dev/null)) > "$base/inputs.sha256"
rm -rf "$base/proj"
mkdir -p "$base/proj"
for f in db output_files gen rtl soc_system hps_isw_handoff "$rev.qpf" "$rev.qsf" "$rev.sdc" soc_system.qsys; do
  [ -e "$proj/$f" ] && cp -a "$proj/$f" "$base/proj/"
done
cd "$base/proj"
step "back-annotating placement (quartus_cdb)"
quartus_cdb "$rev" --back_annotate=lc > "$base/ba.log" 2>&1
cp "$rev.qsf" "$base/ba.qsf"
cp "output_files/$rev.map.rpt" "$base/map.rpt"
cp "output_files/$rev.sta.rpt" "$base/sta.rpt"
step "bitstream and SVF (quartus_cpf)"
quartus_cpf -c "output_files/$rev.sof" "$base/base.rbf" > "$base/cpf.log" 2>&1
quartus_cpf -c -q 10MHz -g 3.3 -n p "output_files/$rev.sof" "$base/base.svf" >> "$base/cpf.log" 2>&1
step "Yosys netlist of the compiled RTL"
"$here/front.sh" "$base/proj" "$base/base.json"
sha256sum "output_files/$rev.sof" > "$base/sof.sha256"
rm -rf "$base/proj/db" "$base/proj/output_files" "$base/proj/soc_system"
step "done: $base"

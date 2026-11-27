#!/usr/bin/env bash
# Incremental fit of an RTL edit on top of a Quartus base (qfit-base.sh):
#   qfit-eco.sh <base dir> <project dir> <out dir>
# Writes <out dir>/fdtd2d.rbf and fdtd2d.jam (load with qfit-program.sh).
# Exit status 3: the change needs the full Quartus compile.
#
# Tools: QFIT (the qfit binary), YOSYS and SLANG (yosys-slang plugin), python3.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
base=$(cd "$1" && pwd)
proj=$(cd "$2" && pwd)
mkdir -p "$3"
out=$(cd "$3" && pwd)
: "${QFIT:=qfit}"
t0=$(date +%s.%N)
step() { printf '%6.1fs  %s\n' "$(echo "$(date +%s.%N) - $t0" | bc)" "$*"; }

if [ -f "$proj/output_files/fdtd2d.sof" ] && ! (cd "$proj" && sha256sum -c --status "$base/sof.sha256"); then
  echo "qfit: note: output_files/fdtd2d.sof differs from the qfit base; run qfit-base.sh after a full compile" >&2
fi
# Settings and the HPS system are outside the RTL diff.
decline() { echo "qfit: cannot do this change incrementally: $*" >&2; exit 3; }
[ -f "$base/sof.sha256" ] && [ -f "$base/inputs.sha256" ] || decline "no complete qfit base in $base (run qfit-base.sh)"
changed=$(cd "$proj" && sha256sum -c --quiet "$base/inputs.sha256" 2>/dev/null | sed 's/:.*//' | tr '\n' ' ' || true)
[ -z "$changed" ] || decline "Quartus settings changed: $changed"
step "Yosys netlist of the edited RTL"
"$here/front.sh" "$proj" "$out/new.json"
step "diff against the base"
set +e
python3 "$here/ecodiff.py" "$base/base.json" "$out/new.json" "$base/ba.qsf" "$out" "$base/map.rpt" "$proj"
rc=$?
set -e
[ $rc -eq 0 ] || exit $rc
if [ ! -s "$out/plan.txt" ]; then
  step "no logic change; the base bitstream stands"
  cp "$base/base.rbf" "$out/fdtd2d.rbf"
else
  step "synthesis of the changed logic"
  "$here/eco_synth.sh" "$out/eco.json" "$out/map.json"
  python3 "$here/map2txt.py" "$out/map.json" "$out/net.txt"
  step "place, route and patch"
  set +e
  "$QFIT" eco 5CSEBA6U23I7 "$base/base.rbf" "$base/ba.qsf" "$out/plan.txt" "$out/net.txt" "$out/fdtd2d.rbf" > "$out/placed.txt"
  rc=$?
  set -e
  [ $rc -eq 0 ] || exit 3
fi
python3 "$here/rbf2jam.py" "$base/base.svf" "$base/base.rbf" "$out/fdtd2d.rbf" "$out/fdtd2d.jam" > /dev/null
step "done: $out/fdtd2d.rbf, $out/fdtd2d.jam"

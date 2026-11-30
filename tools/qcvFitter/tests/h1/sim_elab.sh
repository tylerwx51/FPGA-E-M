#!/usr/bin/env bash
# H2 simulation hook: unfit base.rbf, check the soc_system cell against the
# stub, and elaborate it with the stand-in (src/blocks/hps/soc_system_sim.sv)
# and hw/fdtd2d/sim/ddr_model.sv (Verilator, lint-only: elaboration, no run).
#   sim_elab.sh <qcvfitter> <base.rbf> <fdtd2d.pin> <repo root with hw/> <work>
# Exits 77 when the bitstream or hw/fdtd2d is absent.
set -euo pipefail
q=$1 rbf=$2 pin=$3 main=$4 work=$5
here=$(cd "$(dirname "$0")" && pwd)
src=$(cd "$here/../.." && pwd)
for f in "$rbf" "$main/hw/fdtd2d/sim/ddr_model.sv" "$main/hw/fdtd2d/gen/fdtd_pkg.sv"; do
  [ -f "$f" ] || { echo "$f not present: skipped"; exit 77; }
done
mkdir -p "$work"
"$q" unfit "$rbf" -o "$work/x" --pin "$pin" --no-verify > "$work/unfit.log"
python3 "$here/sim_elab.py" "$work/x.json" "$src/../qfit/yosys/stubs.sv" "$work/elab_top.sv"
verilator --lint-only -Wno-fatal -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNDRIVEN --top-module elab_top \
  "$main/hw/fdtd2d/gen/fdtd_pkg.sv" "$main/hw/fdtd2d/sim/ddr_model.sv" "$src/src/blocks/hps/soc_system_sim.sv" \
  "$work/elab_top.sv" > "$work/verilator.log" 2>&1 || { cat "$work/verilator.log"; echo "elaboration: FAIL"; exit 1; }
grep -c "%Warning" "$work/verilator.log" | sed 's/^/verilator warnings: /' || true
echo "elaboration: PASS"

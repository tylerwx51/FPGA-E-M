#!/usr/bin/env bash
# One-step decoder check of a compiled calibration design.
#   check.sh <design dir> <back-annotated dir> [qfit sim flags...]
# The design dir holds calib.v and output_files/ from Quartus; the
# back-annotated dir is a copy after `quartus_cdb calib --back_annotate=lc`.
# Needs verilator on PATH (or in nix) and QFIT pointing at the qfit binary.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
dir=$1 ba=$(cd "$2" && pwd)
shift 2
QFIT=${QFIT:-qfit}
CYCLES=${CYCLES:-40}
cd "$dir"
if [ ! -x vobj/Vcalib ] || [ calib.v -nt vobj/Vcalib ]; then
  verilator --cc --exe --build --trace -O2 -Wno-WIDTH -Wno-UNUSED --top-module calib \
    -Mdir vobj calib.v "$here/tb_calib.cpp" > vobj.log 2>&1
fi
[ -f rtl.vcd ] || ./vobj/Vcalib "$CYCLES" rtl.vcd > rtl.trace
# Column header (register sites) for the force file.
"$QFIT" sim 5CSEBA6U23I7 output_files/calib.rbf 1 dumpff=hdr.ff > /dev/null 2>&1
python3 "$here/onestep.py" force calib.v "$ba/calib.qsf" rtl.vcd hdr.ff "$CYCLES" > force.txt
"$QFIT" sim 5CSEBA6U23I7 output_files/calib.rbf "$CYCLES" force=force.txt dumpff=step.ff "$@" > /dev/null 2>&1
python3 "$here/onestep.py" check calib.v "$ba/calib.qsf" rtl.vcd step.ff

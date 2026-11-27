#!/usr/bin/env bash
# Map qfit's ECO module (ecodiff.py) to Cyclone V cells:
#   eco_synth.sh <eco.json> <out.json>
# synth_intel_alm's script with three changes: multi-operand adders go
# through maccmap so they end in a carry chain (alumacc alone leaves $macc
# cells that become plain LUTs), no RAM/DSP inference, and registers become
# plain flip-flops (enables and clears folded into the LUTs, qfit_dff.v).
set -euo pipefail
here=$(cd "$(dirname "$0")/.." && pwd)
: "${YOSYS:=yosys}"
"$YOSYS" -q -p "read_json $1; hierarchy -top eco;
  synth_intel_alm -family cyclonev -top eco -noiopad -noclkbuf -nobram -nolutram -nodsp -run begin:coarse;
  proc -latches error; flatten; tribuf -logic; deminout; opt_expr; opt_clean; opt -nodffe -nosdff; fsm; opt;
  wreduce; peepopt; opt_clean; share; techmap -map +/cmp2lut.v -D LUT_WIDTH=6; opt_expr; opt_clean;
  alumacc; maccmap; opt_clean; alumacc;
  techmap -map +/intel_alm/common/arith_alm_map.v; opt; memory -nomap; opt_clean;
  memory_map; opt -full;
  check -latchonly -assert; techmap; dfflegalize -cell \$_DFF_P_ 0;
  techmap -map $here/yosys/qfit_dff.v;
  opt -full -undriven -mux_undef; clean -purge;
  synth_intel_alm -family cyclonev -top eco -noiopad -noclkbuf -nobram -nolutram -nodsp -run map_luts:;
  tee -q -o $2.stat stat; write_json $2"

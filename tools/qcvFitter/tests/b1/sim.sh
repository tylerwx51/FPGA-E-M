#!/usr/bin/env bash
# B1: the QCV_M10K simulation model against a behavioural RAM (tests/b1/sim/m10k_tb.v).
#   sim.sh iverilog|verilator <workdir>
set -euo pipefail
sim=$1 work=$2
here=$(cd "$(dirname "$0")" && pwd)
q=$(cd "$here/../.." && pwd)
srcs=("$here/sim/m10k_tb.v" "$q/src/blocks/m10k/qcv_m10k_sim.v" "$q/synth/mem_sim_vl.v")
ulimit -v 8000000
mkdir -p "$work"
cd "$work"
case $sim in
iverilog)
  iverilog -g2012 -o tb.vvp -s m10k_tb "${srcs[@]}"
  vvp -n tb.vvp
  ;;
verilator)
  verilator --binary --timing -j 4 -Wno-fatal -Wno-lint -Wno-style --top-module m10k_tb -Mdir vobj "${srcs[@]}" > build.log 2>&1 ||
    { tail -20 build.log; exit 1; }
  ./vobj/Vm10k_tb
  ;;
*) echo "unknown simulator $sim"; exit 2 ;;
esac

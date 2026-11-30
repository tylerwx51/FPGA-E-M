#!/usr/bin/env bash
# Targeted check of the G1b M10K mapping (QCV_M10K): three RTL memories
# (unit/dut.v) through the same memory steps as flow.sh, then RTL and netlist
# side by side in Icarus with random stimulus (unit/tb.v).
#
#   nix develop -c tools/qcvFitter/gates/G1b/unit/m10k_unit.sh [out-dir]
set -euo pipefail
H=$(cd "$(dirname "$0")" && pwd)
D=$(cd "$H/../../../synth" && pwd)
O=$(realpath -m "${1:-/tmp/qcv-g1b/unit}")
C=$(dirname "$(command -v yosys)")/../share/yosys/intel_alm/common
mkdir -p "$O"; cd "$O"
for top in dc tdp tdp2; do
  yosys -q -l $top.log -p "read_verilog $H/dut.v; read_verilog -lib $D/../src/blocks/m10k/qcv_m10k_sim.v
    synth_intel_alm -family cyclonev -top $top -noiopad -noclkbuf -run begin:coarse
    proc; opt; memory -nomap; opt_clean
    memory_libmap -lib $D/m10k_qcv.txt; techmap -map $D/m10k_qcv_map.v
    synth_intel_alm -family cyclonev -top $top -noiopad -noclkbuf -run map_bram:
    tee -q -o $top.stat stat; rename $top ${top}_syn; write_verilog -noattr ${top}_syn.v"
  echo "$top: $(grep -E '^ +[0-9]+ +(QCV|MISTRAL)' $top.stat | tr -s ' ' | tr '\n' ';')"
done
iverilog -g2012 -Dcyclonev -o tb.vvp "$H/tb.v" "$H/dut.v" dc_syn.v tdp_syn.v tdp2_syn.v \
  "$D/../src/blocks/m10k/qcv_m10k_sim.v" "$C/alm_sim.v" "$C/dff_sim.v" "$C/misc_sim.v" 2> iverilog.log
vvp -n tb.vvp | tee sim.txt | grep -v finish
grep -q '^PASS' sim.txt

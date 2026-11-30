#!/usr/bin/env bash
# Simulates a netlist written by `qcvfitter unfit` (Yosys JSON of MISTRAL_*
# cells) against a reference -- a calibration design's RTL (module `calib`)
# or another netlist JSON -- with the same stimulus: a free-running clock on
# input `clk` (the designs have no other input). Every output port of the
# netlist is compared after each rising edge.
#
#   sim_calib.sh <ref: calib.v | ref.json> <netlist.json> <cycles> [workdir] [--expect-diff]
#
# Cell models: Yosys's own (share/yosys/intel_alm/common/*_sim.v), with
# iverilog; the dev shell has both. Prints the cycles with differing outputs;
# exits 0 when there are none (with --expect-diff: when there are some).
set -euo pipefail
ref=$1 json=$2 cycles=$3
work=${4:-$(mktemp -d)}
expect_diff=0
[ "${5:-}" = --expect-diff ] && expect_diff=1
mkdir -p "$work"
share=$(dirname "$(dirname "$(command -v yosys)")")/share/yosys/intel_alm/common
yosys -q -p "read_json $json; rename top dut; write_verilog -noattr $work/dut.v" >/dev/null
if [ "${ref##*.}" = json ]; then
  yosys -q -p "read_json $ref; rename top calib; write_verilog -noattr $work/ref.v" >/dev/null
  refv=$work/ref.v
else
  refv=$ref
fi
# Output ports and widths of the netlist (the reference has the same ports).
python3 -I - "$json" > "$work/ports.txt" <<'PY'
import json, sys
m = json.load(open(sys.argv[1]))["modules"]
top = next(n for n, v in m.items() if v.get("attributes", {}).get("top"))
for name, p in m[top]["ports"].items():
    if p["direction"] == "output":
        print(name, len(p["bits"]))
PY
{
  echo '`timescale 1ns/1ps'
  echo 'module tb;'
  echo '  reg clk = 0;'
  while read -r name width; do
    echo "  wire [$((width - 1)):0] r_$name, d_$name;"
  done < "$work/ports.txt"
  conn_r=".clk(clk)" conn_d=".clk(clk)"
  while read -r name width; do
    conn_r="$conn_r, .\\$name (r_$name)"
    conn_d="$conn_d, .\\$name (d_$name)"
  done < "$work/ports.txt"
  echo "  calib ref_i ($conn_r);"
  echo "  dut dut_i ($conn_d);"
  echo '  integer i, bad = 0, toggles = 0;'
  echo '  reg same, prev_valid = 0;'
  echo "  reg [1023:0] cur, prev;"
  echo '  initial begin'
  echo "    for (i = 0; i < $cycles; i = i + 1) begin"
  echo '      #5 clk = 1;'
  echo '      #5 clk = 0;'
  echo '      #1;'
  echo '      same = 1;'
  echo '      cur = 0;'
  while read -r name width; do
    echo "      if (r_$name !== d_$name) same = 0;"
    echo "      cur = (cur << $width) | d_$name;"
  done < "$work/ports.txt"
  echo '      if (prev_valid && cur !== prev) toggles = toggles + 1;'
  echo '      prev = cur; prev_valid = 1;'
  echo '      if (!same) begin'
  echo '        if (bad < 5) $display("cycle %0d differs", i);'
  echo '        bad = bad + 1;'
  echo '      end'
  echo '    end'
  echo "    \$display(\"cycles %0d differing %0d output-changes %0d\", $cycles, bad, toggles);"
  echo '    $finish;'
  echo '  end'
  echo 'endmodule'
} > "$work/tb.v"
iverilog -g2012 -o "$work/sim" -s tb "$work/tb.v" "$refv" "$work/dut.v" \
  "$share/alm_sim.v" "$share/dff_sim.v" "$share/misc_sim.v"
out=$(vvp -n "$work/sim" | grep -v '\$finish')
echo "$out"
bad=$(echo "$out" | sed -n 's/.*differing \([0-9]*\).*/\1/p')
changes=$(echo "$out" | sed -n 's/.*output-changes \([0-9]*\).*/\1/p')
if [ "${changes:-0}" -eq 0 ]; then
  echo "outputs never change: the comparison would prove nothing" >&2
  exit 1
fi
if [ "$expect_diff" = 1 ]; then [ "${bad:-0}" -gt 0 ]; else [ "${bad:-1}" -eq 0 ]; fi

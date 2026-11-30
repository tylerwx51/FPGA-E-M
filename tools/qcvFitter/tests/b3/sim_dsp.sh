#!/usr/bin/env bash
# B3: tests/b3/regmul/regmul.v through Yosys (synth_intel_alm), DSP prepack
# with register absorption, encode of every block into a device, decode back
# to cells (test_dsp sim), then the resulting netlist -- Yosys's own cell
# models for MISTRAL_MUL*/MISTRAL_FF/... -- simulated against the RTL with
# random inputs (clock enable and reset included). Outputs are compared after
# every rising edge once the RTL's registers hold values (not x).
#
#   sim_dsp.sh <test_dsp> <workdir> [cycles] [--fault]
# With --fault, test_dsp flips one operand bit's inverter after encoding and
# the script passes only if the simulation finds differences.
set -euo pipefail
td=$1 work=$2 cycles=${3:-3000} fault=${4:-}
here=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$work"
"$here/../synth.sh" "$here/regmul" "$work/synth" regmul >/dev/null
"$td" sim "$work/synth/regmul.json" "$work/dut.v" $fault
share=$(dirname "$(dirname "$(command -v yosys)")")/share/yosys/intel_alm/common
cat > "$work/tb.v" <<'TB'
`timescale 1ns/1ps
module tb;
  reg clk = 0, ce = 0, rst = 0;
  reg signed [17:0] a = 0, b = 0, c = 0;
  reg [15:0] u = 0; reg signed [19:0] v = 0; reg signed [8:0] s9 = 0, t9 = 0;
  wire signed [35:0] r_p0, r_p1, r_q, r_p3, d_p0, d_p1, d_q, d_p3;
  wire signed [36:0] r_p2, d_p2;
  wire signed [17:0] r_p9, d_p9;
  regmul ref_i (.clk(clk), .ce(ce), .rst(rst), .a(a), .b(b), .c(c), .u(u), .v(v), .s9(s9), .t9(t9),
                .p0(r_p0), .p1(r_p1), .p2(r_p2), .q(r_q), .p3(r_p3), .p9(r_p9));
  dut dut_i (.clk(clk), .ce(ce), .rst(rst), .a(a), .b(b), .c(c), .u(u), .v(v), .s9(s9), .t9(t9),
             .p0(d_p0), .p1(d_p1), .p2(d_p2), .q(d_q), .p3(d_p3), .p9(d_p9));
  integer i, bad = 0, compared = 0, changes = 0;
  reg [255:0] cur, prev = 0;
  task check; input [255:0] r, d; input [8*4:1] name;
    if (^r !== 1'bx) begin
      compared = compared + 1;
      if (r !== d) begin
        if (bad < 10) $display("cycle %0d %0s: ref %h dut %h", i, name, r, d);
        bad = bad + 1;
      end
    end
  endtask
  initial begin
    for (i = 0; i < `CYCLES; i = i + 1) begin
      // Inputs change away from the edge; corner values now and then.
      a = ($random & 7) == 0 ? -18'sd131072 : $random; b = ($random & 7) == 0 ? 18'sd131071 : $random;
      c = $random; u = $random; v = ($random & 7) == 0 ? -20'sd524288 : $random;
      s9 = $random; t9 = ($random & 7) == 0 ? -9'sd256 : $random;
      ce = ($random & 3) != 0; rst = ($random & 15) == 0;
      #2 check(r_q, d_q, "q");
      #3 clk = 1;
      #1;
      check(r_p0, d_p0, "p0"); check(r_p1, d_p1, "p1"); check(r_p2, d_p2, "p2");
      check(r_p3, d_p3, "p3"); check(r_p9, d_p9, "p9");
      cur = {d_p0, d_p1, d_p2, d_p3, d_p9};
      if (cur !== prev) changes = changes + 1;
      prev = cur;
      #4 clk = 0;
    end
    $display("cycles %0d compared %0d differing %0d output-changes %0d", `CYCLES, compared, bad, changes);
    $finish;
  end
endmodule
TB
iverilog -g2012 -DCYCLES=$cycles -o "$work/sim" -s tb "$work/tb.v" "$here/regmul/regmul.v" "$work/dut.v" \
  "$share/alm_sim.v" "$share/dff_sim.v" "$share/misc_sim.v" "$share/dsp_sim.v"
out=$(vvp -n "$work/sim" | grep -v '\$finish')
echo "$out"
bad=$(echo "$out" | sed -n 's/.*differing \([0-9]*\).*/\1/p')
cmp=$(echo "$out" | sed -n 's/.*compared \([0-9]*\).*/\1/p')
chg=$(echo "$out" | sed -n 's/.*output-changes \([0-9]*\).*/\1/p')
[ "${chg:-0}" -gt $((cycles / 2)) ] || { echo "outputs barely change: the comparison would prove little" >&2; exit 1; }
[ "${cmp:-0}" -gt $((cycles * 5)) ] || { echo "too few comparisons" >&2; exit 1; }
if [ "$fault" = --fault ]; then [ "${bad:-0}" -gt 0 ]; else [ "${bad:-1}" -eq 0 ]; fi

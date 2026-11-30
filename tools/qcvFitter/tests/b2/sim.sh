#!/usr/bin/env bash
# B2 function test: a small design with MLAB memories (tests/b2/sim/mlab_test.v:
# two 32 x 8 RAMs with separate read and write addresses, one read
# asynchronously, one through a register) through
#   Yosys -> prepack -> encode -> device bits -> read back -> decode
# (test_mlab --decode), the netlist rebuilt from the decoded cells
# (patch_netlist.py), simulated with iverilog against the RTL. Then the same
# with a deliberately wrong decode (two read address bits swapped), which must
# differ.
#
#   sim.sh <test_mlab> <workdir>
set -euo pipefail
tm=$1 work=$2
here=$(cd "$(dirname "$0")" && pwd)
q=$(cd "$here/../.." && pwd)
ulimit -v 8000000
mkdir -p "$work"
share=$(dirname "$(dirname "$(command -v yosys)")")/share/yosys/intel_alm/common
"$q/tests/synth.sh" "$here/sim" "$work" mlab_test > /dev/null
grep -E 'MISTRAL_(MLAB|FF)' "$work/stat.txt" | sed 's/^ */yosys: /'
"$tm" --decode "$work/mlab_test.json" "$work/decoded.txt"

cat > "$work/tb.v" <<'EOF'
`timescale 1ns/1ps
module tb;
  reg clk = 0, we = 0;
  reg [4:0] waddr = 0, raddr = 0, raddr2 = 0;
  reg [7:0] wd = 0;
  wire [7:0] q_r, q_d, qr_r, qr_d;
  mlab_test ref_i (.clk(clk), .we(we), .waddr(waddr), .wd(wd), .raddr(raddr), .raddr2(raddr2), .q(q_r), .qr(qr_r));
  dut dut_i (.clk(clk), .we(we), .waddr(waddr), .wd(wd), .raddr(raddr), .raddr2(raddr2), .q(q_d), .qr(qr_d));
  integer i, bad = 0, checks = 0, seed = 1;
  task check;
    begin
      if (^q_r !== 1'bx) begin
        checks = checks + 1;
        if (q_r !== q_d) begin
          if (bad < 5) $display("t=%0t q differs: ref %h dut %h (raddr %0d)", $time, q_r, q_d, raddr);
          bad = bad + 1;
        end
      end
      if (^qr_r !== 1'bx) begin
        checks = checks + 1;
        if (qr_r !== qr_d) begin
          if (bad < 5) $display("t=%0t qr differs: ref %h dut %h", $time, qr_r, qr_d);
          bad = bad + 1;
        end
      end
    end
  endtask
  initial begin
    // Fill both memories, then random traffic. The asynchronous read is
    // checked twice per cycle (address changes mid-cycle).
    for (i = 0; i < 32; i = i + 1) begin
      we = 1; waddr = i; wd = $random(seed);
      #5 clk = 1; #5 clk = 0;
    end
    for (i = 0; i < 3000; i = i + 1) begin
      we = $random(seed); waddr = $random(seed); wd = $random(seed);
      raddr = $random(seed); raddr2 = $random(seed);
      #2 check;
      #3 clk = 1;
      #1 check;
      raddr = $random(seed);
      #1 check;
      #3 clk = 0;
    end
    $display("checks %0d differing %0d", checks, bad);
    $finish;
  end
endmodule
EOF

run() { # <decoded json> <label>
  yosys -q -p "read_json $1; rename mlab_test dut; write_verilog -noattr $work/dut_$2.v" > /dev/null
  iverilog -g2012 -o "$work/sim_$2" -s tb "$work/tb.v" "$here/sim/mlab_test.v" "$work/dut_$2.v" \
    "$share/alm_sim.v" "$share/dff_sim.v" "$share/misc_sim.v" "$q/src/blocks/mlab/qcv_mlab_sim.v"
  vvp -n "$work/sim_$2" | grep -v '\$finish'
}
python3 -I "$here/patch_netlist.py" "$work/mlab_test.json" "$work/decoded.txt" "$work/decoded.json"
out=$(run "$work/decoded.json" ok)
echo "$out"
python3 -I "$here/patch_netlist.py" "$work/mlab_test.json" "$work/decoded.txt" "$work/mutated.json" --mutate
mut=$(run "$work/mutated.json" mut | tail -1)
echo "negative control: $mut"
bad=$(echo "$out" | sed -n 's/^checks [0-9]* differing \([0-9]*\)$/\1/p')
mbad=$(echo "$mut" | sed -n 's/^checks [0-9]* differing \([0-9]*\)$/\1/p')
regs=$(grep -c '^ff ' "$work/decoded.txt" || true)
if [ "$bad" = 0 ] && [ -n "$mbad" ] && [ "$mbad" != 0 ] && [ "$regs" -gt 0 ]; then
  echo "mlab sim: PASS"
else
  echo "mlab sim: FAIL"
  exit 1
fi

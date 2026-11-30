// Small mixed design for the netlist reader's unit test: counter (carry
// chain), registers with enable and synchronous reset, a LUTRAM/M10K memory,
// a multiplier and a bidirectional pad. Regenerate data/small.json with
//   nix develop -c tools/qcvFitter/tests/synth.sh tools/qcvFitter/tests/data /tmp/small small
module sub(input clk, input [7:0] a, input [7:0] b, output reg [15:0] p);
  always @(posedge clk) p <= a * b;
endmodule

module small(input clk, input rst, input en, input [7:0] din, output [7:0] q, output [15:0] prod,
             inout sda);
  reg [7:0] cnt = 0;
  always @(posedge clk)
    if (rst) cnt <= 0;
    else if (en) cnt <= cnt + 1;
  reg [7:0] mem [0:255];
  reg [7:0] rd;
  always @(posedge clk) begin
    if (en) mem[cnt] <= din;
    rd <= mem[din];
  end
  assign q = rd ^ cnt;
  sub u_mul(.clk(clk), .a(cnt), .b(din), .p(prod));
  assign sda = cnt[0] ? 1'b0 : 1'bz;
endmodule

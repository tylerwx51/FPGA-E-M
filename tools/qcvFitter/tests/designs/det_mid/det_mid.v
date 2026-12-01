// T1: mid-size design for the build-reproducibility test (ctest det_mid_twice).
// Large enough that the placer splits its moves over 4 worker strips
// (more than 6,000 movable ALMs over more than 32 columns and 24 rows), with
// multi-LAB carry chains (40-bit accumulators), so that chain spans and LAB
// swaps happen near strip boundaries in both phases. LANES lanes, each an
// accumulator fed from a rotated LFSR word and its neighbour's mix register,
// folded by a pipelined XOR tree onto the LEDs.
module det_mid #(parameter LANES = 160, parameter W = 40)
  (input FPGA_CLK1_50, input [1:0] SW, output [7:0] LED);
  wire clk = FPGA_CLK1_50;
  reg [63:0] lfsr = 64'h1;
  always @(posedge clk) lfsr <= {lfsr[62:0], lfsr[63] ^ lfsr[62] ^ lfsr[60] ^ lfsr[59] ^ SW[0]};
  wire [W-1:0] mix [0:LANES-1];
  genvar i;
  generate
    for (i = 0; i < LANES; i = i + 1) begin : lane
      wire [127:0] rr = {lfsr, lfsr} >> (i % 64);
      reg [W-1:0] acc = 0, m = 0;
      always @(posedge clk) begin
        acc <= acc + (rr[W-1:0] ^ mix[(i + 1) % LANES]);
        m <= acc ^ {acc[4:0], acc[W-1:5]} ^ (SW[1] ? mix[(i + 7) % LANES] : {W{1'b0}});
      end
      assign mix[i] = m;
    end
  endgenerate
  // XOR fold, 4 lanes per stage
  reg [W-1:0] f1 [0:LANES/4-1];
  reg [W-1:0] f2 [0:LANES/16-1];
  reg [W-1:0] f3 = 0;
  integer k;
  always @(posedge clk) begin
    for (k = 0; k < LANES / 4; k = k + 1)
      f1[k] <= mix[4*k] ^ mix[4*k+1] ^ mix[4*k+2] ^ mix[4*k+3];
    for (k = 0; k < LANES / 16; k = k + 1)
      f2[k] <= f1[4*k] ^ f1[4*k+1] ^ f1[4*k+2] ^ f1[4*k+3];
  end
  reg [W-1:0] x;
  always @(*) begin
    x = 0;
    for (k = 0; k < LANES / 16; k = k + 1)
      x = x ^ f2[k];
  end
  always @(posedge clk) f3 <= x;
  assign LED = f3[7:0] ^ f3[15:8] ^ f3[23:16] ^ f3[31:24] ^ f3[39:32];
endmodule

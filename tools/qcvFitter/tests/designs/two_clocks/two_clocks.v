// Two clocks from two pins, and a register on the falling edge of the first.
module two_clocks(input FPGA_CLK1_50, input FPGA_CLK2_50, input [3:0] SW, output [7:0] LED);
  reg [2:0] a = 3'd0, b = 3'd0;
  reg [1:0] n = 2'd0;
  always @(posedge FPGA_CLK1_50) a <= a + 3'd1;
  always @(posedge FPGA_CLK2_50) b <= b + {2'd0, SW[0]} + 3'd1;
  always @(negedge FPGA_CLK1_50) n <= {n[0], a[1] ^ SW[1]};
  assign LED = {n, b, a};
endmodule

// Combinational paths from pins to pins (LED[5:0]), plus one registered
// output so that the design has a clock.
module comb_path(input FPGA_CLK1_50, input [1:0] KEY, input [3:0] SW, output [7:0] LED);
  reg [1:0] t = 2'd0;
  always @(posedge FPGA_CLK1_50) t <= t + {1'b0, SW[0]} + 2'd1;
  assign LED[3:0] = SW ^ {4{KEY[0]}};
  assign LED[4] = &SW | ~KEY[1];
  assign LED[5] = (SW[1:0] == KEY) ^ SW[3];
  assign LED[7:6] = t;
endmodule

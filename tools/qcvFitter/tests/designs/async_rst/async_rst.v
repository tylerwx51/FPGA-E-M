// Asynchronous reset from a pin: KEY[0] (pressed = 0) clears a counter and
// presets a shift register (set = clear of an inverted register in Yosys).
module async_rst(input FPGA_CLK1_50, input [1:0] KEY, input [3:0] SW, output [7:0] LED);
  reg [4:0] cnt = 5'd0;
  reg [2:0] sr = 3'b111;
  always @(posedge FPGA_CLK1_50 or negedge KEY[0])
    if (!KEY[0]) cnt <= 5'd0;
    else cnt <= cnt + {4'd0, SW[0] | cnt[4]} + 5'd1;
  always @(posedge FPGA_CLK1_50 or negedge KEY[0])
    if (!KEY[0]) sr <= 3'b111;
    else sr <= {sr[1:0], SW[1] ^ cnt[2]};
  assign LED = {sr, cnt};
endmodule

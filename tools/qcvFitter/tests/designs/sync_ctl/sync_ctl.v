// Synchronous clear, clock enable and load: KEY[0] (pressed = 0) clears,
// SW[0] enables, SW[1] loads a pattern from SW[3:2]; else the register counts.
// A second register has its own enable (SW[2]) and clear (KEY[1]).
module sync_ctl(input FPGA_CLK1_50, input [1:0] KEY, input [3:0] SW, output [7:0] LED);
  reg [5:0] r = 6'd0;
  reg [1:0] s = 2'd0;
  always @(posedge FPGA_CLK1_50) begin
    if (!KEY[0]) r <= 6'd0;
    else if (SW[0]) begin
      if (SW[1]) r <= {SW[3:2], SW[3:2], SW[3:2]};
      else r <= r + 6'd1;
    end
    if (!KEY[1]) s <= 2'd0;
    else if (SW[2]) s <= s + {1'b0, r[0]} + 2'd1;
  end
  assign LED = {s, r};
endmodule

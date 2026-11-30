// Wide functions: an 8:1 mux (11 inputs), parity of 10 bits, a 12-bit
// compare and a 7-input majority, registered, from the switches, keys and
// an LFSR.
module wide_lut(input FPGA_CLK1_50, input [1:0] KEY, input [3:0] SW, output [7:0] LED);
  reg [15:0] l = 16'hace1;
  reg [7:0] q = 8'd0;
  wire [7:0] d = l[7:0] ^ {SW, SW};
  wire [2:0] sel = {KEY[0], l[9], SW[3]};
  wire m7 = (l[0] + l[3] + l[5] + l[8] + l[11] + SW[0] + KEY[1]) > 3;
  always @(posedge FPGA_CLK1_50) begin
    l <= {l[14:0], l[15] ^ l[13] ^ l[12] ^ l[10]};
    q[0] <= d[sel];
    q[1] <= ^{l[9:2], SW[1:0]};
    q[2] <= {l[15:10], SW, KEY} > {l[5:0], l[11:6]};
    q[3] <= m7;
    q[4] <= (l[3:0] == SW) ? l[4] : (KEY[1] ? l[5] : ~l[6]);
    q[7:5] <= l[15:13] + {KEY, SW[2]};
  end
  assign LED = q;
endmodule

// RTL memories for m10k_unit.sh: the three shapes the G1b mapping handles.
// dc:   written on wclk, read on rclk (snap.sv's snapshot RAM, ram_dc)
// tdp:  one read/write port with new-data read, one read port (the tier-1
//       display buffer, ram_tdp with we_b = 0)
// tdp2: both ports read and write (ram_tdp synthesized alone)
module dc #(parameter W=384, AW=10) (input wclk, input we, input [AW-1:0] wa, input [W-1:0] wd,
                                      input rclk, input [AW-1:0] ra, output reg [W-1:0] q);
  reg [W-1:0] mem [0:(1<<AW)-1];
  always @(posedge wclk) if (we) mem[wa] <= wd;
  always @(posedge rclk) q <= mem[ra];
endmodule
module tdp #(parameter W=64, AW=10) (input clk, input [AW-1:0] addr_a, input we_a, input [W-1:0] wd_a,
                                      output reg [W-1:0] q_a, input [AW-1:0] addr_b, output reg [W-1:0] q_b);
  reg [W-1:0] mem [0:(1<<AW)-1];
  reg [W-1:0] ra, rb;
  always @(posedge clk) begin if (we_a) begin mem[addr_a] <= wd_a; ra <= wd_a; end else ra <= mem[addr_a]; end
  always @(posedge clk) rb <= mem[addr_b];
  always @(posedge clk) begin q_a <= ra; q_b <= rb; end
endmodule
module tdp2 #(parameter W=40, AW=10) (input clk, input [AW-1:0] addr_a, input we_a, input [W-1:0] wd_a,
                                       output reg [W-1:0] q_a, input [AW-1:0] addr_b, input we_b,
                                       input [W-1:0] wd_b, output reg [W-1:0] q_b);
  reg [W-1:0] mem [0:(1<<AW)-1];
  always @(posedge clk) begin if (we_a) begin mem[addr_a] <= wd_a; q_a <= wd_a; end else q_a <= mem[addr_a]; end
  always @(posedge clk) begin if (we_b) begin mem[addr_b] <= wd_b; q_b <= wd_b; end else q_b <= mem[addr_b]; end
endmodule

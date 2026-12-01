// D2-D4 test design (docs/tiles.md 6): two different repeated modules for
// tile fitting and stamping.
//   - pe   (x4, chained): a 256 x 16 delay line in block RAM (M10K) and a
//          signed 18 x 18 multiply-accumulate (DSP); pe k+1 reads pe k's
//          delayed sample, all four read one broadcast coefficient;
//   - mix  (x3): LAB-only scrambler of a pe accumulator.
// Top ports go through I/O pads, the clock through a clock buffer. The
// block RAM read latches power up unknown (docs/m10k.md 7), so the LEDs take
// data only from the fourth cycle on.
module pe (
  input  logic               clk,
  input  logic               en,
  input  logic signed [17:0] coef,
  input  logic        [15:0] din,
  output logic        [15:0] dout = 0,
  output logic        [31:0] acc = 0
);
  logic [15:0] mem [0:255];
  initial for (int i = 0; i < 256; i++) mem[i] = 16'(i * 3);
  logic [7:0] wa = 0;
  logic [15:0] rd = 0;
  logic signed [35:0] p = 0;
  always_ff @(posedge clk) begin
    wa <= wa + 8'd1;
    mem[wa] <= din;
    rd <= mem[wa - 8'd37];
    dout <= rd ^ {rd[7:0], rd[15:8]};
    p <= $signed({{2{rd[15]}}, rd}) * coef;
    if (en) acc <= acc + p[33:2];
  end
endmodule

module mix (
  input  logic        clk,
  input  logic [31:0] din,
  output logic [15:0] q = 0
);
  logic [31:0] s = 32'h1;
  always_ff @(posedge clk) begin
    s <= {s[30:0], s[31] ^ s[21] ^ s[1] ^ s[0]} ^ din;
    q <= s[15:0] ^ s[31:16] ^ {s[7:0], s[23:16]};
  end
endmodule

module d2_tiles (input FPGA_CLK1_50, input [3:0] SW, input [1:0] KEY, output [7:0] LED);
  wire clk = FPGA_CLK1_50;
  logic [19:0] lfsr = 20'h1;
  always_ff @(posedge clk) lfsr <= {lfsr[18:0], lfsr[19] ^ lfsr[16] ^ SW[0]};
  logic signed [17:0] coef = 18'sd3;
  always_ff @(posedge clk) if (KEY[1]) coef <= {SW, lfsr[13:0]};
  wire en = ~KEY[0];

  logic [15:0] d [0:4];
  logic [31:0] acc [0:3];
  assign d[0] = lfsr[15:0];
  for (genvar k = 0; k < 4; k++) begin : g_pe
    pe u_pe (.clk(clk), .en(en), .coef(coef), .din(d[k]), .dout(d[k + 1]), .acc(acc[k]));
  end
  logic [15:0] q [0:2];
  for (genvar k = 0; k < 3; k++) begin : g_mix
    mix u_mix (.clk(clk), .din(acc[k] ^ {d[4], d[k + 1]}), .q(q[k]));
  end

  logic [1:0] warm = 0;
  always_ff @(posedge clk) if (warm != 2'd3) warm <= warm + 2'd1;
  logic [7:0] led = 0;
  always_ff @(posedge clk)
    if (warm == 2'd3)
      led <= q[0][7:0] ^ q[1][15:8] ^ q[2][7:0] ^ acc[3][7:0] ^ acc[3][31:24] ^ d[4][15:8];
  assign LED = led;
endmodule

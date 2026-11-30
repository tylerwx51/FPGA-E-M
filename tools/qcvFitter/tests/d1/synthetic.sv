// D1 generality test (docs/modules.md): two different repeated modules, one of
// them with two parameter sets, with a memory and a multiplier, plus cases the
// hierarchical mode must handle at instance ports:
//   - mac #(W) : registered multiply-accumulate (DSP), an inverted output port
//                and a register directly on an input port; W = 16 (3 instances)
//                and W = 12 (2 instances);
//   - dly      : a 256 x 16 delay line in block RAM (M10K) with a counter;
//                4 instances, one with an input tied to a constant and one
//                with an input left unconnected and an output left open;
//   - sync2    : a two-flop synchroniser, repeated but below the size
//                threshold, so it is flattened into its parent.
// Top ports go through I/O pads; the clock through a clock buffer.
module sync2 (input logic clk, input logic d, output logic q);
  logic m;
  always_ff @(posedge clk) begin
    m <= d;
    q <= m;
  end
endmodule

module mac #(parameter int W = 16) (
  input  logic             clk,
  input  logic             clr,
  input  logic [W-1:0]     a,
  input  logic [W-1:0]     b,
  output logic [2*W+3:0]   acc,
  output logic             acc_n_msb   // inverter right at the port
);
  logic [W-1:0] ar, br;                 // registers right on input ports
  logic [2*W-1:0] p;
  always_ff @(posedge clk) begin
    ar <= a;
    br <= b;
    p  <= ar * br;
    if (clr) acc <= '0;
    else     acc <= acc + {{4{1'b0}}, p};
  end
  assign acc_n_msb = ~acc[2*W+3];
endmodule

module dly (
  input  logic        clk,
  input  logic        en,
  input  logic [15:0] d,
  input  logic [7:0]  ofs,
  output logic [15:0] q,
  output logic [7:0]  wa_out
);
  logic [15:0] mem [0:255];
  logic [7:0]  wa;
  logic        s;
  sync2 u_s (.clk(clk), .d(en), .q(s));
  always_ff @(posedge clk) begin
    if (s) begin
      mem[wa] <= d;
      wa <= wa + 8'd1;
    end
    q <= mem[wa - ofs];
  end
  assign wa_out = wa;
endmodule

module d1_top (
  input  logic        clk,
  input  logic        clr,
  input  logic        en,
  input  logic [15:0] x,
  input  logic [15:0] y,
  output logic [15:0] o,
  output logic [3:0]  flags
);
  logic [35:0] acc16 [0:2];
  logic [27:0] acc12 [0:1];
  logic [2:0]  n16;
  logic [1:0]  n12;
  logic [15:0] dq [0:3];
  logic [7:0]  wa [0:3];
  logic        en_s;

  sync2 u_en (.clk(clk), .d(en), .q(en_s));

  // three W=16 MACs in a chain
  mac #(.W(16)) u_m16_0 (.clk, .clr, .a(x),             .b(y),             .acc(acc16[0]), .acc_n_msb(n16[0]));
  mac #(.W(16)) u_m16_1 (.clk, .clr, .a(acc16[0][15:0]), .b(y ^ x),         .acc(acc16[1]), .acc_n_msb(n16[1]));
  mac #(.W(16)) u_m16_2 (.clk, .clr, .a(acc16[1][31:16]), .b(acc16[0][31:16]), .acc(acc16[2]), .acc_n_msb(n16[2]));
  // two W=12 MACs
  mac #(.W(12)) u_m12_0 (.clk, .clr, .a(x[11:0]),       .b(y[15:4]),       .acc(acc12[0]), .acc_n_msb(n12[0]));
  mac #(.W(12)) u_m12_1 (.clk, .clr, .a(acc12[0][11:0]), .b(x[15:4]),      .acc(acc12[1]), .acc_n_msb(n12[1]));

  // four delay lines; u_d2 has a constant offset, u_d3 an open offset input and an open wa_out
  dly u_d0 (.clk, .en(en_s), .d(acc16[2][15:0]), .ofs(x[7:0]),  .q(dq[0]), .wa_out(wa[0]));
  dly u_d1 (.clk, .en(en_s), .d(dq[0]),           .ofs(y[7:0]),  .q(dq[1]), .wa_out(wa[1]));
  dly u_d2 (.clk, .en(en_s), .d(dq[1] ^ acc12[1][15:0]), .ofs(8'd37), .q(dq[2]), .wa_out(wa[2]));
  dly u_d3 (.clk, .en(1'b1), .d(dq[2]),           .ofs(),        .q(dq[3]), .wa_out());
  assign wa[3] = '0;

  always_ff @(posedge clk) begin
    o     <= dq[3] ^ acc16[2][35:20] ^ {acc12[1][27:16], 4'b0} ^ {wa[0], wa[1] ^ wa[2]};
    flags <= {n16[2] ^ n16[1], n16[0], n12[1], n12[0]};
  end
endmodule

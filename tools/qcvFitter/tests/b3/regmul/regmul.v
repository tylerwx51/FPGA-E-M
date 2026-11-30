// B3 simulation design: registered multipliers in the forms the DSP block
// absorbs (operand and product registers with a clock enable, a pair sharing
// an operand, a 27x27 with a zero-extended operand, a 9x9) and forms it does
// not (a product register with a synchronous reset, operands used elsewhere,
// a purely combinational product with an inverted operand).
module regmul (
  input clk, input ce, input rst,
  input signed [17:0] a, b, c,
  input [15:0] u, input signed [19:0] v,
  input signed [8:0] s9, t9,
  output reg signed [35:0] p0, p1,
  output reg signed [36:0] p2,
  output signed [35:0] q,
  output reg signed [35:0] p3,
  output reg signed [17:0] p9
);
  reg signed [17:0] ar, br, cr;
  reg [15:0] ur;
  reg signed [19:0] vr;
  always @(posedge clk)
    if (ce) begin
      ar <= a; br <= b; cr <= c; ur <= u; vr <= v;
      p0 <= ar * br;                    // pair sharing ar
      p1 <= ar * cr;
      p2 <= vr * $signed({1'b0, ur});   // 20 x 17: a 27x27
    end
  assign q = a * $signed(~c);           // combinational, inverted operand
  always @(posedge clk)
    if (rst) p3 <= 0; else p3 <= br * cr; // product register with a reset: stays in ALMs
  always @(posedge clk) p9 <= s9 * t9;  // 9x9, product register without enable
endmodule

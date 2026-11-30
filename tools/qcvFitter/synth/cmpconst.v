// Compare against a constant, as logic instead of a carry chain.
//
// alumacc turns every $lt/$le/$gt/$ge into a subtracting $alu, i.e. one
// MISTRAL_ALUT_ARITH per bit. When one side is a constant (the saturation
// limits in fdtd_engine: `r > 26'sd524287`, `v < OP_MIN_W`, ...) the compare
// is a chain of AND/OR terms that abc9 packs into about one LUT6 per five
// bits. cmp2lut.v already does this up to 6 bits; this map takes the wider
// ones (it declines anything cmp2lut would take, and anything without a
// fully constant side).
//
// Method: extend both sides to W bits as the cell's signedness says, flip the
// sign bit when signed (offset binary, so the compare becomes unsigned), then
//   t[0] = base (1 for <=, 0 for <),  t[i+1] = C[i] ? ~X[i] | t[i] : ~X[i] & t[i]
// t[W] is X < C (base 0) or X <= C (base 1). > and >= are the complements.
(* techmap_celltype = "$lt $le $gt $ge" *)
module _qcv_cmpconst (A, B, Y);
    parameter A_SIGNED = 0;
    parameter B_SIGNED = 0;
    parameter A_WIDTH = 1;
    parameter B_WIDTH = 1;
    parameter Y_WIDTH = 1;
    parameter _TECHMAP_CELLTYPE_ = "";
    parameter _TECHMAP_CONSTMSK_A_ = 0;
    parameter _TECHMAP_CONSTVAL_A_ = 0;
    parameter _TECHMAP_CONSTMSK_B_ = 0;
    parameter _TECHMAP_CONSTVAL_B_ = 0;

    input  [A_WIDTH-1:0] A;
    input  [B_WIDTH-1:0] B;
    output [Y_WIDTH-1:0] Y;

    localparam SIGNED = A_SIGNED && B_SIGNED;
    localparam W = A_WIDTH > B_WIDTH ? A_WIDTH : B_WIDTH;
    localparam B_CONST = &_TECHMAP_CONSTMSK_B_;
    localparam A_CONST = &_TECHMAP_CONSTMSK_A_;
    // variable side on the left: X op C; a constant A mirrors the operator
    localparam SWAP = !B_CONST;
    localparam VW = SWAP ? B_WIDTH : A_WIDTH;
    localparam CW = SWAP ? A_WIDTH : B_WIDTH;
    localparam [W-1:0] CV = SWAP ? _TECHMAP_CONSTVAL_A_ : _TECHMAP_CONSTVAL_B_;
    localparam IS_LT = _TECHMAP_CELLTYPE_ == "$lt";
    localparam IS_LE = _TECHMAP_CELLTYPE_ == "$le";
    localparam IS_GT = _TECHMAP_CELLTYPE_ == "$gt";
    localparam IS_GE = _TECHMAP_CELLTYPE_ == "$ge";
    // operator after mirroring: C < X is X > C, C <= X is X >= C
    localparam OP_LT = SWAP ? IS_GT : IS_LT;
    localparam OP_LE = SWAP ? IS_GE : IS_LE;
    localparam OP_GT = SWAP ? IS_LT : IS_GT;
    localparam BASE = OP_LE || OP_GT;         // chain computes X <= C
    localparam INV  = !(OP_LT || OP_LE);      // > and >= are complements

    wire _TECHMAP_FAIL_ = (!B_CONST && !A_CONST) || W <= 6;

    wire [VW-1:0] V = SWAP ? B : A;
    wire [W-1:0] X, C;
    wire [W:0] t;
    assign t[0] = BASE;
    genvar i;
    generate
        for (i = 0; i < W; i = i + 1) begin : g
            wire xb, cb;
            if (i < VW) assign xb = V[i];
            else        assign xb = SIGNED ? V[VW-1] : 1'b0;
            if (i < CW) assign cb = CV[i];
            else        assign cb = SIGNED ? CV[CW-1] : 1'b0;
            if (SIGNED && i == W - 1) begin
                assign X[i] = ~xb;
                assign C[i] = ~cb;
            end else begin
                assign X[i] = xb;
                assign C[i] = cb;
            end
            assign t[i+1] = C[i] ? (~X[i] | t[i]) : (~X[i] & t[i]);
        end
    endgenerate
    assign Y[0] = INV ? ~t[W] : t[W];
    generate if (Y_WIDTH > 1) assign Y[Y_WIDTH-1:1] = 0; endgenerate
endmodule

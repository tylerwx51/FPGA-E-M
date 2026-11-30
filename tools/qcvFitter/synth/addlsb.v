// Drop the low bits of an adder where one operand is constant zero.
//
// A + B or A - B with B[k-1:0] == 0 has Y[k-1:0] = A[k-1:0] and no carry or
// borrow out of those bits, so only Y[W-1:k] needs a carry chain. Neither
// wreduce nor alumacc trims low bits, so an expression such as
// (hx <<< 17) - (d <<< 16) in fdtd_engine otherwise spends 16 adder cells
// copying zeros. For $add the zero operand may be either side.
(* techmap_celltype = "$add $sub" *)
module _qcv_addlsb (A, B, Y);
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
    localparam SUB = _TECHMAP_CELLTYPE_ == "$sub";

    // number of constant-zero low bits, stopping before the top bit of the
    // operand and of Y (an all-zero operand is left to opt_expr)
    function integer zlsb;
        input integer w;
        input [1023:0] msk, val;
        integer i, n, run;
        begin
            n = 0; run = 1;
            for (i = 0; i < w - 1 && i < Y_WIDTH - 1; i = i + 1)
                if (run && msk[i] && !val[i]) n = i + 1; else run = 0;
            zlsb = n;
        end
    endfunction

    localparam KB = zlsb(B_WIDTH, _TECHMAP_CONSTMSK_B_, _TECHMAP_CONSTVAL_B_);
    localparam KA = SUB ? 0 : zlsb(A_WIDTH, _TECHMAP_CONSTMSK_A_, _TECHMAP_CONSTVAL_A_);
    localparam SWAP = KA > KB;                // A has the zeros: P = B, Q = A
    localparam K = SWAP ? KA : KB;
    wire _TECHMAP_FAIL_ = K == 0 || A_WIDTH + B_WIDTH > 1024;

    // both operands extended to Y_WIDTH as the cell's signedness says
    wire [Y_WIDTH-1:0] AE, BE;
    genvar i;
    generate
        for (i = 0; i < Y_WIDTH; i = i + 1) begin : g
            if (i < A_WIDTH) assign AE[i] = A[i];
            else             assign AE[i] = SIGNED ? A[A_WIDTH-1] : 1'b0;
            if (i < B_WIDTH) assign BE[i] = B[i];
            else             assign BE[i] = SIGNED ? B[B_WIDTH-1] : 1'b0;
        end
    endgenerate

    wire [Y_WIDTH-1:0] P = SWAP ? BE : AE;    // operand that keeps its low bits
    wire [Y_WIDTH-1:0] Q = SWAP ? AE : BE;    // operand with K zero low bits
    generate
        if (K == 0) begin
            // declined (_TECHMAP_FAIL_); keeps elaboration free of [-1:0] ranges
        end else if (SUB) begin
            \$sub #(.A_SIGNED(0), .B_SIGNED(0), .A_WIDTH(Y_WIDTH-K), .B_WIDTH(Y_WIDTH-K), .Y_WIDTH(Y_WIDTH-K))
                _TECHMAP_REPLACE_ (.A(P[Y_WIDTH-1:K]), .B(Q[Y_WIDTH-1:K]), .Y(Y[Y_WIDTH-1:K]));
        end else begin
            \$add #(.A_SIGNED(0), .B_SIGNED(0), .A_WIDTH(Y_WIDTH-K), .B_WIDTH(Y_WIDTH-K), .Y_WIDTH(Y_WIDTH-K))
                _TECHMAP_REPLACE_ (.A(P[Y_WIDTH-1:K]), .B(Q[Y_WIDTH-1:K]), .Y(Y[Y_WIDTH-1:K]));
        end
        if (K > 0) assign Y[K-1:0] = P[K-1:0];
    endgenerate
endmodule

// qcv (A1): every $add / $sub becomes one $alu, i.e. one carry chain.
//
// Yosys's alumacc merges sums of three or more operands into a $macc, which
// maccmap builds as a carry-save tree: every 3:2 layer is two LUTs per bit
// (XOR3 and majority) before the final carry chain. On an ALM the chain is one
// half per bit, so a binary adder tree is cheaper: 3 halves per bit for four
// operands against 4 LUTs + 1 half (docs/area.md). flow.sh marks the trees with
// at least three variable operands (qcv_sumtree in synth/qcv_area.cc), maps
// their cells with this file, then runs alumacc for the rest. The $alu below is
// exactly what alumacc builds for a lone $add / $sub.

(* techmap_celltype = "$add" *)
module _qcv_add_alu (A, B, Y);
	parameter A_SIGNED = 0;
	parameter B_SIGNED = 0;
	parameter A_WIDTH = 1;
	parameter B_WIDTH = 1;
	parameter Y_WIDTH = 1;
	input [A_WIDTH-1:0] A;
	input [B_WIDTH-1:0] B;
	output [Y_WIDTH-1:0] Y;
	wire [Y_WIDTH-1:0] X, CO;
	\$alu #(.A_SIGNED(A_SIGNED), .B_SIGNED(B_SIGNED), .A_WIDTH(A_WIDTH), .B_WIDTH(B_WIDTH), .Y_WIDTH(Y_WIDTH))
		_TECHMAP_REPLACE_ (.A(A), .B(B), .CI(1'b0), .BI(1'b0), .X(X), .Y(Y), .CO(CO));
endmodule

(* techmap_celltype = "$sub" *)
module _qcv_sub_alu (A, B, Y);
	parameter A_SIGNED = 0;
	parameter B_SIGNED = 0;
	parameter A_WIDTH = 1;
	parameter B_WIDTH = 1;
	parameter Y_WIDTH = 1;
	input [A_WIDTH-1:0] A;
	input [B_WIDTH-1:0] B;
	output [Y_WIDTH-1:0] Y;
	wire [Y_WIDTH-1:0] X, CO;
	\$alu #(.A_SIGNED(A_SIGNED), .B_SIGNED(B_SIGNED), .A_WIDTH(A_WIDTH), .B_WIDTH(B_WIDTH), .Y_WIDTH(Y_WIDTH))
		_TECHMAP_REPLACE_ (.A(A), .B(B), .CI(1'b1), .BI(1'b1), .X(X), .Y(Y), .CO(CO));
endmodule

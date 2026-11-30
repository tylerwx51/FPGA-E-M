// memory_libmap cells from m10k_qcv.txt -> QCV_M10K (see m10k_qcv_sim.v for
// what the cell means). libmap gives a 13-bit address in units of one bit;
// a port of width 2^k-ish (1 2 5 10 20 40 -> k = 0..5) uses ADDR[12:k].

module \$__QCV_M10K_SDP_ (...);
	parameter OPTION_SAME_CLOCK = 1;
	parameter PORT_W_WIDTH = 10;
	parameter PORT_R_WIDTH = 10;
	localparam KW = PORT_W_WIDTH == 1 ? 0 : PORT_W_WIDTH == 2 ? 1 : PORT_W_WIDTH == 5 ? 2 :
	                PORT_W_WIDTH == 10 ? 3 : PORT_W_WIDTH == 20 ? 4 : 5;
	localparam KR = PORT_R_WIDTH == 1 ? 0 : PORT_R_WIDTH == 2 ? 1 : PORT_R_WIDTH == 5 ? 2 :
	                PORT_R_WIDTH == 10 ? 3 : PORT_R_WIDTH == 20 ? 4 : 5;

	input CLK_C;          // the shared clock when OPTION_SAME_CLOCK = 1
	input PORT_W_CLK;
	input [12:0] PORT_W_ADDR;
	input [PORT_W_WIDTH-1:0] PORT_W_WR_DATA;
	input PORT_W_WR_EN;
	input PORT_R_CLK;
	input [12:0] PORT_R_ADDR;
	input PORT_R_RD_EN;
	output [PORT_R_WIDTH-1:0] PORT_R_RD_DATA;

	QCV_M10K #(
		.TDP(0), .SAME_CLOCK(OPTION_SAME_CLOCK),
		.A_WIDTH(PORT_W_WIDTH), .A_ABITS(13 - KW),
		.B_WIDTH(PORT_R_WIDTH), .B_ABITS(13 - KR)
	) _TECHMAP_REPLACE_ (
		.CLKA(OPTION_SAME_CLOCK ? CLK_C : PORT_W_CLK), .A_ADDR(PORT_W_ADDR[12:KW]), .A_DIN(PORT_W_WR_DATA),
		.A_WE(PORT_W_WR_EN), .A_RE(1'b0), .A_DOUT(),
		.CLKB(OPTION_SAME_CLOCK ? CLK_C : PORT_R_CLK), .B_ADDR(PORT_R_ADDR[12:KR]), .B_DIN({PORT_R_WIDTH{1'b0}}),
		.B_WE(1'b0), .B_RE(PORT_R_RD_EN), .B_DOUT(PORT_R_RD_DATA)
	);
endmodule

module \$__QCV_M10K_TDP_ (...);
	parameter OPTION_SAME_CLOCK = 1;
	parameter PORT_A_WIDTH = 10;
	parameter PORT_B_WIDTH = 10;
	localparam KA = PORT_A_WIDTH == 1 ? 0 : PORT_A_WIDTH == 2 ? 1 : PORT_A_WIDTH == 5 ? 2 :
	                PORT_A_WIDTH == 10 ? 3 : 4;
	localparam KB = PORT_B_WIDTH == 1 ? 0 : PORT_B_WIDTH == 2 ? 1 : PORT_B_WIDTH == 5 ? 2 :
	                PORT_B_WIDTH == 10 ? 3 : 4;

	input CLK_C;          // the shared clock when OPTION_SAME_CLOCK = 1
	input PORT_A_CLK;
	input [12:0] PORT_A_ADDR;
	input [PORT_A_WIDTH-1:0] PORT_A_WR_DATA;
	input PORT_A_WR_EN;
	input PORT_A_RD_EN;
	output [PORT_A_WIDTH-1:0] PORT_A_RD_DATA;
	input PORT_B_CLK;
	input [12:0] PORT_B_ADDR;
	input [PORT_B_WIDTH-1:0] PORT_B_WR_DATA;
	input PORT_B_WR_EN;
	input PORT_B_RD_EN;
	output [PORT_B_WIDTH-1:0] PORT_B_RD_DATA;

	QCV_M10K #(
		.TDP(1), .SAME_CLOCK(OPTION_SAME_CLOCK),
		.A_WIDTH(PORT_A_WIDTH), .A_ABITS(13 - KA),
		.B_WIDTH(PORT_B_WIDTH), .B_ABITS(13 - KB)
	) _TECHMAP_REPLACE_ (
		.CLKA(OPTION_SAME_CLOCK ? CLK_C : PORT_A_CLK), .A_ADDR(PORT_A_ADDR[12:KA]), .A_DIN(PORT_A_WR_DATA),
		.A_WE(PORT_A_WR_EN), .A_RE(PORT_A_RD_EN), .A_DOUT(PORT_A_RD_DATA),
		.CLKB(OPTION_SAME_CLOCK ? CLK_C : PORT_B_CLK), .B_ADDR(PORT_B_ADDR[12:KB]), .B_DIN(PORT_B_WR_DATA),
		.B_WE(PORT_B_WR_EN), .B_RE(PORT_B_RD_EN), .B_DOUT(PORT_B_RD_DATA)
	);
endmodule

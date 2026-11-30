// memory_libmap cells from m10k_qcv.txt -> QCV_M10K, the fitter's M10K cell
// (definition and simulation model: src/blocks/m10k/qcv_m10k_sim.v; the
// mapping and its evidence: docs/m10k.md section 5.4). libmap gives a 12-bit
// address in units of 2 bits (the narrowest width); a port of width
// 2 5 10 20 40 (k = 0..4) uses ADDR[11:k].
//
// Every input is driven, constants included: an unconnected input reads 1 on
// the block and in 4-state simulators, but 0 in Verilator.
// Write enables are passed through: libmap's WR_EN is active high and so is
// QCV_M10K's A_WE with WE_INV = 0, in every width (unlike MISTRAL_M10K).

module \$__QCV_M10K_SDP_ (...);
	parameter OPTION_SAME_CLOCK = 1;
	parameter WIDTH = 10;  // both ports ("widths ... global")
	localparam W = WIDTH;
	localparam K = W == 2 ? 0 : W == 5 ? 1 : W == 10 ? 2 : W == 20 ? 3 : 4;

	input CLK_C;          // the shared clock when OPTION_SAME_CLOCK = 1
	input PORT_W_CLK;
	input [11:0] PORT_W_ADDR;
	input [W-1:0] PORT_W_WR_DATA;
	input PORT_W_WR_EN;
	input PORT_R_CLK;
	input [11:0] PORT_R_ADDR;
	input PORT_R_RD_EN;
	output [W-1:0] PORT_R_RD_DATA;

	// One clock: read on clock line 0, old data on a collision (libmap's
	// "wrtrans all old"). Two clocks: the read port on clock line 1, and a
	// collision is undefined (Quartus: "Don't care", the same block setting).
	QCV_M10K #(
		.MODE("SDP"), .DBITS(W), .ABITS(12 - K), .OUTREG(0), .WE_INV(0), .CE_INV(0),
		.RDCLK(OPTION_SAME_CLOCK ? 0 : 1), .RDW(OPTION_SAME_CLOCK ? "OLD" : "DONTCARE")
	) _TECHMAP_REPLACE_ (
		.CLK0(OPTION_SAME_CLOCK ? CLK_C : PORT_W_CLK), .CLK1(OPTION_SAME_CLOCK ? 1'b1 : PORT_R_CLK), .CE(1'b1),
		.A_ADDR(PORT_W_ADDR[11:K]), .A_DATA(PORT_W_WR_DATA), .A_WE(PORT_W_WR_EN), .A_RE(1'b1), .A_RDATA(),
		.B_ADDR(PORT_R_ADDR[11:K]), .B_DATA(PORT_R_RD_DATA), .B_RE(PORT_R_RD_EN), .B_WE(1'b0), .B_WDATA({W{1'b0}})
	);
endmodule

module \$__QCV_M10K_TDP_ (...);
	parameter WIDTH = 10;  // both ports ("widths ... global")
	localparam W = WIDTH;
	localparam K = W == 2 ? 0 : W == 5 ? 1 : W == 10 ? 2 : 3;

	input CLK_C;          // one clock for both ports
	input PORT_A_CLK;     // libmap connects these to the same clock; unused
	input PORT_B_CLK;
	input [11:0] PORT_A_ADDR;
	input [W-1:0] PORT_A_WR_DATA;
	input PORT_A_WR_EN;
	input PORT_A_RD_EN;
	output [W-1:0] PORT_A_RD_DATA;
	input [11:0] PORT_B_ADDR;
	input [W-1:0] PORT_B_WR_DATA;
	input PORT_B_WR_EN;
	input PORT_B_RD_EN;
	output [W-1:0] PORT_B_RD_DATA;

	// Same port: new data (libmap "rdwr new"); other port: old data ("wrtrans all old").
	QCV_M10K #(
		.MODE("TDP"), .DBITS(W), .ABITS(12 - K), .OUTREG(0), .WE_INV(0), .CE_INV(0), .RDCLK(0), .RDW("OLD")
	) _TECHMAP_REPLACE_ (
		.CLK0(CLK_C), .CLK1(1'b1), .CE(1'b1),
		.A_ADDR(PORT_A_ADDR[11:K]), .A_DATA(PORT_A_WR_DATA), .A_WE(PORT_A_WR_EN), .A_RE(PORT_A_RD_EN),
		.A_RDATA(PORT_A_RD_DATA),
		.B_ADDR(PORT_B_ADDR[11:K]), .B_DATA(PORT_B_RD_DATA), .B_RE(PORT_B_RD_EN), .B_WE(PORT_B_WR_EN),
		.B_WDATA(PORT_B_WR_DATA)
	);
endmodule

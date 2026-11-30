// QCV_M10K: one M10K block in any configuration the fitter encodes. This is
// the single definition of the cell (docs/m10k.md section 3): unfit decodes
// Quartus's blocks into it, the Yosys flow emits it (synth/m10k_qcv_map.v,
// for dual-clock and true-dual-port RAM), the assembler encodes it, and it is
// the simulation model for both (tests/b1/sim checks it against a behavioural
// RAM in every supported configuration, with iverilog and Verilator).
//
// MODE "SDP"  simple dual port: port A writes, port B reads.
//      "ROM"  no write port; port B reads (A_* unused).
//      "TDP"  true dual port: port A reads and writes (A_DATA in, A_RDATA
//             out), port B reads (B_DATA out) and, if B_WE, writes B_WDATA.
// Clocks: CLK0 clocks port A; port B is clocked by CLK0 (RDCLK 0) or CLK1
// (RDCLK 1, the block's second clock line; it may carry the same net).
// CE: clock enable of everything CLK0 clocks; CE_INV makes it active low.
// Write: when CE and (A_WE ^ WE_INV) (port A), and (B_WE ^ WE_INV) (port B,
// TDP). Read enables A_RE (TDP) and B_RE: when low the read data hold.
// Same-port read of the address being written returns the new data (TDP).
// RDW: a read on one port of the address the other port writes in the same
// cycle (same clock) returns the old data ("OLD") or X ("DONTCARE"); with two
// clocks the result is not defined (here: whatever the array holds when the
// read edge comes). Both TDP ports writing one address in one cycle: X.
// OUTREG: read data through the output register (one more cycle).
// An input left unconnected (z) reads 1, as an unrouted M10K input does (4-state
// simulators only: Verilator reads it as 0, so netlists drive every input).
// Read data and output registers start at 0.
//
// DBITS 1 (ROM only), 2, 5, 10, 20, 40 (not TDP); ABITS follows (13 .. 8).
// INIT: 2^ABITS words, word a at INIT[a*DBITS +: DBITS].
module QCV_M10K #(
    parameter MODE = "SDP",
    parameter DBITS = 20,
    parameter OUTREG = 0,
    parameter RDCLK = 0,
    parameter RDW = "OLD",
    parameter WE_INV = 0,
    parameter CE_INV = 0,
    parameter ABITS = DBITS == 40 ? 8 : DBITS == 20 ? 9 : DBITS == 10 ? 10 : DBITS == 5 ? 11 : DBITS == 2 ? 12 : 13,
    parameter [(2**ABITS)*DBITS-1:0] INIT = 0
) (
    input CLK0,
    input CLK1,
    input CE,
    input [ABITS-1:0] A_ADDR,
    input [DBITS-1:0] A_DATA,
    input A_WE,
    input A_RE,
    output [DBITS-1:0] A_RDATA,
    input [ABITS-1:0] B_ADDR,
    output [DBITS-1:0] B_DATA,
    input B_RE,
    input B_WE,
    input [DBITS-1:0] B_WDATA
);
    localparam TDP = MODE == "TDP";
    reg [(2**ABITS)*DBITS-1:0] mem = INIT;
    reg [DBITS-1:0] lat = 0, q = 0, alat = 0, aq = 0;

    // Unconnected (z) or x inputs read 1, as unrouted ones do.
    wire ce = (CE !== 1'b0) ^ (CE_INV != 0);
    wire re = B_RE !== 1'b0;
    wire are = A_RE !== 1'b0;
    wire we = (MODE == "SDP" || TDP) && ((A_WE !== 1'b0) ^ (WE_INV != 0));
    wire bwe = TDP && ((B_WE !== 1'b0) ^ (WE_INV != 0));
    wire [ABITS-1:0] wa, ra;
    wire [DBITS-1:0] wd, bwd;
    genvar k;
    generate
        for (k = 0; k < ABITS; k = k + 1) begin : abit
            assign wa[k] = A_ADDR[k] !== 1'b0;
            assign ra[k] = B_ADDR[k] !== 1'b0;
        end
        for (k = 0; k < DBITS; k = k + 1) begin : dbit
            assign wd[k] = A_DATA[k] !== 1'b0;
            assign bwd[k] = B_WDATA[k] !== 1'b0;
        end
    endgenerate

    assign B_DATA = OUTREG ? q : lat;
    assign A_RDATA = !TDP ? {DBITS{1'b0}} : OUTREG ? aq : alat;

    generate
        if (RDCLK == 0) begin : one_clock
            always @(posedge CLK0)
                if (ce) begin
                    if (OUTREG) begin
                        q <= lat;
                        aq <= alat;
                    end
                    if (TDP && are)
                        alat <= we ? wd : (RDW == "DONTCARE" && bwe && wa == ra) ? {DBITS{1'bx}} : mem[wa * DBITS +: DBITS];
                    if (re)
                        lat <= bwe ? bwd : (RDW == "DONTCARE" && we && wa == ra) ? {DBITS{1'bx}} : mem[ra * DBITS +: DBITS];
                    if (we && bwe && wa == ra)
                        mem[wa * DBITS +: DBITS] <= {DBITS{1'bx}};
                    else begin
                        if (we)
                            mem[wa * DBITS +: DBITS] <= wd;
                        if (bwe)
                            mem[ra * DBITS +: DBITS] <= bwd;
                    end
                end
        end else begin : two_clocks
            always @(posedge CLK0)
                if (ce) begin
                    if (OUTREG)
                        aq <= alat;
                    if (TDP && are)
                        alat <= we ? wd : mem[wa * DBITS +: DBITS];
                    if (we)
                        mem[wa * DBITS +: DBITS] <= wd;
                end
            always @(posedge CLK1) begin
                if (OUTREG)
                    q <= lat;
                if (re)
                    lat <= bwe ? bwd : mem[ra * DBITS +: DBITS];
                if (bwe)
                    mem[ra * DBITS +: DBITS] <= bwd;
            end
        end
    endgenerate
endmodule

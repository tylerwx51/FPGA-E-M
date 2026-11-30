// Simulation model of QCV_M10K, the M10K cell unfit writes where a block does
// more than Yosys's MISTRAL_M10K (docs/m10k.md section 3). It is the encoder's
// semantics: tests/b1/sim checks it against a behavioural RAM in every
// supported configuration, with iverilog and Verilator.
//
// Port A writes, port B reads. CLK0 clocks the write port; the read port is
// clocked by CLK0 (RDCLK 0) or CLK1 (RDCLK 1). CE is the clock enable of
// everything CLK0 clocks. A write happens when CE and (A_WE ^ WE_INV). When
// B_RE is low the read data hold. OUTREG puts the read data through the output
// register (one more cycle). RDW: a read of the address written in the same
// CLK0 cycle returns the old data ("OLD") or X ("DONTCARE"). An input left
// unconnected (z) reads 1, as an unrouted M10K input does. Read data and the
// output register start at 0.
//
// MODE "ROM": no write port (A_* unused). INIT: 2^ABITS words of DBITS bits,
// word a at INIT[a*DBITS +: DBITS]; ABITS follows from DBITS
// (40->8, 20->9, 10->10, 5->11, 2->12).
module QCV_M10K #(
    parameter MODE = "SDP",
    parameter DBITS = 20,
    parameter OUTREG = 0,
    parameter RDCLK = 0,
    parameter RDW = "OLD",
    parameter WE_INV = 0,
    parameter ABITS = DBITS == 40 ? 8 : DBITS == 20 ? 9 : DBITS == 10 ? 10 : DBITS == 5 ? 11 : 12,
    parameter [(2**ABITS)*DBITS-1:0] INIT = 0
) (
    input CLK0,
    input CLK1,
    input CE,
    input [ABITS-1:0] A_ADDR,
    input [DBITS-1:0] A_DATA,
    input A_WE,
    input [ABITS-1:0] B_ADDR,
    output [DBITS-1:0] B_DATA,
    input B_RE
);
    reg [(2**ABITS)*DBITS-1:0] mem = INIT;
    reg [DBITS-1:0] lat = 0, q = 0;

    // Unconnected (z) or x inputs read 1, as unrouted ones do.
    wire ce = CE !== 1'b0;
    wire re = B_RE !== 1'b0;
    wire we = (MODE == "SDP") && ((A_WE !== 1'b0) ^ (WE_INV != 0));
    wire [ABITS-1:0] wa, ra;
    wire [DBITS-1:0] wd;
    genvar k;
    generate
        for (k = 0; k < ABITS; k = k + 1) begin : abit
            assign wa[k] = A_ADDR[k] !== 1'b0;
            assign ra[k] = B_ADDR[k] !== 1'b0;
        end
        for (k = 0; k < DBITS; k = k + 1) begin : dbit
            assign wd[k] = A_DATA[k] !== 1'b0;
        end
    endgenerate

    assign B_DATA = OUTREG ? q : lat;

    generate
        if (RDCLK == 0) begin : one_clock
            always @(posedge CLK0)
                if (ce) begin
                    if (we)
                        mem[wa * DBITS +: DBITS] <= wd;
                    if (OUTREG)
                        q <= lat;
                    if (re)
                        lat <= (RDW == "DONTCARE" && we && wa == ra) ? {DBITS{1'bx}} : mem[ra * DBITS +: DBITS];
                end
        end else begin : two_clocks
            always @(posedge CLK0)
                if (ce && we)
                    mem[wa * DBITS +: DBITS] <= wd;
            always @(posedge CLK1) begin
                if (OUTREG)
                    q <= lat;
                if (re)
                    lat <= mem[ra * DBITS +: DBITS];
            end
        end
    endgenerate
endmodule

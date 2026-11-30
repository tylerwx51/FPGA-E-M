// QCV_M10K: one M10K block in a configuration MISTRAL_M10K cannot describe,
// made by flow.sh's memory_libmap step (m10k_qcv.txt, m10k_qcv_map.v).
// Simulation model, and the definition the fitter and assembler encode.
//
// Two ports, A and B, each with its own clock (CLKA, CLKB), address, write
// data, write enable, read enable and read data.
//   TDP=0  simple dual port: A only writes, B only reads (A_RE, B_WE are 0,
//          A_DOUT is unconnected). A_WIDTH, B_WIDTH in {1,2,5,10,20,40}.
//   TDP=1  true dual port: both ports read and write; widths up to 20.
// Width -> depth: 1:8192, 2:4096, 5:2048, 10:1024, 20:512, 40:256
// (A_ABITS / B_ABITS = 13, 12, 11, 10, 9, 8). Both ports see one array of
// bits: word w of a port of width W is bits [w*W +: W] (the two ports may have
// different widths; libmap gives them the same width for everything here).
// SAME_CLOCK=1 says CLKA and CLKB are the same net (informational; the cell
// works either way).
//
// Timing of each port, on its own clock's rising edge:
//   - write: if WE, mem[ADDR] <= DIN. WE is ACTIVE HIGH, in every width mode.
//     (Unlike MISTRAL_M10K, whose A1EN in the netlist is active low except in
//     256x40 mode; see "For the fitter" in gates/G1b/REPORT.md.)
//   - read: if RE, DOUT <= mem[ADDR], or DIN if the same port writes in the
//     same cycle (new data, flow-through). If !RE, DOUT holds. DOUT comes
//     straight from the block's read latch: one clock of latency, no output
//     register (Mistral x_OUTPUT_SEL = async).
//   - the other port, on the same clock, reads the old data of an address
//     being written. On different clocks the result of such a collision is
//     undefined (here: whichever edge the simulator orders first).
//   - both ports writing one address in one cycle: undefined.
// No initial contents (INIT is not used by any mapping yet; memories with an
// initial value keep going to MISTRAL_M10K). DOUT starts at 0 in simulation.
module QCV_M10K #(
    parameter integer TDP = 0,
    parameter integer SAME_CLOCK = 1,
    parameter integer A_WIDTH = 10,
    parameter integer A_ABITS = 10,
    parameter integer B_WIDTH = 10,
    parameter integer B_ABITS = 10
) (
    (* clkbuf_sink *) input CLKA,
    input [A_ABITS-1:0] A_ADDR,
    input [A_WIDTH-1:0] A_DIN,
    input A_WE,
    input A_RE,
    output reg [A_WIDTH-1:0] A_DOUT,
    (* clkbuf_sink *) input CLKB,
    input [B_ABITS-1:0] B_ADDR,
    input [B_WIDTH-1:0] B_DIN,
    input B_WE,
    input B_RE,
    output reg [B_WIDTH-1:0] B_DOUT
);
    reg [10239:0] mem = 10240'b0;
    initial begin A_DOUT = 0; B_DOUT = 0; end

    always @(posedge CLKA) begin
        if (A_WE) mem[A_ADDR * A_WIDTH +: A_WIDTH] <= A_DIN;
        if (A_RE) A_DOUT <= A_WE ? A_DIN : mem[A_ADDR * A_WIDTH +: A_WIDTH];
    end

    always @(posedge CLKB) begin
        if (B_WE) mem[B_ADDR * B_WIDTH +: B_WIDTH] <= B_DIN;
        if (B_RE) B_DOUT <= B_WE ? B_DIN : mem[B_ADDR * B_WIDTH +: B_WIDTH];
    end
endmodule

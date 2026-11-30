// B2: MISTRAL_MLAB with initial contents (docs/mlab.md section 3). Yosys's
// own model (intel_alm/common/mem_sim.v) has no INIT parameter; unfit writes
// INIT only when a decoded MLAB bit has non-zero contents, so the Yosys model
// still works for every netlist without it. Use this file instead of
// mem_sim.v's MISTRAL_MLAB (not both: same module name).
//
// One ALM half: 32 words x 1 bit. Write: on the rising edge of CLK1, when
// A1EN is high, mem[A1ADDR] <= A1DATA. Read: B1DATA = mem[B1ADDR], no clock
// (the read data change as soon as the address or the written word does).
module MISTRAL_MLAB #(
    parameter [31:0] INIT = 32'b0
) (
    input  [4:0] A1ADDR,
    input        A1DATA,
    input        A1EN,
    input        CLK1,
    input  [4:0] B1ADDR,
    output       B1DATA
);
    reg [31:0] mem = INIT;
    always @(posedge CLK1)
        if (A1EN) mem[A1ADDR] <= A1DATA;
    assign B1DATA = mem[B1ADDR];
endmodule

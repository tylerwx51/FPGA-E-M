// Shared pieces of the BRD self-test designs (docs/board.md). Each design
// runs its tests in windows of 2^WB cycles of its clock: state is reset at
// the window's start, results are folded into 32-bit signatures (MISR) from
// cycle 64 on, latched at the window's end, and compared with the first
// window's (nbad counts windows that differ). The host reads the latched
// signatures through a source/probe and compares them with the same RTL in
// simulation (board/rtlsim.sh).
module brd_misr (input logic clk, input logic clr, input logic en, input logic [31:0] d, output logic [31:0] q);
    always_ff @(posedge clk)
        if (clr) q <= 32'd0;
        else if (en) q <= {q[30:0], q[31] ^ q[21] ^ q[1] ^ q[0]} ^ d;
endmodule

module brd_lfsr #(parameter logic [31:0] SEED = 32'hACE12468, parameter logic [31:0] TAPS = 32'h80200003)
    (input logic clk, input logic start, output logic [31:0] q);
    initial q = SEED;
    always_ff @(posedge clk)
        if (start) q <= SEED;
        else q <= {q[30:0], ^(q & TAPS)};
endmodule

// Window control and result latching for NS signatures.
module brd_window #(parameter int WB = 10, parameter int NS = 3) (
    input  logic clk,
    input  logic [32*NS-1:0] sig,      // the running signatures
    output logic start, output logic fold,
    output logic [32*NS-1:0] res, output logic [15:0] nwin, output logic [15:0] nbad);
    logic [WB-1:0] t = 0;
    always_ff @(posedge clk) t <= t + 1'b1;
    assign start = (t == 0);
    assign fold = (t >= 64);
    initial begin res = 0; nwin = 0; nbad = 0; end
    always_ff @(posedge clk)
        if (&t) begin
            res <= sig;
            nwin <= nwin + 1'b1;
            if (nwin != 0 && sig != res) nbad <= nbad + 1'b1;
        end
endmodule

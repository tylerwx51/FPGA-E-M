// B2 function test (tests/b2/sim.sh): two 32 x 8 memories with separate read
// and write addresses. `mem` is read asynchronously; `mem2` is read through a
// register (Yosys maps it to an MLAB plus a register, which prepack puts in
// the memory ALMs). Written for Yosys's MLAB inference (no reset, no init).
module mlab_test (
    input  wire       clk,
    input  wire       we,
    input  wire [4:0] waddr,
    input  wire [7:0] wd,
    input  wire [4:0] raddr,
    input  wire [4:0] raddr2,
    output wire [7:0] q,
    output reg  [7:0] qr
);
    (* ramstyle = "MLAB" *) reg [7:0] mem [0:31];
    (* ramstyle = "MLAB" *) reg [7:0] mem2 [0:31];
    always @(posedge clk)
        if (we) begin
            mem[waddr]  <= wd;
            mem2[waddr] <= wd ^ 8'h5a;
        end
    assign q = mem[raddr];
    always @(posedge clk)
        qr <= mem2[raddr2];
endmodule

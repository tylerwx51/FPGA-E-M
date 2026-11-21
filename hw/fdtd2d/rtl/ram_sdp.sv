// Single-clock simple dual-port RAM (one write port, one read port),
// 2-cycle read latency. Used for the display buffer.
module ram_sdp #(
    parameter int W  = 10,
    parameter int AW = 16
) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] waddr,
    input  logic [W-1:0]  wd,
    input  logic [AW-1:0] raddr,
    output logic [W-1:0]  q
);
    (* ramstyle = "M10K", max_depth = 1024 *) logic [W-1:0] mem [0:(1<<AW)-1];

    logic [W-1:0] r;
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wd;
        r <= mem[raddr];
        q <= r;
    end
endmodule

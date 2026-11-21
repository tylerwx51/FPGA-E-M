// Initialised ROM with 2-cycle read latency (address reg + output reg).
module rom #(
    parameter int W    = 8,
    parameter int AW   = 8,
    parameter     INIT = ""
) (
    input  logic          clk,
    input  logic [AW-1:0] addr,
    output logic [W-1:0]  q
);
    (* ramstyle = "M10K" *) logic [W-1:0] mem [0:(1<<AW)-1];

    initial $readmemh(INIT, mem);

    logic [W-1:0] r;
    always_ff @(posedge clk) begin
        r <= mem[addr];
        q <= r;
    end
endmodule

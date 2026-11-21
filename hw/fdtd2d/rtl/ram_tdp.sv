// Single-clock true dual-port RAM with 2-cycle read latency.
//
// Follows the Quartus TDP inference template ("new data" on same-port
// read-during-write). The design never reads and writes the same address on
// different ports in the same cycle, so mixed-port behaviour doesn't matter.
//
// max_depth = 1024 keeps every block at 1K x 10: a 1024 x 1280 field is
// 128 blocks side by side, each supplying 10 bits of every word, so there is
// no block-select mux on the read path.
module ram_tdp #(
    parameter int W    = 20,
    parameter int AW   = 16,
    parameter     INIT = ""
) (
    input  logic          clk,
    input  logic [AW-1:0] addr_a,
    input  logic          we_a,
    input  logic [W-1:0]  wd_a,
    output logic [W-1:0]  q_a,
    input  logic [AW-1:0] addr_b,
    input  logic          we_b,
    input  logic [W-1:0]  wd_b,
    output logic [W-1:0]  q_b
);
    (* ramstyle = "M10K", max_depth = 1024 *) logic [W-1:0] mem [0:(1<<AW)-1];

    initial if (INIT != "") $readmemh(INIT, mem);

    logic [W-1:0] ra, rb;

    always_ff @(posedge clk) begin
        if (we_a) begin
            mem[addr_a] <= wd_a;
            ra <= wd_a;
        end else begin
            ra <= mem[addr_a];
        end
    end

    always_ff @(posedge clk) begin
        if (we_b) begin
            mem[addr_b] <= wd_b;
            rb <= wd_b;
        end else begin
            rb <= mem[addr_b];
        end
    end

    // Second register stage: absorbs the 32:1 block-select mux for timing.
    always_ff @(posedge clk) begin
        q_a <= ra;
        q_b <= rb;
    end
endmodule

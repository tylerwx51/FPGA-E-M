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

// Small table with one write port and an asynchronous read, meant for MLABs
// (32 x W fits one MLAB per 20 bits of width). fdtd_core keeps one copy per
// lane and lookup so every lane reads its own material entry each cycle.
/* verilator lint_off DECLFILENAME */
module lut_ram #(
    parameter int W  = 8,
    parameter int AW = 5
) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] waddr,
    input  logic [W-1:0]  wd,
    input  logic [AW-1:0] raddr,
    output logic [W-1:0]  q
);
    (* ramstyle = "MLAB, no_rw_check" *) logic [W-1:0] mem [0:(1<<AW)-1];
    always_ff @(posedge clk)
        if (we) mem[waddr] <= wd;
    assign q = mem[raddr];
endmodule

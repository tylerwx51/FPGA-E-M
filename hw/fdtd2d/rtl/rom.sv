// Initialised memories with 2-cycle read latency (address reg + output reg):
// rom (read only) and ram_sdp_init (adds a write port).
//
// INIT is a base path without extension. Verilator loads INIT.hex
// ($readmemh); Quartus is pointed at INIT.mif via ram_init_file, so a
// content-only change can be patched into an existing fit with
// `quartus_cdb --update_mif` + `quartus_asm` (the dev shell's quartus_sh
// wrapper does this automatically; see flake.nix).
module rom #(
    parameter int W    = 8,
    parameter int AW   = 8,
    parameter     INIT = ""
) (
    input  logic          clk,
    input  logic [AW-1:0] addr,
    output logic [W-1:0]  q
);
    localparam MIF = {INIT, ".mif"};
`ifdef VERILATOR
    logic [W-1:0] mem [0:(1<<AW)-1];
    initial $readmemh({INIT, ".hex"}, mem);
`else
    (* ramstyle = "M10K", ram_init_file = MIF *) logic [W-1:0] mem [0:(1<<AW)-1];
`endif

    logic [W-1:0] r;
    always_ff @(posedge clk) begin
        r <= mem[addr];
        q <= r;
    end
endmodule

// Initialised simple dual-port RAM (one write port, one read port), 2-cycle
// read latency. Same init-file handling as rom above, so a layout-only change
// still skips the fitter; the write port lets the host replace the contents
// at run time.
/* verilator lint_off DECLFILENAME */
module ram_sdp_init #(
    parameter int W    = 8,
    parameter int AW   = 8,
    parameter     INIT = ""
) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] waddr,
    input  logic [W-1:0]  wd,
    input  logic [AW-1:0] raddr,
    output logic [W-1:0]  q
);
    localparam MIF = {INIT, ".mif"};
`ifdef VERILATOR
    logic [W-1:0] mem [0:(1<<AW)-1];
    initial $readmemh({INIT, ".hex"}, mem);
`else
    (* ramstyle = "M10K, no_rw_check", ram_init_file = MIF *) logic [W-1:0] mem [0:(1<<AW)-1];
`endif

    logic [W-1:0] r;
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wd;
        r <= mem[raddr];
        q <= r;
    end
endmodule

// Uninitialised simple dual-port RAM, 2-cycle read latency (state the design
// writes before it reads, e.g. fdtd_srcgen's phase accumulators).
module ram_sdp #(
    parameter int W  = 8,
    parameter int AW = 8
) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] waddr,
    input  logic [W-1:0]  wd,
    input  logic [AW-1:0] raddr,
    output logic [W-1:0]  q
);
    (* ramstyle = "M10K, no_rw_check" *) logic [W-1:0] mem [0:(1<<AW)-1];

    logic [W-1:0] r;
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wd;
        r <= mem[raddr];
        q <= r;
    end
endmodule

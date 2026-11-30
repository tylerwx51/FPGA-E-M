// BRD step 3, M10K true dual port as fdtd2d's display buffer uses it
// (hw/fdtd2d/rtl/ram_tdp.sv of 464b3d3, W = 10, AW = 10: port A reads and
// writes, port B only reads; the flow's QCV_M10K TDP, row tdp, extrapolated).
// One clock. Phase 0: A writes pat(a) everywhere. Phase 1: A walks the
// addresses writing LFSR data where x[0] (same-port read-during-write: new
// data in the RTL), B reads A's address where x[1] (other port: old data) or
// an LFSR address. Phase 2: A walks reading, B reads LFSR addresses. Both read
// ports are folded into their own signature in phases 1 and 2.
// Window 2^13. Probe (112 bits): {16'hB006, nwin, nbad, sigA, sigB}
module brd_m10k_tdp (input FPGA_CLK1_50, input [3:0] SW, input [1:0] KEY, output [7:0] LED);
    wire clk = FPGA_CLK1_50;
    logic start, fold;
    logic [63:0] res;
    logic [31:0] sigA, sigB;
    logic [15:0] nwin, nbad;
    brd_window #(.WB(13), .NS(2)) u_win (.clk, .sig({sigA, sigB}), .start, .fold, .res, .nwin, .nbad);
    logic [31:0] x;
    brd_lfsr #(.SEED(32'h7DD0F00D), .TAPS(32'h80200003)) u_x (.clk, .start, .q(x));
    logic [11:0] pc = 0;
    always_ff @(posedge clk)
        if (start) pc <= 0; else if (pc[11:10] != 2'd3) pc <= pc + 1'b1;
    wire [1:0] ph = pc[11:10];
    wire [9:0] a = pc[9:0];
    wire [9:0] pa = a ^ {a[4:0], a[9:5]} ^ 10'h2A5;   // (brd_lib's functions are not visible across files in read_slang)
    logic [9:0] addr_a, addr_b, wd_a;
    logic we_a;
    always_comb begin
        addr_a = a; addr_b = x[13:4]; we_a = 1'b0; wd_a = pa;
        case (ph)
            2'd0: we_a = 1'b1;
            2'd1: begin we_a = x[0]; wd_a = x[31:22] ^ x[9:0]; if (x[1]) addr_b = a; end
            default: ;
        endcase
    end
    logic [9:0] q_a, q_b;
    ram_tdp #(.W(10), .AW(10)) u_disp (.clk, .addr_a, .we_a, .wd_a, .q_a, .addr_b, .we_b(1'b0), .wd_b('0), .q_b);
    // reads issued in phases 1 and 2 come out two cycles later
    logic [1:0] rv = 0;
    always_ff @(posedge clk) rv <= {rv[0], (ph == 2'd1) || (ph == 2'd2)};
    brd_misr u_ma (.clk, .clr(start), .en(fold & rv[1]), .d({22'd0, q_a}), .q(sigA));
    brd_misr u_mb (.clk, .clr(start), .en(fold & rv[1]), .d({22'd0, q_b}), .q(sigB));
    wire [31:0] all = sigA ^ sigB;
    assign LED = all[7:0] ^ all[15:8] ^ all[23:16] ^ all[31:24];
    altsource_probe #(.sld_auto_instance_index("YES"), .sld_instance_index(0), .instance_id("BRD"),
        .probe_width(112), .source_width(1), .source_initial_value("0"), .enable_metastability("NO")) u_status (
        .probe({16'hB006, nwin, nbad, res}), .source());
endmodule

// hw/fdtd2d/rtl/ram_tdp.sv as of 464b3d3 (copied; the INIT parameter left out).
module ram_tdp #(parameter int W = 20, parameter int AW = 16) (
    input  logic          clk,
    input  logic [AW-1:0] addr_a, input logic we_a, input logic [W-1:0] wd_a, output logic [W-1:0] q_a,
    input  logic [AW-1:0] addr_b, input logic we_b, input logic [W-1:0] wd_b, output logic [W-1:0] q_b);
    (* ramstyle = "M10K", max_depth = 1024 *) logic [W-1:0] mem [0:(1<<AW)-1];
`ifdef BRD_ZERO_INIT
    initial for (int i = 0; i < (1 << AW); i++) mem[i] = '0;
`endif
    logic [W-1:0] ra, rb;
    always_ff @(posedge clk) begin
        if (we_a) begin mem[addr_a] <= wd_a; ra <= wd_a; end
        else ra <= mem[addr_a];
    end
    always_ff @(posedge clk) begin
        if (we_b) begin mem[addr_b] <= wd_b; rb <= wd_b; end
        else rb <= mem[addr_b];
    end
    always_ff @(posedge clk) begin q_a <= ra; q_b <= rb; end
endmodule

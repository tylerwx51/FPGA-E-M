// BRD step 3, M10K single-clock simple dual port RAMs as Yosys maps them to
// MISTRAL_M10K (docs/m10k.md 5.4): 1024x10, 2048x5, 512x20, 512x20 with a
// read enable, 256x40 (row sdp40, extrapolated). Each has its own self-test
// and signature (brd_lib.sv, brd_ram_bist). Window 2^13 cycles.
// Probe (208 bits): {16'hB003, nwin, nbad, s1024x10, s2048x5, s512x20, s512x20re, s256x40}
module brd_m10k_sdp (input FPGA_CLK1_50, input [3:0] SW, input [1:0] KEY, output [7:0] LED);
    wire clk = FPGA_CLK1_50;
    logic start, fold;
    logic [159:0] res, sig;
    logic [15:0] nwin, nbad;
    brd_window #(.WB(13), .NS(5)) u_win (.clk, .sig, .start, .fold, .res, .nwin, .nbad);
    brd_ram_bist #(.W(10), .AW(10), .SEED(32'h0BADBEEF)) u_r0 (.clk, .start, .fold, .sig(sig[159:128]));
    brd_ram_bist #(.W(5),  .AW(11), .SEED(32'h1BADBEEF)) u_r1 (.clk, .start, .fold, .sig(sig[127:96]));
    brd_ram_bist #(.W(20), .AW(9),  .SEED(32'h2BADBEEF)) u_r2 (.clk, .start, .fold, .sig(sig[95:64]));
    brd_ram_bist #(.W(20), .AW(9),  .RE(1), .SEED(32'h3BADBEEF)) u_r3 (.clk, .start, .fold, .sig(sig[63:32]));
    brd_ram_bist #(.W(40), .AW(8),  .SEED(32'h4BADBEEF)) u_r4 (.clk, .start, .fold, .sig(sig[31:0]));
    wire [31:0] all = sig[159:128] ^ sig[127:96] ^ sig[95:64] ^ sig[63:32] ^ sig[31:0];
    assign LED = all[7:0] ^ all[15:8] ^ all[23:16] ^ all[31:24];
    altsource_probe #(.sld_auto_instance_index("YES"), .sld_instance_index(0), .instance_id("BRD"),
        .probe_width(208), .source_width(1), .source_initial_value("0"), .enable_metastability("NO")) u_status (
        .probe({16'hB003, nwin, nbad, res}), .source());
endmodule

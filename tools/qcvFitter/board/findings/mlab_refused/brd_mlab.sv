// BRD step 3, MLAB memory: 32-word RAMs with separate read and write
// addresses (asynchronous read, as fdtd2d's lut_ram), one read through a
// register, both with non-zero initial contents. Window 2^10.
// Probe (96 bits): {16'hB007, nwin, nbad, sig_async, sig_reg}  [nwin/nbad 16 each -> 96 = 16+16+16+... see FIELDS]
module brd_mlab (input FPGA_CLK1_50, input [3:0] SW, input [1:0] KEY, output [7:0] LED);
    wire clk = FPGA_CLK1_50;
    logic start, fold;
    logic [63:0] res;
    logic [31:0] s0, s1;
    logic [15:0] nwin, nbad;
    brd_window #(.WB(10), .NS(2)) u_win (.clk, .sig({s0, s1}), .start, .fold, .res, .nwin, .nbad);
    logic [31:0] x;
    brd_lfsr #(.SEED(32'h0DDBA11), .TAPS(32'h80200003)) u_x (.clk, .start, .q(x));
    (* ramstyle = "MLAB, no_rw_check" *) logic [7:0] m0 [0:31];
    (* ramstyle = "MLAB, no_rw_check" *) logic [11:0] m1 [0:31];
    // restore the initial contents at the window's start would need a copy;
    // instead the writes only start after 256 cycles, so every window first
    // reads what the previous one left (window 0: the initial contents).
    wire wr = !start && x[0] && (x[31:24] != 0);
    always_ff @(posedge clk) begin
        if (wr) m0[x[5:1]] <= x[13:6];
        if (wr) m1[x[18:14]] <= x[30:19];
    end
    wire [7:0] q0 = m0[x[23:19]];
    logic [11:0] q1;
    always_ff @(posedge clk) q1 <= m1[x[27:23]];
    brd_misr u_m0 (.clk, .clr(start), .en(fold), .d({24'd0, q0}), .q(s0));
    brd_misr u_m1 (.clk, .clr(start), .en(fold), .d({20'd0, q1}), .q(s1));
    wire [31:0] all = s0 ^ s1;
    assign LED = all[7:0] ^ all[15:8] ^ all[23:16] ^ all[31:24];
    altsource_probe #(.sld_auto_instance_index("YES"), .sld_instance_index(0), .instance_id("BRD"),
        .probe_width(112), .source_width(1), .source_initial_value("0"), .enable_metastability("NO")) u_status (
        .probe({16'hB007, nwin, nbad, res}), .source());
endmodule

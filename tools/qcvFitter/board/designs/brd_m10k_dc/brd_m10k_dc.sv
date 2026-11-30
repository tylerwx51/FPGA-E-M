// BRD step 3, M10K on two clocks (the flow's QCV_M10K SDP, RDCLK 1: rows
// sdp-rdclk1 at 1024x10, as 464b3d3's snapshot RAM, and sdp40-rdclk1 at
// 256x40, as d204602's ram_dc; both extrapolated in docs/m10k.md 5.4).
// Written on FPGA_CLK1_50, read on the PLL's 74.25 MHz output (fdtd2d's PLL),
// handed over by synchronised toggles, so no address is read while written.
// Probe (320 bits): {16'hB005, npassA, npassB, nbadA, nbadB, resA[3..0], resB[3..0]}
module brd_m10k_dc (input FPGA_CLK1_50, input [3:0] SW, input [1:0] KEY, output [7:0] LED);
    wire clk = FPGA_CLK1_50;
    wire pclk, pclk_out, locked;
    altera_pll #(
        .fractional_vco_multiplier("true"), .reference_clock_frequency("50.0 MHz"), .operation_mode("direct"),
        .number_of_clocks(2),
        .output_clock_frequency0("74.250000 MHz"), .phase_shift0("0 ps"), .duty_cycle0(50),
        .output_clock_frequency1("74.250000 MHz"), .phase_shift1("6734 ps"), .duty_cycle1(50),
        .pll_type("General"), .pll_subtype("General")
    ) u_pll (.refclk(FPGA_CLK1_50), .rst(1'b0), .outclk({pclk_out, pclk}), .locked(locked), .fbclk(1'b0));
    logic [127:0] resA, resB;
    logic [15:0] npassA, npassB;
    logic [7:0] nbadA, nbadB;
    brd_dc_bist #(.W(10), .AW(10)) u_a (.wclk(clk), .rclk(pclk), .rrst(!locked), .res(resA), .npass(npassA), .nbad(nbadA));
    brd_dc_bist #(.W(40), .AW(8))  u_b (.wclk(clk), .rclk(pclk), .rrst(!locked), .res(resB), .npass(npassB), .nbad(nbadB));
    wire [31:0] fa = resA[31:0] ^ resA[63:32] ^ resA[95:64] ^ resA[127:96];
    wire [31:0] fb = resB[31:0] ^ resB[63:32] ^ resB[95:64] ^ resB[127:96];
    assign LED = {locked, npassA[0], npassB[0], fa[2:0] ^ fb[2:0], fa[4:3] ^ fb[4:3]};
    altsource_probe #(.sld_auto_instance_index("YES"), .sld_instance_index(0), .instance_id("BRD"),
        .probe_width(320), .source_width(1), .source_initial_value("0"), .enable_metastability("NO")) u_status (
        .probe({16'hB005, npassA, npassB, nbadA, nbadB, resA, resB}), .source());
endmodule

// BRD step 3, the PLL: fdtd2d's altera_pll (50 -> 74.25 MHz at 0 and 180
// degrees), as hw/fdtd2d instantiates it.
// - frequency: gray-coded counters on both outputs, synchronised into the
//   50 MHz domain and differenced over windows of 2^24 cycles of 50 MHz:
//   expected 2^24 * 74.25 / 50 = 24,914,165.76 per window on each output;
// - lock: `locked` synchronised into 50 MHz, and the number of times it fell.
// The phase of output 1 is not measured: the flow's altera_pll black box
// declares two outputs, so no third output can serve as a reference, and
// outputs at 0 and 180 degrees have coincident edges.
// Probe (144 bits): {16'hB002, nwin, locked, lost[6:0], f0, f1, b1 - b0 (16 bits), 8'h00}
module brd_pll (input FPGA_CLK1_50, input [3:0] SW, input [1:0] KEY, output [7:0] LED);
    wire clk = FPGA_CLK1_50;
    wire c0, c1, locked;
    altera_pll #(
        .fractional_vco_multiplier("true"), .reference_clock_frequency("50.0 MHz"), .operation_mode("direct"),
        .number_of_clocks(2),
        .output_clock_frequency0("74.250000 MHz"), .phase_shift0("0 ps"), .duty_cycle0(50),
        .output_clock_frequency1("74.250000 MHz"), .phase_shift1("6734 ps"), .duty_cycle1(50),
        .pll_type("General"), .pll_subtype("General")
    ) u_pll (.refclk(FPGA_CLK1_50), .rst(1'b0), .outclk({c1, c0}), .locked(locked), .fbclk(1'b0));

    logic [31:0] b0 = 0, b1 = 0, g0 = 0, g1 = 0;
    always_ff @(posedge c0) begin b0 <= b0 + 1'b1; g0 <= b0 ^ (b0 >> 1); end
    always_ff @(posedge c1) begin b1 <= b1 + 1'b1; g1 <= b1 ^ (b1 >> 1); end
    function automatic logic [31:0] g2b(input logic [31:0] g);
        logic [31:0] b;
        b[31] = g[31];
        for (int i = 30; i >= 0; i--) b[i] = b[i + 1] ^ g[i];
        return b;
    endfunction

    logic [31:0] s0a = 0, s0b = 0, s1a = 0, s1b = 0;
    logic la = 0, lb = 0, lprev = 0;
    always_ff @(posedge clk) begin
        s0a <= g0; s0b <= s0a; s1a <= g1; s1b <= s1a;
        la <= locked; lb <= la; lprev <= lb;
    end
    logic [23:0] t = 0;
    always_ff @(posedge clk) t <= t + 1'b1;
    logic [31:0] p0 = 0, p1 = 0, f0 = 0, f1 = 0;
    logic [15:0] nwin = 0, skew = 0;
    logic [6:0] lost = 0;
    always_ff @(posedge clk) begin
        if (&t) begin
            p0 <= g2b(s0b); p1 <= g2b(s1b);
            f0 <= g2b(s0b) - p0; f1 <= g2b(s1b) - p1;
            skew <= g2b(s1b) - g2b(s0b);
            nwin <= nwin + 1'b1;
        end
        if (lprev && !lb && lost != 7'h7F) lost <= lost + 1'b1;
    end

    assign LED = {lb, g0[3] ^ g1[3], f0[1:0] ^ f1[1:0], skew[1:0], nwin[1:0]};

    altsource_probe #(.sld_auto_instance_index("YES"), .sld_instance_index(0), .instance_id("BRD"),
        .probe_width(144), .source_width(1), .source_initial_value("0"), .enable_metastability("NO")) u_status (
        .probe({16'hB002, nwin, lb, lost, f0, f1, skew, 8'h00}), .source());
endmodule

// F2a block test: PLL, as hw/fdtd2d instantiates it (50 MHz in, 74.25 MHz
// at 0 and 180 degrees). A counter on output 0 drives the LEDs (cleared while
// the PLL is not locked); output 1 goes straight to the HDMI clock pin, as in
// fdtd2d (a PLL output with no clock buffer in the netlist); one register on
// output 0 goes to HDMI_TX_DE through the pad's output register.
module blk_pll (input FPGA_CLK1_50, input [3:0] SW, input [1:0] KEY, output [7:0] LED,
                output HDMI_TX_CLK, output HDMI_TX_DE);
    wire pclk, pclk_out, locked;
    altera_pll #(
        .fractional_vco_multiplier("true"), .reference_clock_frequency("50.0 MHz"), .operation_mode("direct"),
        .number_of_clocks(2),
        .output_clock_frequency0("74.250000 MHz"), .phase_shift0("0 ps"), .duty_cycle0(50),
        .output_clock_frequency1("74.250000 MHz"), .phase_shift1("6734 ps"), .duty_cycle1(50),
        .pll_type("General"), .pll_subtype("General")
    ) u_pll (.refclk(FPGA_CLK1_50), .rst(1'b0), .outclk({pclk_out, pclk}), .locked(locked), .fbclk(1'b0));
    logic [27:0] cnt = 0;
    always_ff @(posedge pclk or negedge locked)
        if (!locked) cnt <= 0;
        else cnt <= cnt + (SW[0] ? 28'd3 : 28'd1);
    logic de = 0;
    always_ff @(posedge pclk) de <= cnt[4] ^ KEY[0];
    assign LED = {cnt[27:24], cnt[3:0]};
    assign HDMI_TX_CLK = pclk_out;
    assign HDMI_TX_DE = de;
endmodule

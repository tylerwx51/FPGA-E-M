// bitsim: `altera_pll` for the pin-level harness (docs/bitsim.md).
//
// The clocks are made by the C++ testbench, not here: at time 0 this model
// hands its parameter strings to the testbench (DPI bs_pll_config), which
// parses frequency, phase and duty of every output and schedules their edges
// against the reference clock pin. The outputs and `locked` are harness
// signals ($root.bs_top.pll_clk / pll_locked), driven from C++. So the clock
// waveforms follow the parameters of the PLL actually in the netlist: the
// RTL's instance, or the cell `qcvfitter unfit` decoded from a bitstream.
// Outputs are 0 until lock; lock comes a fixed number of reference edges
// after power-up (rst is checked to be tied low: a routed reset is not
// modelled). Up to 9 outputs, as altera_pll.
module altera_pll #(
    parameter fractional_vco_multiplier = "false",
    parameter reference_clock_frequency = "",
    parameter operation_mode = "",
    parameter integer number_of_clocks = 1,
    parameter output_clock_frequency0 = "", parameter phase_shift0 = "", parameter integer duty_cycle0 = 50,
    parameter output_clock_frequency1 = "", parameter phase_shift1 = "", parameter integer duty_cycle1 = 50,
    parameter output_clock_frequency2 = "", parameter phase_shift2 = "", parameter integer duty_cycle2 = 50,
    parameter output_clock_frequency3 = "", parameter phase_shift3 = "", parameter integer duty_cycle3 = 50,
    parameter output_clock_frequency4 = "", parameter phase_shift4 = "", parameter integer duty_cycle4 = 50,
    parameter output_clock_frequency5 = "", parameter phase_shift5 = "", parameter integer duty_cycle5 = 50,
    parameter output_clock_frequency6 = "", parameter phase_shift6 = "", parameter integer duty_cycle6 = 50,
    parameter output_clock_frequency7 = "", parameter phase_shift7 = "", parameter integer duty_cycle7 = 50,
    parameter output_clock_frequency8 = "", parameter phase_shift8 = "", parameter integer duty_cycle8 = 50,
    parameter pll_type = "",
    parameter pll_subtype = ""
) (
    input  refclk,
    input  rst,
    output [number_of_clocks-1:0] outclk,
    output locked,
    input  fbclk,
    output fboutclk
);
    import "DPI-C" function void bs_pll_config(input string ref_freq, input int n,
        input string f0, input string p0, input int d0, input string f1, input string p1, input int d1,
        input string f2, input string p2, input int d2, input string f3, input string p3, input int d3,
        input string f4, input string p4, input int d4, input string f5, input string p5, input int d5,
        input string f6, input string p6, input int d6, input string f7, input string p7, input int d7,
        input string f8, input string p8, input int d8);
    import "DPI-C" function void bs_pll_rst(input bit r);
    initial bs_pll_config(reference_clock_frequency, number_of_clocks,
        output_clock_frequency0, phase_shift0, duty_cycle0, output_clock_frequency1, phase_shift1, duty_cycle1,
        output_clock_frequency2, phase_shift2, duty_cycle2, output_clock_frequency3, phase_shift3, duty_cycle3,
        output_clock_frequency4, phase_shift4, duty_cycle4, output_clock_frequency5, phase_shift5, duty_cycle5,
        output_clock_frequency6, phase_shift6, duty_cycle6, output_clock_frequency7, phase_shift7, duty_cycle7,
        output_clock_frequency8, phase_shift8, duty_cycle8);
    import "DPI-C" function void bs_pll_refedge();
    always @(rst) bs_pll_rst(rst);
    // The testbench counts these against its reference pin edges: the PLL's
    // refclk must be the clock pin.
    always @(posedge refclk) bs_pll_refedge();
    wire [8:0] clk = $root.bs_top.pll_clk;
    assign outclk = clk[number_of_clocks-1:0];
    assign locked = $root.bs_top.pll_locked;
    assign fboutclk = 1'b0;
    wire unused = &{1'b0, fbclk};
endmodule

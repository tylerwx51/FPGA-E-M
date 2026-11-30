// Black-box declarations of the vendor modules that stay black boxes in the
// qcvFitter flow (altera_pll: work package B4; soc_system: H2). They replace
// tools/qfit/yosys/stubs.sv for qcvFitter (synth/jtag.sh). Every string
// parameter has its own `parameter` keyword and no type: in qfit's stubs,
// `parameter integer number_of_clocks=1, output_clock_frequency0="", ...`
// gives every name after `integer` the 32-bit integer type, which cut
// "6734 ps" to "4 ps" in the netlist. sld_virtual_jtag and altsource_probe
// are not here: qcvFitter synthesizes them (ip/jtag).
module altera_pll #(
    parameter fractional_vco_multiplier = "",
    parameter reference_clock_frequency = "",
    parameter operation_mode = "",
    parameter integer number_of_clocks = 1,
    parameter output_clock_frequency0 = "",
    parameter phase_shift0 = "",
    parameter integer duty_cycle0 = 50,
    parameter output_clock_frequency1 = "",
    parameter phase_shift1 = "",
    parameter integer duty_cycle1 = 50,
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
endmodule

module soc_system (
    input  wire         clk_clk,
    input  wire [26:0]  f2h_sdram0_address,
    input  wire [7:0]   f2h_sdram0_burstcount,
    output wire         f2h_sdram0_waitrequest,
    output wire [255:0] f2h_sdram0_readdata,
    output wire         f2h_sdram0_readdatavalid,
    input  wire         f2h_sdram0_read,
    input  wire [26:0]  f2h_sdram1_address,
    input  wire [7:0]   f2h_sdram1_burstcount,
    output wire         f2h_sdram1_waitrequest,
    input  wire [255:0] f2h_sdram1_writedata,
    input  wire [31:0]  f2h_sdram1_byteenable,
    input  wire         f2h_sdram1_write,
    output wire         h2f_reset_reset_n,
    output wire [14:0]  memory_mem_a,
    output wire [2:0]   memory_mem_ba,
    output wire         memory_mem_ck,
    output wire         memory_mem_ck_n,
    output wire         memory_mem_cke,
    output wire         memory_mem_cs_n,
    output wire         memory_mem_ras_n,
    output wire         memory_mem_cas_n,
    output wire         memory_mem_we_n,
    output wire         memory_mem_reset_n,
    inout  wire [31:0]  memory_mem_dq,
    inout  wire [3:0]   memory_mem_dqs,
    inout  wire [3:0]   memory_mem_dqs_n,
    output wire         memory_mem_odt,
    output wire [3:0]   memory_mem_dm,
    input  wire         memory_oct_rzqin,
    input  wire         reset_reset_n
);
endmodule

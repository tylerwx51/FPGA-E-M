// RTL simulation stand-in for altsource_probe (board/rtlsim.sh): holds the
// source at its initial value and exposes the probe to the testbench.
module altsource_probe #(
    parameter lpm_type = "altsource_probe", parameter lpm_hint = "UNUSED",
    parameter sld_auto_instance_index = "YES", parameter integer sld_instance_index = 0,
    parameter integer sld_ir_width = 4, parameter instance_id = "UNUSED",
    parameter integer probe_width = 1, parameter integer source_width = 1,
    parameter source_initial_value = "0", parameter enable_metastability = "NO"
) (input [probe_width-1:0] probe, output [source_width-1:0] source, input source_clk, input source_ena);
    assign source = 0;
endmodule

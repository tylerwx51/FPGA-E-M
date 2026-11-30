// Test-only: pass-through stand-in for Quartus's encrypted
// sld_jtag_endpoint_adapter (vendor/README.md).
module sld_jtag_endpoint_adapter #(
    parameter integer sld_ir_width = 1,
    parameter sld_auto_instance_index = "NO",
    parameter integer sld_node_info_internal = 0
) (
    input raw_tck, raw_tms, tdi,
    input jtag_state_tlr, jtag_state_rti, jtag_state_sdrs, jtag_state_cdr, jtag_state_sdr, jtag_state_e1dr,
    input jtag_state_pdr, jtag_state_e2dr, jtag_state_udr, jtag_state_sirs, jtag_state_cir, jtag_state_sir,
    input jtag_state_e1ir, jtag_state_pir, jtag_state_e2ir, jtag_state_uir,
    input usr1, clr, ena,
    input [sld_ir_width-1:0] ir_in,
    output tdo,
    output [sld_ir_width-1:0] ir_out,
    output adapted_tck, adapted_tms, adapted_tdi,
    output adapted_jtag_state_tlr, adapted_jtag_state_rti, adapted_jtag_state_sdrs, adapted_jtag_state_cdr,
    output adapted_jtag_state_sdr, adapted_jtag_state_e1dr, adapted_jtag_state_pdr, adapted_jtag_state_e2dr,
    output adapted_jtag_state_udr, adapted_jtag_state_sirs, adapted_jtag_state_cir, adapted_jtag_state_sir,
    output adapted_jtag_state_e1ir, adapted_jtag_state_pir, adapted_jtag_state_e2ir, adapted_jtag_state_uir,
    output adapted_usr1, adapted_clr, adapted_ena,
    output [sld_ir_width-1:0] adapted_ir_in,
    input adapted_tdo,
    input [sld_ir_width-1:0] adapted_ir_out
);
    assign {adapted_tck, adapted_tms, adapted_tdi} = {raw_tck, raw_tms, tdi};
    assign {adapted_jtag_state_tlr, adapted_jtag_state_rti, adapted_jtag_state_sdrs, adapted_jtag_state_cdr,
            adapted_jtag_state_sdr, adapted_jtag_state_e1dr, adapted_jtag_state_pdr, adapted_jtag_state_e2dr,
            adapted_jtag_state_udr, adapted_jtag_state_sirs, adapted_jtag_state_cir, adapted_jtag_state_sir,
            adapted_jtag_state_e1ir, adapted_jtag_state_pir, adapted_jtag_state_e2ir, adapted_jtag_state_uir} =
           {jtag_state_tlr, jtag_state_rti, jtag_state_sdrs, jtag_state_cdr, jtag_state_sdr, jtag_state_e1dr,
            jtag_state_pdr, jtag_state_e2dr, jtag_state_udr, jtag_state_sirs, jtag_state_cir, jtag_state_sir,
            jtag_state_e1ir, jtag_state_pir, jtag_state_e2ir, jtag_state_uir};
    assign {adapted_usr1, adapted_clr, adapted_ena, adapted_ir_in} = {usr1, clr, ena, ir_in};
    assign tdo = adapted_tdo;
    assign ir_out = adapted_ir_out;
endmodule

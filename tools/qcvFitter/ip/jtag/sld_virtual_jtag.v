// Virtual JTAG node, with the module name, parameters and ports of Quartus's
// sld_virtual_jtag (megafunctions/sld_virtual_jtag.v), so designs instantiate
// it unedited. Behaviour as sld_virtual_jtag_impl in the vendor's
// sld_virtual_jtag_basic.v (readable source; the endpoint adapter between it
// and the hub, encrypted there, passes signals through, as the hub decoded
// from base.rbf shows). Written for qcvFitter, no vendor text copied.
//
// The hub side arrives through qcv_sld_node, a placeholder cell that
// synth/sld_hub_gen.py replaces by the hub (docs/jtag.md). Node info word:
// manufacturer 110, type 8, version 0, instance sld_instance_index.
module sld_virtual_jtag #(
    parameter sld_auto_instance_index = "NO",
    parameter integer sld_instance_index = 0,
    parameter integer sld_ir_width = 1,
    parameter integer sld_sim_n_scan = 0,
    parameter sld_sim_action = "UNUSED",
    parameter integer sld_sim_total_length = 0,
    parameter lpm_type = "sld_virtual_jtag",
    parameter lpm_hint = "UNUSED"
) (
    output tck, tdi,
    input  tdo,
    output [sld_ir_width-1:0] ir_in,
    input  [sld_ir_width-1:0] ir_out,
    output virtual_state_cdr, virtual_state_sdr, virtual_state_e1dr, virtual_state_pdr,
    output virtual_state_e2dr, virtual_state_udr, virtual_state_cir, virtual_state_uir,
    output tms,
    output jtag_state_tlr, jtag_state_rti, jtag_state_sdrs, jtag_state_cdr, jtag_state_sdr,
    output jtag_state_e1dr, jtag_state_pdr, jtag_state_e2dr, jtag_state_udr, jtag_state_sirs,
    output jtag_state_cir, jtag_state_sir, jtag_state_e1ir, jtag_state_pir, jtag_state_e2ir,
    output jtag_state_uir
);
    wire qcv_sld_tck, qcv_sld_tms, qcv_sld_tdi, qcv_sld_usr1, qcv_sld_clr, qcv_sld_ena;
    wire [15:0] qcv_sld_st;
    wire [sld_ir_width-1:0] qcv_sld_ir_in;
    wire qcv_sld_tdo = tdo;
    wire [sld_ir_width-1:0] qcv_sld_ir_out = ir_out;
    qcv_sld_node #(
        .NODE_INFO((32'd8 << 19) | (32'd110 << 8) | (sld_instance_index & 255)),
        .IR_WIDTH(sld_ir_width),
        .AUTO_INDEX(sld_auto_instance_index == "YES" ? 1 : 0)
    ) qcv_sld_node (
        .tck(qcv_sld_tck), .tms(qcv_sld_tms), .tdi(qcv_sld_tdi), .usr1(qcv_sld_usr1),
        .clr(qcv_sld_clr), .ena(qcv_sld_ena), .ir_in(qcv_sld_ir_in), .st(qcv_sld_st),
        .tdo(qcv_sld_tdo), .ir_out(qcv_sld_ir_out)
    );

    wire dr_scan = !qcv_sld_usr1 && qcv_sld_ena;
    wire ir_scan = qcv_sld_usr1 && qcv_sld_ena;
    assign tck = qcv_sld_tck;
    assign tdi = qcv_sld_tdi;
    assign tms = qcv_sld_tms;
    assign ir_in = qcv_sld_ir_in;
    assign {jtag_state_uir, jtag_state_e2ir, jtag_state_pir, jtag_state_e1ir, jtag_state_sir,
            jtag_state_cir, jtag_state_sirs, jtag_state_udr, jtag_state_e2dr, jtag_state_pdr,
            jtag_state_e1dr, jtag_state_sdr, jtag_state_cdr, jtag_state_sdrs, jtag_state_rti,
            jtag_state_tlr} = qcv_sld_st;
    assign virtual_state_cdr = dr_scan && jtag_state_cdr;
    assign virtual_state_sdr = dr_scan && jtag_state_sdr;
    assign virtual_state_e1dr = dr_scan && jtag_state_e1dr;
    assign virtual_state_pdr = dr_scan && jtag_state_pdr;
    assign virtual_state_e2dr = dr_scan && jtag_state_e2dr;
    assign virtual_state_udr = dr_scan && jtag_state_udr;
    assign virtual_state_cir = jtag_state_cdr;          // as the vendor model: not qualified
    assign virtual_state_uir = ir_scan && jtag_state_udr;
endmodule

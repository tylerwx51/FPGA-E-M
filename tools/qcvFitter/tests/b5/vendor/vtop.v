// Test-only (vendor/README.md): mini/top.sv's JTAG part with Quartus's own
// node sources (sld_virtual_jtag_impl from sld_virtual_jtag_basic.v,
// altsource_probe.v + altsource_probe_body.vhd) and qcvFitter's hub,
// connected the way Quartus connects a hub. The clk side never runs in the
// testbench, so cnt stays 0 as in the synthesized netlist.
module vtop (input tck, tms, tdi, output tdo);
    wire [15:0] st;
    wire usr1, clr;
    wire [2:0] ena, ntdo;
    wire [6:0] ir_in, ir_out;
    qcv_sld_hub #(.N(3), .AW(2), .IRF(5), .IRT(7), .NODE_IRW(24'h040201),
                  .NODE_INFO(96'h00486E00_00406E01_00406E00), .HASH(80'h0)) u_hub (
        .tck(tck), .tms(tms), .tdi(tdi), .tdo(tdo), .st(st), .usr1(usr1), .clr(clr),
        .ena(ena), .ir_in(ir_in), .node_tdo(ntdo), .ir_out(ir_out));

    // node 1: virtual JTAG, IR 1, user logic as mini/top.sv
    wire a_tck, a_tdi, a_cdr, a_sdr; wire [0:0] a_ir; reg [31:0] a_sr = 0;
    sld_virtual_jtag_impl #(.sld_mfg_id(110), .sld_type_id(8), .sld_version(0), .sld_instance_index(0),
                            .sld_auto_instance_index("YES"), .sld_ir_width(1)) u_vjtag (
        .usr_tck(a_tck), .usr_tdi(a_tdi), .usr_ir_in(a_ir), .usr_tdo(a_sr[0]), .usr_ir_out(1'b1),
        .usr_virtual_state_cdr(a_cdr), .usr_virtual_state_sdr(a_sdr),
        .raw_tck(tck), .raw_tms(tms), .tdi(tdi),
        .jtag_state_tlr(st[0]), .jtag_state_rti(st[1]), .jtag_state_sdrs(st[2]), .jtag_state_cdr(st[3]),
        .jtag_state_sdr(st[4]), .jtag_state_e1dr(st[5]), .jtag_state_pdr(st[6]), .jtag_state_e2dr(st[7]),
        .jtag_state_udr(st[8]), .jtag_state_sirs(st[9]), .jtag_state_cir(st[10]), .jtag_state_sir(st[11]),
        .jtag_state_e1ir(st[12]), .jtag_state_pir(st[13]), .jtag_state_e2ir(st[14]), .jtag_state_uir(st[15]),
        .usr1(usr1), .clr(clr), .ena(ena[0]), .ir_in(ir_in[0:0]), .tdo(ntdo[0]), .ir_out(ir_out[0:0]));
    always @(posedge a_tck)
        if (a_cdr) a_sr <= a_ir[0] ? 32'hC0DEFD2D : 32'h12345678;
        else if (a_sdr) a_sr <= {a_tdi, a_sr[31:1]};

    // node 2: virtual JTAG, IR 2
    wire b_tck, b_tdi, b_cdr, b_sdr; wire [1:0] b_ir; reg [15:0] b_sr = 0;
    sld_virtual_jtag_impl #(.sld_mfg_id(110), .sld_type_id(8), .sld_version(0), .sld_instance_index(1),
                            .sld_auto_instance_index("YES"), .sld_ir_width(2)) u_snap_vjtag (
        .usr_tck(b_tck), .usr_tdi(b_tdi), .usr_ir_in(b_ir), .usr_tdo(b_sr[0]), .usr_ir_out(2'b10),
        .usr_virtual_state_cdr(b_cdr), .usr_virtual_state_sdr(b_sdr),
        .raw_tck(tck), .raw_tms(tms), .tdi(tdi),
        .jtag_state_tlr(st[0]), .jtag_state_rti(st[1]), .jtag_state_sdrs(st[2]), .jtag_state_cdr(st[3]),
        .jtag_state_sdr(st[4]), .jtag_state_e1dr(st[5]), .jtag_state_pdr(st[6]), .jtag_state_e2dr(st[7]),
        .jtag_state_udr(st[8]), .jtag_state_sirs(st[9]), .jtag_state_cir(st[10]), .jtag_state_sir(st[11]),
        .jtag_state_e1ir(st[12]), .jtag_state_pir(st[13]), .jtag_state_e2ir(st[14]), .jtag_state_uir(st[15]),
        .usr1(usr1), .clr(clr), .ena(ena[1]), .ir_in(ir_in[2:1]), .tdo(ntdo[1]), .ir_out(ir_out[2:1]));
    always @(posedge b_tck)
        if (b_cdr) b_sr <= {14'h3c5, b_ir};
        else if (b_sdr) b_sr <= {b_tdi, b_sr[15:1]};

    // node 3: source/probe "STAT", probe 128, source 1
    wire turbo;
    altsource_probe #(.sld_auto_instance_index("YES"), .sld_instance_index(0), .instance_id("STAT"),
                      .probe_width(128), .source_width(1), .source_initial_value("0"),
                      .enable_metastability("NO")) u_status (
        .probe({64'hFEDCBA9876543210, 64'd0}), .source(turbo), .source_clk(1'b0), .source_ena(1'b1),
        .raw_tck(tck), .tdi(tdi), .usr1(usr1),
        .jtag_state_cdr(st[3]), .jtag_state_sdr(st[4]), .jtag_state_e1dr(st[5]), .jtag_state_udr(st[8]),
        .jtag_state_cir(st[10]), .jtag_state_uir(st[15]), .jtag_state_tlr(st[0]),
        .clr(clr), .ena(ena[2]), .ir_in(ir_in[6:3]), .ir_out(ir_out[6:3]), .tdo(ntdo[2]));
endmodule

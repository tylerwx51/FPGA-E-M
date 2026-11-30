// B5 test design: the JTAG IP as hw/fdtd2d instantiates it (two virtual JTAG
// nodes, IR 1 and 2, and a source/probe "STAT"), with small user logic: a
// TCK-domain shift register per virtual node (captures a constant, shifts
// TDI), constant IR captures, a constant and a counter on the probe.
module top (input clk, output [7:0] led);
    logic [127:0] cnt = 0;
    logic turbo;
    always_ff @(posedge clk) cnt <= cnt + (turbo ? 2 : 1);
    assign led = cnt[7:0];

    logic a_tck, a_tdi, a_tdo, a_cdr, a_sdr;
    logic [0:0] a_ir;
    sld_virtual_jtag #(.sld_auto_instance_index("YES"), .sld_instance_index(0), .sld_ir_width(1)) u_vjtag (
        .tck(a_tck), .tdi(a_tdi), .tdo(a_tdo), .ir_in(a_ir), .ir_out(1'b1),
        .virtual_state_cdr(a_cdr), .virtual_state_sdr(a_sdr));
    logic [31:0] a_sr = 0;
    always_ff @(posedge a_tck)
        if (a_cdr) a_sr <= a_ir[0] ? 32'hC0DEFD2D : 32'h12345678;
        else if (a_sdr) a_sr <= {a_tdi, a_sr[31:1]};
    assign a_tdo = a_sr[0];

    logic b_tck, b_tdi, b_tdo, b_cdr, b_sdr;
    logic [1:0] b_ir;
    sld_virtual_jtag #(.sld_auto_instance_index("YES"), .sld_instance_index(0), .sld_ir_width(2)) u_snap_vjtag (
        .tck(b_tck), .tdi(b_tdi), .tdo(b_tdo), .ir_in(b_ir), .ir_out(2'b10),
        .virtual_state_cdr(b_cdr), .virtual_state_sdr(b_sdr));
    logic [15:0] b_sr = 0;
    always_ff @(posedge b_tck)
        if (b_cdr) b_sr <= {14'h3c5, b_ir};
        else if (b_sdr) b_sr <= {b_tdi, b_sr[15:1]};
    assign b_tdo = b_sr[0];

    altsource_probe #(.sld_auto_instance_index("YES"), .sld_instance_index(0), .instance_id("STAT"),
        .probe_width(128), .source_width(1), .source_initial_value("0"), .enable_metastability("NO")) u_status (
        .probe({64'hFEDCBA9876543210, cnt[63:0]}), .source(turbo));
endmodule

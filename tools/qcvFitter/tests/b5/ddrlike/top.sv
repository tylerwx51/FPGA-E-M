// B5 test design: the source/probe node of hw/hps_ddr's ddr_test (instance
// "DDRT", probe 312, source 16), alone, so that its hub can be compared with
// the hub Quartus put in ddr_test.rbf (one node, address width 1).
module top (output [15:0] led);
    altsource_probe #(.sld_auto_instance_index("YES"), .sld_instance_index(0), .instance_id("DDRT"),
        .probe_width(312), .source_width(16), .source_initial_value("0"), .enable_metastability("NO")) u_sp (
        .probe(312'd0), .source(led));
endmodule

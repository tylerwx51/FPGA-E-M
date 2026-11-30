// bitsim: simulation model of qcv_sld_node (ip/jtag/qcv_sld_node.v), the
// placeholder through which qcvFitter's sld_virtual_jtag and altsource_probe
// reach the SLD hub. In the RTL control the hub is in the harness (bs_hub,
// written by prep.py rtl), which drives the h_* signals here by hierarchical
// assignment and reads tdo and ir_out the same way.
module qcv_sld_node #(
    parameter [31:0] NODE_INFO = 0,
    parameter integer IR_WIDTH = 1,
    parameter integer AUTO_INDEX = 0
) (
    output tck, tms, tdi, usr1, clr, ena,
    output [IR_WIDTH-1:0] ir_in,
    output [15:0] st,
    input  tdo,
    input  [IR_WIDTH-1:0] ir_out
);
    wire h_tck, h_tms, h_tdi, h_usr1, h_clr, h_ena;
    wire [IR_WIDTH-1:0] h_ir_in;
    wire [15:0] h_st;
    assign {tck, tms, tdi, usr1, clr, ena} = {h_tck, h_tms, h_tdi, h_usr1, h_clr, h_ena};
    assign ir_in = h_ir_in;
    assign st = h_st;
endmodule

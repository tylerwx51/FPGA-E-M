// Placeholder for a node's connection to the SLD hub. The library's
// sld_virtual_jtag and altsource_probe instantiate it; after flattening,
// synth/sld_hub_gen.py replaces all of them by one hub (qcv_sld_hub) and the
// hard JTAG block (cyclonev_jtag). Read with `read_verilog -lib`: a black box.
//   st: TAP state, one-hot (TLR RTI SDRS CDR SDR E1DR PDR E2DR UDR SIRS CIR SIR E1IR PIR E2IR UIR)
(* blackbox *)
module qcv_sld_node #(
    parameter [31:0] NODE_INFO = 0,       // version[31:27] type[26:19] mfg[18:8] instance[7:0]
    parameter integer IR_WIDTH = 1,
    parameter integer AUTO_INDEX = 0      // 1: instance index assigned by the hub generator
) (
    output tck, tms, tdi, usr1, clr, ena,
    output [IR_WIDTH-1:0] ir_in,
    output [15:0] st,
    input  tdo,
    input  [IR_WIDTH-1:0] ir_out
);
endmodule

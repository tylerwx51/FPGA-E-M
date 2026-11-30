// Black-box declaration of qcv_sld_hub (same interface as qcv_sld_hub.v), for
// synthesizing a design with the hub left out (QCV_HUB_BB=1, tests/b5): the
// testbench then simulates qcv_sld_hub.v itself in its place.
(* blackbox *)
module qcv_sld_hub #(
    parameter integer N = 1,                  // nodes, at addresses 1..N
    parameter integer AW = 1,                 // address bits: clog2(N + 1)
    parameter integer IRF = 4,                // instruction field: max(AW + 3, node IR widths)
    parameter integer IRT = 4,                // sum of the node IR widths
    parameter [N*8-1:0] NODE_IRW = 8'd4,      // IR width of node k at [8k +: 8]
    parameter [N*32-1:0] NODE_INFO = 32'h00486E00,
    parameter [79:0] HASH = 80'h0
) (
    input  wire tck, tms, tdi,
    output  tdo,
    // to the nodes
    output wire [15:0] st,                    // TAP state, one-hot: TLR RTI SDRS CDR SDR E1DR PDR E2DR UDR SIRS CIR SIR E1IR PIR E2IR UIR
    output  usr1,
    output  clr,
    output  [N-1:0] ena,
    output  [IRT-1:0] ir_in,
    // from the nodes
    input  wire [N-1:0] node_tdo,
    input  wire [IRT-1:0] ir_out
);
endmodule

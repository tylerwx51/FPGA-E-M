// Model of the Cyclone V hard TAP as the fabric sees it, for the B5
// bus-functional testbench. TCK, TMS and TDI go to the fabric unchanged
// (TCKUTAP, TMSUTAP, TDIUTAP). The TDO pin carries the fabric's TDOUTAP while
// the 10-bit instruction register holds USER0 (0x00C) or USER1 (0x00E) and
// the TAP is in Shift-DR, passed straight through (the fabric hub registers
// it on the falling edge itself: Quartus's hub, decoded from base.rbf, does,
// and its enumeration is off by one bit if the pin registers it again); the
// IR shift register in Shift-IR and otherwise the BYPASS register, both
// changing on the falling edge of TCK.
module qcv_tap_model (
    input  tck, tms, tdi,
    input  tdoutap,
    output tdo
);
    localparam TLR = 4'd0, RTI = 4'd1, SDRS = 4'd2, CDR = 4'd3, SDR = 4'd4, E1DR = 4'd5, PDR = 4'd6,
               E2DR = 4'd7, UDR = 4'd8, SIRS = 4'd9, CIR = 4'd10, SIR = 4'd11, E1IR = 4'd12,
               PIR = 4'd13, E2IR = 4'd14, UIR = 4'd15;
    reg [3:0] st = TLR;
    reg [9:0] ir = 10'h006, irsr = 0;   // IDCODE after reset (not modelled further)
    reg bypass = 0;
    reg tdo_tap = 0;
    wire user = ir == 10'h00C || ir == 10'h00E;
    always @(posedge tck) begin
        case (st)
            CIR: irsr <= 10'b0101010101;
            SIR: irsr <= {tdi, irsr[9:1]};
            CDR: bypass <= 0;
            SDR: bypass <= tdi;
            default: ;
        endcase
        if (st == UIR) ir <= irsr;
        if (st == TLR) ir <= 10'h006;
        case (st)
            TLR:  st <= tms ? TLR : RTI;
            RTI:  st <= tms ? SDRS : RTI;
            SDRS: st <= tms ? SIRS : CDR;
            CDR:  st <= tms ? E1DR : SDR;
            SDR:  st <= tms ? E1DR : SDR;
            E1DR: st <= tms ? UDR : PDR;
            PDR:  st <= tms ? E2DR : PDR;
            E2DR: st <= tms ? UDR : SDR;
            UDR:  st <= tms ? SDRS : RTI;
            SIRS: st <= tms ? TLR : CIR;
            CIR:  st <= tms ? E1IR : SIR;
            SIR:  st <= tms ? E1IR : SIR;
            E1IR: st <= tms ? UIR : PIR;
            PIR:  st <= tms ? E2IR : PIR;
            E2IR: st <= tms ? UIR : SIR;
            UIR:  st <= tms ? SDRS : RTI;
        endcase
    end
    always @(negedge tck)
        tdo_tap <= st == SIR ? irsr[0] : st == SDR ? bypass : 1'b0;
    assign tdo = st == SDR && user ? tdoutap : tdo_tap;
endmodule

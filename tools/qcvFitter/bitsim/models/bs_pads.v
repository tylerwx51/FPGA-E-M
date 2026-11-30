// bitsim: I/O pad behaviour that a decoded netlist carries only as pad
// options (docs/bitsim.md section 3). `qcvfitter unfit` writes every pad as a
// plain MISTRAL_IB/OB/IO and keeps the pad's settings as `.pack` keys; the
// harness generator (bitsim/prep.py) retypes the pads whose keys change what
// the pin does to one of these cells:
//
//   BS_OB_OREG  output register in the I/O cell (DQS16 OUTREG_OUTPUT_SEL =
//               SEL_SDR, `x.complex`): PAD takes I on the rising edge of the
//               clock routed to the pad's CLKOUT.0 port. Power-up value 0.
//   BS_IO_OD    open-drain bidirectional pad (GPIO USE_OPEN_DRAIN = 1),
//               with the DATAOUT.0 inverter INV: the pad pulls low while
//               OE and (I ^ INV) is 0, else it floats. O reads the pad.
module BS_OB_OREG (output PAD, input I, input CLK);
    reg q = 1'b0;
    always @(posedge CLK) q <= I;
    assign PAD = q;
endmodule

module BS_IO_OD #(parameter INV = 0) (inout PAD, input I, input OE, output O);
    assign PAD = (OE && ((I ^ INV[0]) == 1'b0)) ? 1'b0 : 1'bz;
    assign O = PAD;
endmodule

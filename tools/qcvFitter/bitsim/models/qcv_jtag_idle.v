// bitsim (qcvfitter bitsim): the hard JTAG block with no cable attached. The
// TAP signals it gives the fabric stay idle (TCK low, TMS high, TDI low), so
// the logic clocked by TCK holds its power-up state in both models. The JTAG
// side of a design is checked by tests/b5/jtag_bfm.py (TDO streams).
module cyclonev_jtag (
    input  tdoutap,
    output tckutap,
    output tmsutap,
    output tdiutap,
    output shiftuser,
    output clkdruser,
    output updateuser,
    output runidleuser,
    output usr1user
);
    assign tckutap = 1'b0;
    assign tmsutap = 1'b1;
    assign tdiutap = 1'b0;
    assign shiftuser = 1'b0;
    assign clkdruser = 1'b0;
    assign updateuser = 1'b0;
    assign runidleuser = 1'b0;
    assign usr1user = 1'b0;
endmodule

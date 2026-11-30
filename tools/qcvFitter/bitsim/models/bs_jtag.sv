// bitsim: the hard JTAG block (`cyclonev_jtag`, Mistral's CTRL) for the
// pin-level harness (docs/bitsim.md). TCK, TMS and TDI come from the
// harness's JTAG pins and reach the fabric unchanged (TCKUTAP, TMSUTAP,
// TDIUTAP), as tools/qcvFitter/tests/b5/tap_model.v has it. The hard TAP
// itself (instruction register, BYPASS, the TDO pin multiplexer) is modelled
// in the C++ testbench, which needs the fabric's TDOUTAP: every change is
// reported through DPI bs_jtag_tdo. The *user outputs (the hard TAP's own
// USER0/USER1 decode) are driven 0; no design here uses them.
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
    import "DPI-C" function void bs_jtag_tdo(input bit v);
    assign tckutap = $root.bs_top.tck;
    assign tmsutap = $root.bs_top.tms;
    assign tdiutap = $root.bs_top.tdi;
    assign {shiftuser, clkdruser, updateuser, runidleuser, usr1user} = '0;
    always @(tdoutap) bs_jtag_tdo(tdoutap);
endmodule

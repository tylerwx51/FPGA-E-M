// The Cyclone V hard JTAG block as a netlist cell, with the port names of
// Quartus's cyclonev_jtag atom (eda/sim_lib/cyclonev_atoms.v) for the ports
// that reach the fabric and that Mistral maps (it has no TDOUSER port). Mistral calls the block CTRL; it has one site,
// CTRL(0,2). qcvFitter maps the ports to the CTRL routing ports of the same
// name in capitals (TCKUTAP, ...; src/blocks/jtag). The SLD hub uses
// tckutap, tmsutap, tdiutap and tdoutap; the *user ports are the hard TAP's
// own USER0/USER1 decode, unused by the hub. Read with `read_verilog -lib`.
(* blackbox, keep *)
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
endmodule

# BRD findings: reproductions (docs/board.md 4.2)

## dc40_const_data_design: asm cannot encode constant-0 data on DATAAIN.9/13/16/17

`dc40_const_data_design/` is `board/designs/brd_m10k_dc` as first written:
the 256x40 RAM's write data is `brd_pat(a)`, whose bits 8-15 are constant 0
for an 8-bit address. The flow maps it to `QCV_M10K` SDP 256x40 RDCLK 1;
`asm` encodes a constant-0 data bit that is read as an unrouted pin with its
input inverter set (docs/m10k.md 4.4), and for four of them Mistral has no
inverter:

    asm: error: M10K u_b.mem.0.0 (M10K.58.21.0): no inverter on DATAAIN.9; no inverter on DATAAIN.13; no inverter on DATAAIN.16; no inverter on DATAAIN.17;

(`dc40_const_data.build.log`; the message comes from
`m10k::write_settings`, `src/blocks/m10k/m10k.cc`, where
`cv.pnode_to_rnode` or `cv.inv_set` fails for those pins.) Reproduce: copy
the directory to `board/designs/x`, `board/run.sh x --no-load`. A fix needs
a real constant-0 driver (a LUT) for such bits; d204602's `ram_dc` carries
`4'b0` per field cell and is likely to need it.

## mlab_refused: MLAB memory does not reach the board

`mlab_refused/brd_mlab.sv`: two 32-word RAMs (separate read and write
addresses, one read through a register) without initial contents; Yosys
maps them to 20 `MISTRAL_MLAB` cells and `qcvfitter build` stops in route:

    qcvfitter route: 30 errors in the physical endpoints:
      ALM m0.0.0.0$alm: MLAB memory is not supported by the flow yet

With initial contents (what step 3 asked for) Yosys does not use MLAB at
all (`lutram_mlab.txt`: `init 0`) and builds registers.

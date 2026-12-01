# B5: JTAG debug IP (SLD hub, virtual JTAG, source/probe)

Every fdtd2d commit instantiates `altsource_probe` ("STAT"); from 3742404 on
one `sld_virtual_jtag` (IR 1, host link), from 464b3d3 on a second (IR 2, live
view). Quartus adds an SLD hub and wires it to the hard JTAG block; the host
talks to the nodes through `quartus_stp`. qcvFitter now does the same:

```
ip/jtag/            sld_virtual_jtag.v  altsource_probe.v  (design-facing, vendor names/ports)
                    qcv_sld_hub.v       the hub; qcv_sld_hub_bb.v its black-box declaration
                    qcv_sld_node.v      placeholder through which a node reaches the hub
                    cyclonev_jtag.v     the hard JTAG block as a cell
synth/jtag.sh       sourced by run.sh: library, black boxes, `qcv_jtag_hub` (hub insertion)
synth/sld_hub_gen.py  node table, instance indexes, hub module, Yosys connect script
synth/vendor_bb.sv  black boxes that stay (altera_pll, soc_system), full-length string parameters
src/blocks/jtag/    CTRL block <-> cyclonev_jtag cell (unfit, asm; prepack hook)
tests/b5/, tests/b5.cmake, tests/test_jtag.cc
```

## 1. Results (29 Nov)

| Check | What is compared | TCK cycles | scans | differing |
|---|---|---:|---:|---:|
| `b5_fdtd2d` | d204602 synthesized by qcvFitter's flow vs the hub + nodes + user logic Quartus put in `base.rbf` (decoded by `unfit`), fixed scenario | 21,086 | 367 (366 compared) | 0 |
| same, random 600 ops (seeds 3, 6, 7 run by hand: ~1,450 scans each) | | 37,000-48,000 | 940-1,450 | 0 |
| `b5_ddr` | a design with ddr_test's source/probe ("DDRT", probe 312, source 16) vs the hub Quartus put in `hw/hps_ddr`'s `ddr_test.rbf`: one node, one address bit | 10,615 + 36,000 random | 189 + ~1,250 | 0 |
| `b5_vendor` | `tests/b5/mini` (2 virtual JTAG + source/probe) synthesized by qcvFitter vs Quartus's own node sources (`sld_virtual_jtag_impl`, `altsource_probe.v`, `altsource_probe_body.vhd` through GHDL) driven by the same hub | 20,407 + 36,000 random | 384 + 1,050 | 0 |
| enumeration vs `.jdi` | hub info and node words of the decoded Quartus hubs and of qcvFitter's, against `fdtd2d.jdi` and `ddr_test.jdi` | | | node count, IDs, instance indexes, hub IR width, address bits: all equal, in the `.jdi` order |
| `b5_commits` (opt-in) | 8703173 and 3742404 synthesized; enumeration, source/probe info ROM and a source write read back (8703173), the host link's `fd2d` status magic (3742404) | | | as expected |
| `jtag` (unit) | port table, prepack of `cyclonev_jtag` to a CTRL block, CTRL site, asm checks | | | |
| `b5_unfit_ctrl`, `k6_roundtrip_fdtd2d` | `base.rbf`'s CTRL decodes to a `cyclonev_jtag` cell; the full design still round-trips bit for bit | | | 0 bits |

The one scan left out of `b5_fdtd2d` (`vdr.a1.ir0`) reads host_if's
`jtag_frame_rx` shift register before it has ever captured: the RTL gives it
no initial value, Quartus powers it up at 0, Yosys implements it inverted
(ones). That is a flow-wide question (registers without an initial value),
not the JTAG IP. The comparisons also use build ID 0: the reference reads its
build ID from an M10K, which the cut ties to 0.

**Sizes** (d204602 parameters; qcvFitter: the module synthesized alone by
`qcv_flow`; Quartus: fit report, entity table):

| | ALUTs | adder bits | registers |
|---|---:|---:|---:|
| hub, Quartus (`sld_hub:auto_hub`) | 134 | (in the ALUTs) | 103 (map report: 93) |
| hub, qcvFitter (`qcv_sld_hub`) | 115 | 26 | 77 |
| source/probe P128, Quartus | 26 | | 138 |
| source/probe P128, qcvFitter | 150 | 4 | 138 |

The source/probe's LUTs: Quartus folds each bit's capture/shift choice into
the register's synchronous load; Yosys spends a 4-LUT per bit. Prepack (G1)
could take that back; it is not the node's logic.

**The commits' own tests:** `make test-live` passes on 3742404 and d204602
(it simulates the designs with Verilator, the vendor IP left out by their
`` `ifndef VERILATOR ``; the design sources are not edited).

## 2. Route: a rewrite, checked against what is readable

In the Quartus install, `sld_hub.vhd`, `sld_jtag_hub.vhd`, `sld_rom_sr.vhd`
and `sld_jtag_endpoint_adapter*.{vhd,sv}` are encrypted. Readable:
`sld_virtual_jtag.v`, `sld_virtual_jtag_basic.v` (the node, plain Verilog),
`altsource_probe.v` and `altsource_probe_body.vhd` (the source/probe; VHDL,
GHDL 6 and its Yosys plugin from the flake's nixpkgs handle it). So the hub
and the ROM shift register cannot come from vendor source with open tools; the
hub is reverse-engineered from what Quartus put into bitstreams (section 3),
and the nodes are rewritten in Verilog to the readable sources' behaviour,
then simulated against them (`b5_vendor`). One route for all three keeps the
synthesis flow free of GHDL. **Nothing of the vendor files is redistributed**:
the test reads them from the install at test time; `tests/b5/vendor/` has only
stand-ins for the two encrypted helpers.

## 3. The hub, as decoded

`unfit` turns `base.rbf` into a netlist; `tests/b5/cut_tck.py` keeps the TCK
domain (registers clocked from CTRL's TCKUTAP through the global buffer, and
their cones; other domains' registers become 0, their power-up value);
`tests/b5/regeq.py` prints each register's next-state equation, with case
splits on control signals (`--fix` cofactors). The structure that came out:

- **Shadow TAP**: one-hot state machine on TMS (Test-Logic-Reset stored
  inverted, power-up in TLR) plus a 3-bit counter forcing TLR after five
  TMS=1. qcvFitter uses a binary state machine: same states, same cycle; since T1
  the state lines and TLR (an asynchronous clear of the IR shadow and the
  USER0/USER1 latches) come from a registered one-hot copy of it, as in
  Quartus's hub: a LUT decode of the binary state can pulse through TLR on
  a transition such as RTI -> Select-DR-Scan (docs/board.md 7.3).
- **IR shadow**: a 10-bit shift register in Shift-IR, cleared in TLR; USER0
  (0x00C) and USER1 (0x00E) latched on the edge into Update-IR.
- **Virtual IR** (USER1 data register): `{address (AW bits), instruction
  field (IRF bits)}`, AW = clog2(N+1), IRF = max(AW+3, node IR widths)
  (7 bits for fdtd2d: Quartus's "USER1 DR length 7"). Capture-DR: the MSB is
  cleared, the other address bits are kept, the field is kept when the hub
  (address 0) is addressed, else it takes the node's `ir_out`; Update-DR
  writes the addressed node's IR register.
- **Node enables**: recomputed in Update-IR and on the last bit of a USER1
  scan (from the bits being shifted in), dropped on the way into an IR scan.
- **USER0**: TDO is the addressed node's TDO, not gated by its enable; at
  address 0 the hub's own registers by instruction (low three bits):
  0 info ROM (hub word `{5'd1, N, 11'd110, IRF}` = 0x08186E05 for fdtd2d,
  then one 32-bit word per node, 4 bits per capture, then a zero nibble,
  restarted by every USER1 Update-DR), 4 a register capturing 5 (minor
  version), 5 an identity ROM (the op6 register, 11 zero nibbles, the 80-bit
  design hash of the `.jdi`), else a 1-bit bypass (TDI taken in Shift-DR).
  6 shifts a 4-bit value that Update-DR stores (read back by 5). 3 makes the
  next USER1 capture return the IR of the node named in the field's upper
  bits (Quartus's "VIR capture instruction" 0x0B/0x13). 7 arms a clear that
  resets the hub's and the nodes' registers while in Run-Test/Idle. 1 enters
  a mode with all nodes disabled where, with more than one node, IR writes go
  to shadow registers; 2 copies them in; 2, 4, 5 and 6 leave the mode. With
  one node (ddr_test) there are no shadow registers.
- **TDO** leaves a falling-edge register; the hard block passes TDOUTAP to the
  pin (with a second register the decoded enumeration is one bit off).
- Node side, as `sld_virtual_jtag_impl`: TCK, TDI, TMS, the 16 state lines,
  `usr1`, `clr`, the node's `ena` and `ir_in`.

Found on the way: **async-clear polarity**. `unfit` decoded LAB clears
inverted (K6 had no reference using one); the hub then never leaves reset.
`src/asm/labcodec.cc` now decodes and encodes clear = !(line ^ ACLRj_INV) is
active, i.e. MISTRAL_FF ACLR = line ^ INV; round trips stay exact.

**Generalised beyond the references** (unverified): IRF = AW + 3 when node IRs
are narrower (true for N = 1 and 3); shadow registers for every N > 1 (seen
for N = 3); keeping all address bits but the MSB at capture (seen for AW 1
and 2); the identity ROM's length (32 nibbles in both).

## 4. Verification tools (`tests/b5`)

- `jtag_bfm.py`: stimulus as quartus_stp makes it at the TAP (IR loads, the
  enumeration, virtual IR/DR scans, through Pause-DR at times, source/probe
  info/probe/source reads and writes, hub instructions 0-31, random
  sequences with IDCODE/BYPASS and TAP resets), replayed in iverilog with
  `tap_model.v` for the hard TAP; compares TDO pin streams cycle by cycle (X
  counts as a difference). `enum` checks against a `.jdi`; `exp` runs a small
  op script.
- `cut_tck.py`: the TCK domain of a netlist (Quartus's decoded, or a Yosys
  netlist with `cyclonev_jtag`), `--keep-type` to keep a black-boxed hub.
- `synth_small.sh`, `synth_commit.sh`: the flow on a one-file design or on a
  commit tree (run.sh's steps with the `.qsf`'s file list).
- `vendor/build.sh`: GHDL build of `altsource_probe_body.vhd` from the
  install; `vendor/vtop.v` the hand-wired harness.
- `check.sh`: the ctest modes. With `QCV_HUB_BB=1` the flow leaves the hub a
  black box and the testbench simulates `qcv_sld_hub.v` in its place: hub
  edits are checked against the full design without resynthesis.

## 5. Fitter side

The hard JTAG block is Mistral's CTRL (one site, (0,2)). `cyclonev_jtag`
carries the Quartus atom's port names in lower case of the CTRL ports:
tdoutap (in), tckutap, tmsutap, tdiutap, shiftuser, clkdruser, updateuser,
runidleuser, usr1user (out); Quartus's hub uses only the first four. `unfit`
turns a CTRL block without configuration bits of its own and with ports only
among these into the cell (block `CTRL_0_2 CTRL jtag=CTRL_0_2`); `asm` checks
the site and the cell and writes nothing (Quartus leaves every CTRL setting at
its default; base.rbf has none), the routes reach the ports as pins; prepack
maps a `cyclonev_jtag` cell to a CTRL block. Placement is fixed by the site.

## 6. Synthesis flow

`synth/jtag.sh` (sourced by `run.sh` after it sets `rtl`, `bb`, `STUBS`) adds
the library to the RTL, makes only altera_pll, soc_system, the placeholder and
the JTAG cell black boxes, declared by `vendor_bb.sv` and `ip/jtag`; and
`qcv_jtag_hub <top> <out>` prints, for after `hierarchy -top`: `proc;
flatten`, the placeholders and `$scopeinfo` cells to JSON,
`!python3 sld_hub_gen.py` (node table, hub module `qcv_sld_hub_top` = hub +
`cyclonev_jtag`, a Yosys script), then `script` of it: the first placeholder
`chtype`d to the hub, the others deleted, their nets `connect`ed to it. With
no node nothing is added. `QCV_HUB_ARGS="--hash-jdi f.jdi"` sets the design
hash (default 0).

**Instance indexes and order**: `sld_auto_instance_index "YES"` nodes get the
lowest free index of their type in elaboration order (instances in source
order, depth first; read_slang inlines the library modules, so positions come
from the design sources); hub addresses follow the same order. On fdtd2d this
gives u_vjtag 0, u_snap_vjtag 1, u_status 0 at addresses 1, 2, 3, as
Quartus's map report and `.jdi`. The host scripts find nodes by type and
index (read_status.tcl: source/probe 0; host_jtag.tcl scans 0..7 for the
magics).

**Hooks in shared files** (exactly):

- `synth/run.sh`: after `. flow.sh`, the line
  `. "$ROOT/tools/qcvFitter/synth/jtag.sh"   # B5: ...`; after
  `hierarchy -top fdtd2d_top` in the script, the line
  `$(qcv_jtag_hub fdtd2d_top "$O")`.
- `src/asm/unfit.cc`: include `blocks/jtag/jtag.h`; 3 lines in the opaque
  block loop (`if (o.bt == CV::CTRL && jtag::unfit_ctrl(...)) continue;`).
  Also the qcvfitter branch's "take the nets before holding a cell reference"
  FF fix, identical text (ddr_test.rbf crashed without it).
- `src/asm/asm.cc`: include; 4 lines (`if (s.bt == CV::CTRL) { jtag::asm_ctrl(...); continue; }`).
- `src/prepack/prepack.cc`: 2 lines (`cyclonev_jtag` -> block CTRL, role jtag).
- `src/asm/labcodec.cc`: the async-clear polarity (2 lines).

**PLL string parameters** (B4's report): qfit's `stubs.sv` declares
`parameter integer number_of_clocks=1, output_clock_frequency0="", phase_shift0="", ...`;
in SystemVerilog every name after `integer` in that list is an integer, so
`"6734 ps"` arrived as the 32-bit `"4 ps"` (reproduced). `synth/vendor_bb.sv`
gives each string its own untyped `parameter`; the netlists of 8703173,
3742404 and d204602 carry every altera_pll parameter in full
(`"50.0 MHz"`, `"74.250000 MHz"`, `"6734 ps"`, ...). Untyped is needed:
`read_verilog` does not parse `parameter string`.

## 7. Only the board can confirm

**Board (BRD, 30 Nov, docs/board.md):** confirmed. With qcvFitter's hub
(design hash 0) and source/probe in `blk_jtag` and every BRD design,
`jtagconfig -n` lists `Source/Probe #0`, and `quartus_stp` reads the
instance info (`0 4 80 STAT`), reads probes and writes sources, which read
back on both sides; the TCK domain runs on the inverted-TCK global buffer.
Virtual JTAG nodes on the board: not tested (8703173 has none). **But in
the full-size 8703173 bitstream the hub does not enumerate on the board**
(no design hash, no nodes, also at 1 MHz TCK), although it does in the
pin-level simulation of the same file: docs/board.md 5. The TCK domain is
not timed by sta (hold, skew against the CTRL outputs).
Below, the text as it stood before.

That `quartus_stp` accepts the hub: `get_device_names`/`device_virtual_*`
and the In-System Sources and Probes commands over the real cable, i.e. that
the stimulus here is what quartus_stp sends and that nothing it reads
(the identity ROM's design hash, instructions not exercised) makes it refuse a
hub whose hash is not a Quartus project's. Also not checked off the board:
the hard block's pin behaviour beyond the model in `tap_model.v`, and timing
of the TCK domain. That is a later package.

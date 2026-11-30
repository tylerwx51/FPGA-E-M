# BS: whole-design bitstream simulation at the pins

`tools/qcvFitter/bitsim/` simulates the netlist `qcvfitter unfit` decodes from
a bitstream of the fdtd2d design, at the FPGA's pins, and runs the project's
own checks on it (`make test`, `make test-live`, `make status`) against the
NumPy model. The same harness runs the design's RTL top as the control. This
is what confirms that the decoded M10K, DSP, MLAB, PLL, JTAG and pad cells
compute what the hardware computes: Quartus's bitstream works on the board,
so any difference is a decoder, cell-model or harness error.

```
bitsim/run.py test|live|status --dut rtl|unfit:<prefix> [--steps N] [--stop N] [--quantum Q] [--ddr-stalls] [--trace]
bitsim/difflog.py <run A> <run B>        two runs cycle for cycle (pins, probe reads, DDR traces, files)
bitsim/mutate.py <mutation> test --prefix <unfit prefix> --work <dir> [--against <run>] [--trace]
bitsim/mutate_all.sh <unfit prefix> <work>
bitsim/check_pads.py <prefix> <file.pin>  regression check of unfit's input pads
tests/bs.cmake                            ctest entries (section 7)
```


## 1. Results (30 Nov)

Reference: `hw/fdtd2d/build/qfit-base/base.rbf` (G3 fit E), decoded by
`qcvfitter unfit` with `output_files/fdtd2d.pin`. **Source of that bitstream:**
its build-ID ROM decodes to `b1fdbd54` (read back over the host link in every
live run, `host: ... build_id=b1fdbd54`), and `scripts/build_id.py`, which
hashes the `.qsf`, every RTL file it lists and every ROM image, gives
`b1fdbd54` for d204602's tree; `gen_tables.py` of d204602 reproduces the main
checkout's `gen/` byte for byte. So the fit was built from exactly d204602's
RTL and ROMs, and the reference model is d204602's `scripts/model.py`.

| Run (what is compared) | RTL control | decoded `base.rbf` |
|---|---|---|
| `test`, scene 0, 64 steps: ez, hx, hy from the DDR model; full- and half-resolution snapshots read through the live-view node; one HDMI frame from the pins; status probe (I2C init, no NAK, ADV7513 registers, DDR state) | PASS | **PASS** |
| `live`, `scripts/live_scenario.py` (5,089 host frames over JTAG at their exact steps), DDR long stalls, checked at step 716 | PASS | **PASS** |
| `live`, all 5,090 frames, checked at step 800 (384 x 384 grid after the size change) | PASS | **PASS** |
| `status` (`make status`: hub enumeration, probe read twice) | PASS | PASS (in every run) |
| cycle level (`difflog.py`): every LED change with its pixel-clock number, every probe read, host-link status word and snapshot header, the captured files, and (with `--trace`) every DDR command and write beat with its clock number | reference | **identical**: `live`-800 all 66 log lines and files; `live`-716 the first 1,884,484 DDR trace lines, up to where the two runs' scripts differed (the decoded run predates the status checks) |

"PASS" is `scripts/compare.py`'s verdict (the project's own bit-exact check
against the NumPy model) plus the harness's own checks: hub enumeration (hub
`0x08186E05`, nodes as in `fdtd2d.jdi`), the host link's status word (magic,
frame count, build ID), snapshot headers, step counts after every switch
grant, vsync length, HDMI_TX_CLK phase, the PLL's reference being the clock
pin, and the probe fields of `make status`.

**The decoded Quartus netlist behaves like the RTL clock for clock at the
pins.** No decoder or cell-model error was found in the logic: the M10K, DSP
and MLAB decoders and their models compute what the RTL computes. Two pad
features had to be made visible to the simulation (section 3); one of them
was a decoder gap (fixed in `src/asm/unfit.cc`), the other is modelled by the
harness from the pad keys unfit already writes.

## 2. The harness

```
                C++ testbench (tb.cpp)                         Verilog (models/)
   50 MHz pin  ───────────────────────────────►  bs_top ── dut (RTL top, or unfit's netlist)
   PLL outputs ◄── bs_pll_config(params) ◄────────────────── altera_pll   (bs_pll.sv)
   JTAG pins + hard TAP model ── TCK/TMS/TDI ───────────────── cyclonev_jtag (bs_jtag.sv) ── SLD hub ── nodes
   SW / KEY (exact stepping)  ─────────────────────────────── pins
   HDMI capture at HDMI_TX_CLK rising ◄────────────────────── pins
   I2C: pull-ups + ADV7513 register model (bs_top) ────────── HDMI_I2C_SCL/SDA
   DDR dump / trace ◄──── soc_system_sim.sv + ddr_model.sv ── soc_system cell
```

- **Clocks.** Femtosecond event scheduler. The PLL model passes its
  parameter strings to C++ at time 0; C++ generates every output (frequency,
  phase, duty) from them after 16 reference edges (lock). The PLL's `refclk`
  edges are counted against the clock pin's. So the decoded PLL's parameters,
  not the RTL's, set the clocks of the decoded run.
- **Power-up.** All registers start at 0 (Quartus's power-up value; Yosys's
  `MISTRAL_FF` model; Verilator `--x-initial 0`). `locked` starts with a 1 -> 0
  edge so that level-sensitive asynchronous clears driven from it act from
  power-up in Verilator's two-state simulation (RTL `negedge locked` and a
  decoded `MISTRAL_FF` ACLR alike).
- **JTAG** as `quartus_stp` does it: a hard-TAP model (IR 10 bits, USER0
  0x00C / USER1 0x00E, BYPASS; TDO straight from TDOUTAP in USER Shift-DR, as
  `tests/b5/tap_model.v`), the hub enumeration on start-up, virtual IR scans
  (address << hub IR | instruction) and virtual DR scans; the host link's
  scans are `host_jtag.tcl`'s (`SYNC`, frames, 32 bits of padding); snapshots
  are a request scan (IR 2 or 3, 64 bits) and a READ scan whose length is
  taken from the header shifted in the same scan; the probe is instruction
  0010 of the source/probe node. TCK runs at 24 MHz only during scans.
- **Stepping at the pins.** The board runs `steps per video frame` from
  SW1:0 (1, 4, 32) unless SW2 pauses. The harness grants whole video frames
  (switch changes just after vsync rises, five lines after the budget is
  loaded), 32 steps first, then 4, then 1, then pauses, and checks the step
  count with the probe. An event at step 60 costs 8 video frames (1.24 M
  pixel clocks each), which dominates the run time.
- **The RTL control** is the board top compiled by Verilator from the commit's
  sources (as `make test` does), with the `` `ifndef VERILATOR`` guards of the
  top turned off in a copy so the vendor IP is in: the harness's PLL and
  `soc_system` models, qcvFitter's `sld_virtual_jtag`/`altsource_probe`
  (`ip/jtag`), and the hub `synth/sld_hub_gen.py` generates from the node table
  Yosys reads from the same sources, wired to the nodes by hierarchical
  references (`bs_hub`, `models/bs_sld_node.sv`). The control's boundary is
  then the decoded netlist's: PLL, `soc_system` and the hard JTAG block. (An
  earlier variant elaborated the RTL with Yosys and simulated that; it is 5x
  slower than the decoded netlist, because of 3,900 memory read ports.)
- **The decoded netlist** is `unfit`'s JSON written as Verilog by Yosys, with
  Yosys's cell models (`intel_alm/common/{alm,dff,misc,dsp}_sim.v`), G1's
  `MISTRAL_M10K` (`synth/mem_sim_vl.v`), `src/blocks/m10k/qcv_m10k_sim.v`,
  `src/blocks/mlab/qcv_mlab_sim.v`; `prep.py` adds the pad cells of section 3
  and empty modules for the four opaque blocks left (two clock muxes, two GPIO
  blocks); it refuses a netlist in which an opaque output feeds logic.
- **Checks** are the project's: `compare.py <steps> 0 <scene> [events]` runs in
  a directory whose `../build` holds what the harness wrote. For `live`, the
  events file is the one the harness actually applied (`events_applied.txt`).

## 3. Pads: what the decoded netlist did not say

| Pad feature (fdtd2d) | Before | Now |
|---|---|---|
| Inputs on GPIO `DATAIN.1`: KEY[0], SW[0..2], HDMI_TX_INT; KEY[1] through the HMC bypass (`IOINTDQDIN.65`) | `MISTRAL_IB` without `O`, the data on an opaque GPIO/HMC cell output: the decoded design could not see its push buttons, switches or the HDMI interrupt | **decoder fix** (`src/asm/unfit.cc`): `DATAIN.1` of a pad without DQS16 settings is the pad's input. Evidence: the fit report lists no input register on these pins, and the `DATAIN.1` pads reach the same number of fabric registers as the `DATAIN.0` pad SW[3] (`sw_s0`, `sw_s1`). Round trip of `base.rbf` still 0 bits; test `bs_unfit_pads` |
| HDMI_TX_D/DE/HS/VS: output register in the I/O cell (`FAST_OUTPUT_REGISTER`; DQS16 `OUTREG_OUTPUT_SEL = SEL_SDR`, `x.complex`) | plain `MISTRAL_OB` fed by the stage before: every HDMI pin one clock early | harness: `prep.py` retypes the pad to `BS_OB_OREG` clocked by the net on the pad's `CLKOUT.0` route pin (the pixel clock). With it the first pixel comes on the same clock as in the RTL |
| HDMI_I2C_SCL/SDA: `USE_OPEN_DRAIN = 1`, `DATAOUT` inverter set | `MISTRAL_IO` with OE = 1: a push-pull driver of the wrong polarity | harness: `BS_IO_OD` (pulls low while OE and I ^ INV = 0). With it the ADV7513 model takes all 60 writes without a NAK and the three status registers read back, as in the RTL |

The last two are pad options `unfit` already carries as `.pack` keys; the
netlist cell types (`MISTRAL_OB`, `MISTRAL_IO`) cannot express them. The INT
package's `qcvfitter bitsim`, and the assembler for designs with such pads,
need the same reading: `bitsim/prep.py` is the reference (an unknown pad key
makes it refuse the netlist).

Also found: 17 combinational loops in the decoded netlist, all through an
input the cell's function ignores (for example an adder half whose `D1` is its
own sum, with `LUT1` all ones). They are physical routing that the logic does
not read; Verilator warns (`UNOPTFLAT`) and settles them.

## 4. The unverified items of the block documents

Status: **confirmed** = the decoded netlist with that reading passes the runs
of section 1 bit for bit *and* flipping it makes them fail (section 5 names the
mutation); **confirmed (run)** = exercised by the passing runs, not mutated;
**not exercised** = this design does not depend on it in these runs (the
mutation, where there is one, is not caught); **fixed** = found wrong or
missing and changed. "test" = `test` 64 steps, "live" = `live` 716/800.

| Block | Item (from the block document) | Status | Evidence |
|---|---|---|---|
| M10K | address bits per mode (SDP 20/40/5, ROM 2/20/40; `MISTRAL_M10K` ROM 10/20) | confirmed | test, live; `m10k_raddr`, `m10k_rom_addr` caught. Every mode of the reference is in use: delay lines, FIFOs, accumulators, snapshot ring, map/material/palette/sine/ramp ROMs |
| M10K | data lane order, write and read side | confirmed | `m10k_wdata`, `m10k_rdata` caught |
| M10K | ROM contents layout | confirmed | sine, ramp, map_rle, mat_lut, palette in the fields and the frame; the build ID ROM reads `b1fdbd54` over the host link |
| M10K | write-enable polarity per width (Quartus: active high at 5, 20 and 40 bits, `WE_INV` = 0) | confirmed | `m10k_we_inv` caught (329 RAM blocks) |
| M10K | Yosys's `MISTRAL_M10K` write polarity (G1's fix) | not exercised | the three `MISTRAL_M10K` blocks of base.rbf are ROMs; B1's `b1_sim_*` cover it |
| M10K | output register (`OUTREG`) | confirmed | `m10k_outreg` caught (334 blocks) |
| M10K | read clock line 1 (`RDCLK`), clock enable | confirmed (run) | srctab, accumulators and the dual-clock snapshot ring (read on TCK) work in live |
| M10K | read-during-write, same port clock (`RDW` OLD) | not exercised | `m10k_rdw_new` not caught: the delay lines read `waddr - (dly - 2)`, never the written address (`rtl/fifo.sv`) |
| M10K | constant 0 through the input inverter; read-data power-up | not exercised | the inverter form is the open flow's only (none in base.rbf); no read before the first write |
| DSP | operand bit order inside the 9-bit blocks and across them | confirmed | `dsp_a_bits` caught |
| DSP | product bit order | confirmed | `dsp_y_bits` caught |
| DSP | signedness, 18x18 (192 engine + srcgen's p10) | confirmed | `dsp_signed` caught |
| DSP | signedness, 27x27 (srcgen's p12, p14) | confirmed | live passes; `dsp27_signed` caught by live to step 224 (amplitude 30,000), **not** by test: scene 0's amplitude 2^15 and row gain 2^12 shift the 2^27 x B difference out of the used product bits |
| DSP | `DATA_INV` on constant (unrouted) bits | confirmed (run) | srcgen's zero-extended operands (X[17], Y[16..26]) |
| DSP | `DATA_INV` polarity on routed inputs; inverter before or after the input register | not exercised | no routed DSP input of base.rbf is inverted (0 `MISTRAL_NOT` on DSP inputs; Quartus inverts in LUTs) |
| DSP | input/output register power-up and enable | confirmed (run) | 14,001 decoded DSP registers in every engine and srcgen; power-up covered by `ff_powerup1` as a whole |
| MLAB | read address bit positions (A B C D F0), write address (F1 of ALMs 2 3 7 6 1) | confirmed | `mlab_raddr`, `mlab_waddr` caught |
| MLAB | address bit 4 (the material bank) | confirmed | the live scenario's material-table swaps pass; `mlab_raddr4` caught (in the FIFOs first) |
| MLAB | write data E0 top / E1 bottom | confirmed (run) | the per-lane kh/ke tables feed the engines' multipliers in every step |
| MLAB | asynchronous read | confirmed | `mlab_sync_read` caught |
| MLAB | read registers (548, the FIFOs) | confirmed | `mlab_rreg` caught |
| MLAB | contents layout (INIT), per-ALM read addresses | not exercised | no initial contents; Quartus shares the read address |
| PLL | output phases as the design sees them: HDMI_TX_CLK 180 degrees after the pixel clock | confirmed | the harness checks each HDMI_TX_CLK rising edge at 0.5 period; `pll_phase` caught. Frequencies: the decoded parameters equal the RTL's and drive the clocks; the 50 MHz / 74.25 MHz domains (I2C, status probe) behave as in the RTL clock for clock |
| FF | power-up 0 (Quartus), also of registers without reset | confirmed | `ff_powerup1` caught (the step count goes wrong at once). The RTL control's registers start at 0 too, and the two agree clock for clock, so no difference between Quartus's power-up and the RTL's 0 shows in this design |
| FF | asynchronous clear polarity (B5's fix) | confirmed | `ff_aclr_pol` caught: the hub never enumerates |
| Pads | inputs on `DATAIN.1` / HMC bypass | **fixed** (`src/asm/unfit.cc`) | KEY, SW, HDMI_TX_INT now decoded; `bs_unfit_pads` |
| Pads | I/O output registers (27 HDMI pins) | modelled from the pad keys (`prep.py`) | `pad_no_oreg` caught at the cycle level only (the frame itself shifts as a whole) |
| Pads | open drain with DATAOUT inverter (I2C) | modelled from the pad keys | `pad_od_inv0` caught: the ADV7513 init and status polls fail |
| JTAG | the decoded hub, the hard block cell | confirmed (run) | 2.2-3 M TCK cycles per live run through it: enumeration, 5,090 host frames, snapshots, probe reads, identical to the RTL control |


**Board (BRD, 30 Nov, docs/board.md 4.1):** of the rows above that the
decoded Quartus design did not exercise, these are now confirmed on silicon
with qcvFitter's own bitstreams: Yosys's `MISTRAL_M10K` write polarity,
read-during-write on the other port (one clock, old data),
`DATA_INV` on routed DSP inputs, the open-drain I2C pads (the ADV7513
answers), and the pads' inputs. Not on the board: MLAB contents and per-ALM
addresses, the I/O output registers (not readable back), the constant-0
M10K inverter.

## 5. Mutation checks

`mutate.py` changes one property and runs the `test` again (64 steps, with the
DDR trace), then compares it with the RTL control's run cycle by cycle. A
mutation is caught when `compare.py` or a harness check fails, or when the pins
or the DDR trace differ from the RTL. `mutate_all.sh` runs them all and
writes `mutations.txt`. Netlist mutations edit unfit's JSON (as if the decoder
were wrong); model mutations edit a copy of a simulation model; pad mutations
switch off one of `prep.py`'s pad readings.

| Mutation | What is flipped | Result (test unless noted) |
|---|---|---|
| m10k_we_inv | `WE_INV` 0 -> 1 on 329 RAM blocks | caught: fields differ |
| m10k_rdata / m10k_wdata | read / write lanes 0 and 1 swapped | caught (rdata: the DDR probe never passes) |
| m10k_raddr / m10k_rom_addr | read address bits 0 and 1 swapped (QCV_M10K / MISTRAL_M10K) | caught |
| m10k_outreg | output register removed (334 blocks) | caught |
| m10k_rdw_new | same-cycle read returns new data | **not caught**: not exercised |
| dsp_signed / dsp_a_bits / dsp_y_bits | 18x18: Y signedness; A bits 0/1; product bits 20/21 | caught |
| dsp27_signed | 27x27 X signedness | not caught by test (see section 4); **caught** by live to 224 |
| mlab_raddr / mlab_waddr / mlab_raddr4 | read / write address bits 0/1; read bits 3/4 | caught |
| mlab_rreg / mlab_sync_read | FIFO read registers bypassed; read made synchronous | caught |
| pll_phase | output 1 phase 6734 -> 0 ps | caught (phase check) |
| ff_aclr_pol / ff_powerup1 | clear active high; power-up 1 | caught |
| pad_no_oreg / pad_od_inv0 | I/O output registers left out; I2C inverter ignored | caught (no_oreg: cycle level only) |

Each took 3-14 minutes (a 5.5-minute rebuild plus the run); the whole set 3.8 hours.


## 6. Run time and memory

This host (shared, 16 cores), `ulimit -v 8000000`.

| Step | Time | Peak memory |
|---|---:|---:|
| `unfit base.rbf` | 10 s | |
| `prep.py unfit` (Yosys JSON -> Verilog, 37 MB) | 10 s | |
| Verilator build, decoded netlist (4 jobs; with or without `--threads 4`) | 5.5-6 min | 4.8 GB |
| Verilator build, RTL control | 10 s | 0.4 GB |
| Simulation speed, decoded netlist, 1 thread / 4 threads (`BITSIM_THREADS`, default 4 for decoded builds) | 12,000 / 33,000 pixel clocks/s | 50 MB |
| Simulation speed, RTL control | 480,000 pixel clocks/s | 40-60 MB |
| `test` 64 steps (7.4 M pixel clocks: start-up 1 M, two grant frames, two snapshots, status polls, one frame) | RTL 23 s; decoded 10 min (1 thread) | |
| `live` to 716 with stalls (130 M pixel clocks, exact event steps) | RTL 4.5 min; decoded 65 min (4 threads) | |
| `live` to 800 (142 M pixel clocks) | RTL 5 min; decoded 71 min (4 threads) | |

`--quantum 32` sends each event at the next multiple of 32 steps (a video
frame per 32 steps instead of up to 11 frames for a remainder): about a
quarter of the time, with the same frames and the model told the actual steps.
The exact scenario was run here, and the opt-in ctest runs it too.

## 7. ctest

`tests/bs.cmake`. Default (about a minute): `bs_unfit_pads`, `bs_rtl_status`,
`bs_rtl_test`. Opt-in with `QCV_BS=1`: `bs_rtl_live_716`, `bs_rtl_live_800`,
`bs_unfit_test` (about 10 min with the build), `bs_unfit_live_716`,
`bs_unfit_live_800` (an hour each). Mutations: `bitsim/mutate_all.sh` by hand
(each a rebuild). All skip without `base.rbf` or the yosys-slang plugin
(`$SLANG`, default the fpga-cpu-oss build), which only the RTL control's hub
generation needs.

## 8. Other commits

A commit's differences are data in `bitsim/commits/<commit>.json`: RTL file
list, files whose `` `ifndef VERILATOR`` guards hide the vendor IP, the DDR
model, the SLD nodes by (type, instance), the probe width and fields, the
host-link and snapshot formats, the switch encoding of steps per frame, the
expected status, the build ID. The harness reads the decoded netlist's pins
and cells, so a qcvFitter bitstream needs no change beyond its unfit files.
What the older commits need (G4's inventory):

| Commits | Needs |
|---|---|
| 3e99f5d, 018451f | as d204602 (same pins, HPS, nodes, probe 128); no source table, so the live scenario of the commit itself (its `live_scenario.py`, which run.py takes from the checkout); build ID placeholder (`gen/build_id.hex` fails there, G4) |
| 464b3d3, 4e11b2c, c4cd91c, 4beca2d, ba384c5 | no HPS: `hps: false`; the fields live in on-chip RAM, so `dump` must read them another way: through the live-view node only (snapshots, which these commits have) or a hierarchical dump of the field RAMs, which for a decoded netlist means reading M10K contents by block (B1's lane table); probe 80 bits with other fields; no `ddr_model`; `bs_top`'s soc_system instance absent (`BS_SOC` undefined, trace off) |
| 3742404 | as above without the snapshot node: only the host link (vJTAG instance 0) and the probe; the result check must come from the HDMI frame and the probe, or from M10K contents |
| 8703173 | **done (F2a, docs/flow.md 8.5)**: `commits/8703173.json`; fields read from the M10K blocks (`m10k_fields.py`), HDMI frame, probe; RTL control and qcvFitter's bitstream of the commit both pass `test` 64 steps |

Every commit has the same PLL, pins, `.sdc` and switch/LED meaning, so the
clocks, pads and stepping carry over unchanged.

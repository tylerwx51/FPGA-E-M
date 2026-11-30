# G1b: every fdtd2d commit fits

All ten commits now synthesize inside the limits with one entry point,
`tools/qcvFitter/synth/run.sh <tree> <out>`. The changes are all in the Yosys
flow (`synth/flow.sh`): a dual-clock M10K mapping, a true-dual-port M10K mapping
(both as a new cell, `QCV_M10K`), and small ROMs mapped to LUT logic. No design
source was edited.

## Result

| commit | ALUT halves (≤71,000) | M10K (≤553) | DSP blocks (≤112) | MLAB LABs (≤600) | QCV_M10K | FF | vendor cells (after) | fits | netlist sim |
|---|---|---|---|---|---|---|---|---|---|
| 8703173 | 91,292 → **56,291** | 479 → **479** | 97 → **97** | 0 → **0** | 0 | 79,431 → **73,250** | PLL outclk 2, SP 80/1 | yes | test PASS |
| 3742404 | 91,503 → **56,726** | 505 → **505** | 98 → **98** | 0 → **0** | 0 | 80,886 → **74,712** | PLL outclk 2, vJTAG u_vjtag ir 1, SP 80/1 | yes | test PASS, test-live PASS |
| 464b3d3 | 112,272 → **59,956** | 633 → **544** | 98 → **98** | 640 → **0** | 103 | 83,130 → **76,314** | PLL outclk 2, vJTAG u_vjtag ir 1, vJTAG u_snap_vjtag ir 2, SP 80/1 | yes | test PASS, test-live PASS |
| 4e11b2c | 112,272 → **59,956** | 633 → **544** | 98 → **98** | 640 → **0** | 103 | 83,130 → **76,314** | PLL outclk 2, vJTAG u_vjtag ir 1, vJTAG u_snap_vjtag ir 2, SP 80/1 | yes | test PASS, test-live PASS |
| c4cd91c | 112,272 → **59,956** | 633 → **544** | 98 → **98** | 640 → **0** | 103 | 83,130 → **76,314** | PLL outclk 2, vJTAG u_vjtag ir 1, vJTAG u_snap_vjtag ir 2, SP 80/1 | yes | test PASS, test-live PASS |
| 4beca2d | 112,355 → **59,925** | 634 → **545** | 98 → **98** | 832 → **192** | 103 | 83,412 → **76,596** | PLL outclk 2, vJTAG u_vjtag ir 1, vJTAG u_snap_vjtag ir 2, SP 80/1 | yes | test PASS, test-live PASS |
| ba384c5 | 112,850 → **60,471** | 634 → **545** | 98 → **98** | 832 → **192** | 103 | 83,678 → **76,862** | PLL outclk 2, vJTAG u_vjtag ir 1, vJTAG u_snap_vjtag ir 2, SP 80/1 | yes | test PASS, test-live PASS |
| 3e99f5d | 89,708 → **58,477** | 350 → **357** | 99 → **99** | 221 → **195** | 7 | 83,436 → **76,997** | PLL outclk 2, vJTAG u_vjtag ir 1, vJTAG u_snap_vjtag ir 2, SP 128/1, HPS 30 ports | yes | test PASS, test-live PASS |
| 018451f | 89,708 → **58,477** | 350 → **357** | 99 → **99** | 221 → **195** | 7 | 83,436 → **76,997** | PLL outclk 2, vJTAG u_vjtag ir 1, vJTAG u_snap_vjtag ir 2, SP 128/1, HPS 30 ports | yes | test PASS, test-live PASS |
| d204602 | 90,079 → **58,803** | 370 → **377** | 99 → **99** | 221 → **195** | 7 | 83,890 → **77,440** | PLL outclk 2, vJTAG u_vjtag ir 1, vJTAG u_snap_vjtag ir 2, SP 128/1, HPS 30 ports | yes | test PASS, test-live PASS |

Before: gates/G4/synth.sh FLOW=fixed (stock synth_intel_alm with the vendor-stub fix). After: tools/qcvFitter/synth/run.sh. ALUT halves = LUT + MISTRAL_ALUT_ARITH + MISTRAL_MLAB cells. DSP blocks = ceil(MUL18X18/2) + MUL27X27 + ceil(MUL9X9/3). MLAB LABs: 20 cells behind one write port and read address per LAB. QCV_M10K: M10K blocks in the new dual-clock / true-dual-port configurations (included in the M10K column).

(`table.md`, written by `run_all.sh`.)

Reproduce: `nix develop -c tools/qcvFitter/gates/G1b/run_all.sh [/tmp/qcv-g1b]`
(about 25 min on 16 cores; `SIM=1` adds the netlist simulations, `SKIP_BEFORE=1`
reuses the before runs). 4e11b2c and c4cd91c have the same RTL and generated
files as 464b3d3, and 018451f the same as 3e99f5d (G4), so their rows repeat.

The M10K margin on the live-view commits is small: 544–545 of 553. The ALUT
margin is wide: at most 60,471 of 71,000.

## What each change bought

Ablations: `run.sh` with one change switched off (`QCV_NO_DC=1`, `QCV_NO_TDP=1`,
`QCV_NO_ROMLUT=1`), against everything on. "G1 flow" is `run.sh` before this
package (G1's cmpconst/addlsb maps, stock memory mapping).

**464b3d3** (same as 4e11b2c, c4cd91c; 4beca2d and ba384c5 behave the same,
plus their 192 LABs of per-lane material tables):

| | halves | M10K | MLAB LABs |
|---|---:|---:|---:|
| G4 fixed flow (before) | 112,272 | 633 | 640 |
| G1 flow | 77,449 | 633 | 640 |
| G1b, all on | **59,956** | **544** | **0** |
| without dual-clock M10K | 79,203 (+19,247) | 505 (−39) | 640 |
| without TDP M10K | 60,560 (+604) | 608 (+64) | 0 |
| without ROM → LUT | 57,559 (−2,397) | 608 (+64) | 0 |

- **Dual-clock M10K** (snapshot RAM, 1024 × 384, written on pclk, read on TCK):
  12,288 MLAB cells (640 LABs) and 6,959 LUTs of read mux become 39 M10K in
  1024 × 10 mode. This matches `snap.sv`'s own header ("39 M10K"), i.e. what
  Quartus built.
- **TDP M10K** (display buffer, 1024 × 640, one read/write port for the core and
  the snapshot copy, one read port for video): memory_bram built one copy per
  read port, 2 × 64 blocks; one true-dual-port set is 64 blocks in 1024 × 10
  mode, 20 bits per port at most.
- **ROM → LUT** (`snap_code`, 64 copies of a 256 × 6 case ROM): each took a
  whole M10K. As logic they cost about 37 ALUT halves each. Without this the
  live-view commits need 608 M10K. Sharing identical ROMs would not be enough:
  two lanes per true-dual-port ROM still needs 32 blocks, 576 in all.

**d204602** (same for 3e99f5d, 018451f): 59,376 → **58,803** halves, 370 → 377
M10K, 221 → 195 MLAB LABs. `ram_dc` (64 × 256, pclk → TCK, the snapshot ring)
leaves 512 MLAB cells and their read mux (−61 LUTs) for 7 dual-clock M10K, as
in Quartus's fit (G4 RAM notes). Every other M10K is the same block as before,
cell for cell; the two `snap_code` ROMs were already logic there.

**8703173, 3742404**: no dual-clock RAM, no second read port, no small ROM;
G1's flow already fits them and G1b leaves them as they were (3742404: +27
halves from the changed pass order, 56,699 → 56,726).

The register-into-M10K/DSP option (G1: about 580 per engine) is not done. It
needs output registers on the M10K cells and input/output registers on the DSP
cells, i.e. new cell semantics on both, and it changes register count, not the
ALUT halves this gate measures. It stays with the fitter's prepack (K2/B3).

## For the fitter

### New cell: `QCV_M10K`

One M10K block. Made only where `MISTRAL_M10K` cannot describe the block:
RAMs with two clocks and RAMs with two read ports. Everything else is still
`MISTRAL_M10K` (stock `bram_m10k.txt`). Model and definition:
`synth/m10k_qcv_sim.v`; mapping: `synth/m10k_qcv.txt` (memory_libmap library)
and `synth/m10k_qcv_map.v`. In the JSON its module is a `blackbox` library
module, so the netlist reader currently sees it as `BLACKBOX`; it needs its own
`CellKind`.

Parameters:

| parameter | values | meaning |
|---|---|---|
| `TDP` | 0, 1 | 0: simple dual port, A writes, B reads. 1: true dual port, both ports read and write |
| `A_WIDTH`, `B_WIDTH` | 1, 2, 5, 10, 20, 40 (TDP: ≤ 20) | data width of each port (Mistral `A_DATA_WIDTH`, `B_DATA_WIDTH`) |
| `A_ABITS`, `B_ABITS` | 13, 12, 11, 10, 9, 8 | address width; follows the width (8192 × 1 … 256 × 40) |
| `SAME_CLOCK` | 0, 1 | 1: CLKA and CLKB are the same net. Informational |

Ports (per port X in A, B): `CLKX`, `X_ADDR[X_ABITS]`, `X_DIN[X_WIDTH]`,
`X_WE`, `X_RE`, `X_DOUT[X_WIDTH]`. In TDP=0 cells `A_RE` and `B_WE` are
constant 0, `B_DIN` is constant 0, `A_DOUT` is unconnected.

Behaviour, each port on its own clock's rising edge:
- **write:** if `X_WE`, `mem[X_ADDR] <= X_DIN`. **`X_WE` is active high in every
  width mode.** It is a logical enable; the assembler chooses the WREN pin and
  polarity per mode (see below).
- **read:** if `X_RE`, `X_DOUT <= mem[X_ADDR]`, or `X_DIN` when the same port
  writes in that cycle (new data, flow-through: Mistral `X_DATA_FLOW_THRU`).
  If `!X_RE`, `X_DOUT` holds (Mistral RDEN). `X_DOUT` is the block's read latch:
  one clock of latency, no output register (`X_OUTPUT_SEL = async`).
- **same clock, other port:** reading an address the other port writes in the
  same cycle returns the old data. **Two clocks:** undefined.
- **addressing:** one 10,240-bit array; word w of a port of width W is bits
  [w·W, w·W + W). (Every cell made so far has A_WIDTH = B_WIDTH.)
- **no initial contents:** memories with an init value still go to
  `MISTRAL_M10K`. No byte enables (both BYTEENABLE inputs all ones).

The two configurations that occur:

| where | count | config |
|---|---|---|
| snapshot RAM (464b3d3–ba384c5) | 39 per commit | TDP=0, 10/10, CLKA = pclk, CLKB = TCK |
| `ram_dc` snapshot ring (3e99f5d–d204602) | 7 per commit | TDP=0, 40/40 (256 × 40, 64 rows used), CLKA = pclk, CLKB = TCK |
| display buffer `u_disp` (464b3d3–ba384c5) | 64 per commit | TDP=1, 10/10, one clock (pclk); port A reads and writes, port B only reads (`B_WE` = 0) |

What the encoding needs (Mistral M10K names, `cyclonev_details.rst` M10K
tables): `TRUE_DUAL_PORT` per `TDP`; `A_DATA_WIDTH`/`B_DATA_WIDTH`; the two
clocks on two CLKIN inputs selected by the TOP/BOT clock muxes
(`TOP_CLK_SEL`, `BOT_CLK_SEL`, `*_INCLK_SEL`, `*_OUTCLK_SEL`); RDEN/WREN with
the `*_R_INV`/`*_W_INV` inverters; `*_DATA_FLOW_THRU` on the TDP ports.
Which Mistral side (TOP/BOT) is port A, and how the 40-bit SDP mode splits
data over the two 20-bit port buses, is for the assembler package to find on
a Quartus reference (the d204602 fit has 7 dual-clock blocks for `ram_dc`).

### Write-enable polarity (G1's finding, checked for the new mapping)

- **`MISTRAL_M10K` (unchanged):** `A1EN` in the netlist is **active low** in
  8192 × 1 … 512 × 20 modes and **active high** in 256 × 40 mode. That is what
  Yosys's `bram_m10k_map.v` produces ("Normal M10K configs use WREN[1], which is
  negative-true. However, 8x40-bit mode uses WREN[0], which is positive-true.");
  its own `mem_sim.v` model gets 256 × 40 wrong, and `synth/mem_sim_vl.v` is the
  corrected model all netlist simulations here use. The fitter must encode
  `A1EN` with this per-mode polarity.
- **`QCV_M10K` (new):** no inversion anywhere. libmap's `PORT_*_WR_EN` is
  active high, the map passes it straight to `X_WE`, and the model writes on
  `X_WE` = 1 in every mode, including the 40-bit ring. Checked in simulation
  (unit test and `make test-live` below). So the two cells differ: for the
  same hardware block, `MISTRAL_M10K.A1EN` already carries Yosys's per-mode
  inversion, `QCV_M10K.X_WE` carries none. The assembler applies the
  hardware polarity for `QCV_M10K` itself, per mode: by Yosys's comment, WREN
  is negative-true in the ≤ 20-bit modes and positive-true (WREN[0]) in the
  40-bit mode; Mistral's `TOP_W_INV`/`BOT_W_INV` bits are the knob. The one
  40-bit `QCV_M10K` configuration in use is the 7-block `ram_dc` ring.

The hardware polarities themselves remain as unverified as G1 left them: they
come from Yosys's comment, not from a bitstream.

### Other netlist facts

- Small ROMs (no write port, depth ≤ 256, width ≤ 8) are LUT logic now, never
  M10K.
- The netlist JSON has two more library modules (`QCV_M10K` and, as before,
  Yosys's MISTRAL cells).

## Function

### Netlist simulations (`synth/simcheck.sh`)

`simcheck.sh <tree> <out> [targets]` now works on any commit. It copies the
tree, synthesizes every module the commit's `sim/sim_top.sv` instantiates
(`fdtd_core`, the display buffer, `snap`, `video`, `host_regs`,
`jtag_frame_rx`; not the testbench's `ddr_model`) with the instance's
parameters and the full flow, builds `build/obj/Vsim_top` from the netlists,
the cell models and the commit's own `sim_top.sv`/`tb.cpp`, and runs the
commit's own Makefile recipe with `make -o build/obj/Vsim_top <target>`. So
`make test` and `make test-live` compare the netlist's fields and frames bit
for bit with the NumPy model exactly as they do for the RTL.

Run on **all ten** commits, every target the commit's Makefile has:

| commit | `make test` | `make test-live` | what the recipe checks |
|---|---|---|---|
| 8703173 | PASS | (no target) | 600 steps; Ez/Hx/Hy bit-exact, frame |
| 3742404 | PASS | PASS | + host frames over the simulated JTAG |
| 464b3d3, 4e11b2c, c4cd91c | PASS | PASS | + snapshot field/class read back over TDO (dual-clock M10K) |
| 4beca2d, ba384c5 | PASS | PASS | as 464b3d3, 800 steps live |
| 3e99f5d, 018451f, d204602 | PASS | PASS | live: 716 steps with `+ddr_stalls` and 800 without; snapshot ring (`ram_dc`, 40-bit dual-clock M10K) full and half resolution |

Wall time per commit is 20–60 min (Verilator needs ~8 min to build a tier-1
netlist; d204602's `test-live` runs 50 min). c4cd91c's two targets ran in two
calls (`sim-c4cd91c-test.txt`, `-live.txt`) because the first was stopped by a
time limit.

Two things differ from the board build and are worth knowing:
- Modules are synthesized one at a time, so the display buffer (`ram_tdp`)
  is synthesized with `we_b` as a live input: in simulation it is a TDP block
  with two writers (port B always gets 0 from the testbench). The real design
  ties `we_b` to 0. Both are TDP=1 `QCV_M10K`.
- Tier 1's testbench dumps the field RAMs by hierarchical name
  (`u_core.u_ez.mem`), which no netlist has. `simprep.py` adds a
  simulation-only shadow array per field RAM, written from the RAM's port
  wires (kept with `keep`). All reads, and so all field updates, go through the
  netlist's M10Ks; the shadow only records what the netlist writes.

The snapshot RAM's dual-clock path is exercised by `make test-live` from
464b3d3 on (the scenario takes snapshots and compares what comes out of TDO);
the TDP display buffer by `make test` (video frames) and `test-live`
(snapshot copies through port A). `ram_dc` (tier 2) is exercised by
d204602's `test-live`.

### Targeted test (`gates/G1b/unit/m10k_unit.sh`)

Three RTL memories (dual-clock 1024 × 384; TDP 1024 × 64 with one read/write and
one read port; TDP 1024 × 40 with two writers), each mapped by the same steps
as flow.sh and simulated beside its RTL in Icarus with random stimulus and
colliding addresses on the same clock: dual-clock 53,097 reads, TDP 60,000
cycles, TDP-two-writers 60,000 cycles, **0 mismatches**.

### Formal (`synth/equiv.sh`)

Unchanged in what it proves (G1's maps on every module except `fdtd_core`); it
now takes its source list from the `.qsf`. On d204602: all seven modules PASS,
0 unproven (fdtd_engine 3,374, fdtd_srcgen 1,431, video 341, snap 1,236,
jtag_frame_rx 1,242, host_regs 1,359, adv7513_init 133), the same counts as G1.
equiv.sh cuts RAMs out, so it does not cover the memory mapping; the two
simulations above do.

## Changes

- `synth/run.sh`: any tree. Top and RTL list from the `.qsf` via `prep.sh`
  (merged from `gates/G4/synth.sh`); prints `summary.py`'s acceptance numbers.
- `synth/prep.sh`: source list, `rom.sv` guard rename where it has one, a
  placeholder for a missing ROM init file (`gen/build_id.hex` at the HPS
  commits).
- `synth/flow.sh`: the three G1b steps around memory_bram, each with an
  off switch; `qcv_cells_lib` reads Yosys's cell library and `QCV_M10K` before
  the design (see the note in flow.sh: without the library read first,
  `opt -full` merged a stand-alone RAM's 64 M10Ks into none).
- `synth/m10k_qcv.txt`, `m10k_qcv_map.v`, `m10k_qcv_sim.v`: the new cell.
- `synth/summary.py`: acceptance numbers and vendor ports from a netlist.
- `synth/simcheck.sh`, `simprep.py`: netlist simulation of any commit.
- `synth/equiv.sh`, `engine.sh`: shared source list / cell library read.
- `gates/G1b/`: `run_all.sh`, `table.py`, `table.md`, `unit/`.

## Not verified

- `QCV_M10K` exists only in Yosys and in simulation. Whether Mistral can encode
  each configuration (in particular the TOP/BOT clock split for two clocks, and
  256 × 40 with two clocks) is for the M10K assembler package. Quartus builds
  the same blocks (snap.sv header; the d204602 fit's 7 for `ram_dc`).
- The netlist simulations use Yosys's cell models (plus the two corrected/new
  ones here), not hardware; bitsim and the board will tell.
- The new mapping is not in a formal check; the evidence is the simulations.
- Timing: the dual-clock blocks have TCK on the read side, as in Quartus; the
  `.sdc` already makes TCK asynchronous.

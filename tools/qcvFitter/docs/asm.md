# K6: `asm` and `unfit`

`qcvfitter asm` turns a placed and routed design into configuration bits;
`qcvfitter unfit` turns a configured bitstream back into qcvFitter's stage
files. The test of both is `asm(unfit(x)) == x` on Quartus bitstreams, plus
simulation of what `unfit` decodes. Code: `src/asm/`, `src/cmd/{asm,unfit}.cc`.
Tests: `tests/test_asm*.cc`, `tests/k6.cmake`, `tests/k6/`.

```
qcvfitter unfit <in.rbf> -o <prefix> [--pin calib.pin] [--no-verify]
    -> <prefix>.json .pack .place .route .bits
qcvfitter asm <netlist.json> <in.pack> <in.place> <in.route> [--bits f] [--qsf f] [--shell f]
              [--no-hints] [--no-verify] -o <out.rbf>
qcvfitter asm --compare <a.rbf> <b.rbf> [lines]     differing bits by G3 class
qcvfitter unfit --survey <rbf>                      non-default settings (development)
qcvfitter unfit --consts <uncompressed.rbf>         regenerates src/asm/devextra_tables.inc
```

## 1. Results (29 Nov)

### Round trips (`tests/k6/roundtrip.sh`, ctest `k6_roundtrip_*`)

Both files loaded through Mistral and compared bit by bit by G3 class
(a fabric logic, b routing, c I/O, d periphery, e unattributed).

| Design | a | b | c | d | e | unfit | asm |
|---|---:|---:|---:|---:|---:|---:|---:|
| calib1 | 0 | 0 | 0 | 1 | 7 | 4.0 s | 2.1 s |
| calib_logic | 0 | 0 | 0 | 1 | 11 | 4.2 s | 2.0 s |
| calib_arith | 0 | 0 | 0 | 1 | 10 | 4.1 s | 2.1 s |
| fdtd2d (`hw/fdtd2d/build/qfit-base/base.rbf`) | 0 | 0 | 0 | 0 | 0 | 7.5 s | 4.3 s |

Wall times of the commands on this host: each loads the device model (about
1.5 s); unfit also assembles its own output once (the self-check), asm also
runs the design-rule checks. The differences in the
calibration designs are the two any uncompressed output of a compressed
source has: `OPT.COMPRESSION_DIS` (class d, 1 bit; asm always writes
uncompressed, G3) and option-RAM strip 5 bits 22-39 (class e; a field of
the compressed stream, constant `abaacd803f` in uncompressed files, G3
section 4.3). The full design is uncompressed and comes back identical in
every class, the option RAM included.

### What the files carry

| Design | LABs | ALMs | LUTs | adder bits | registers | pads | clock buffers | opaque blocks | hints | x.dc | raw bits |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| calib1 | 308 | 2190 | 1823 | 1471 | 2294 | 17 | 1 | 0 | 277 | 0 | 0 |
| calib_logic | 55 | 370 | 467 | 0 | 405 | 17 | 1 | 1 | 65 | 0 | 0 |
| calib_arith | 309 | 2324 | 1550 | 2308 | 2749 | 17 | 1 | 1 | 312 | 0 | 0 |
| fdtd2d | 3878 | 37073 | 34389 | 28802 | 57818 | 120 | 4 | 724 | 850 | 3 | 4 |

- **Hints** (section 4) are physical choices the logic does not fix. In the
  calibration designs they are all `xSCLR_DIS`/`SCLR_DIS`/`SLOAD_EN` of
  halves and LABs where no register uses the clear.
- **Opaque blocks** in fdtd2d: 344 M10K, 112 DSP, 224 MLAB (memory mode),
  2 FPLL, 1 each of HPS_BOOT, HPS_DBG_APB, HPS_FPGA2SDRAM, CTRL (JTAG), HMC,
  DLL, TERM, CMUXHG, CMUXVG; 6 DQS16, 2 LVL, 2 SERPAR and 22 GPIO blocks
  (the HPS DDR3 shell and block-wide pad settings); 1 LAB holding settings
  but no logic. The calibration designs each have one LAB/MLAB with leftover
  settings and no logic.
- **Raw bits**: 4, all `GPIO(89,44/51/58/65).LVDS_BUFFER_USED` in the DDR3
  shell. Mistral reads that multi-bit bool as "any bit set" and writes all
  its bits; Quartus sets one.
- **Notes** (fdtd2d): 27 pads use I/O registers or ports beyond
  DATAOUT.0/OEIN/DATAIN.0 (the HDMI outputs registered in the I/O cell). They
  are a `GPIO` pad block with their options as raw keys; the netlist shows
  them as a plain `MISTRAL_OB` of the DATAOUT net, without the register.

### The decoded logic is right (`tests/k6/sim_calib.sh`, ctest `k6_sim_*`)

The unfit netlist, converted to Verilog by Yosys and simulated with
iverilog and Yosys's cell models (`intel_alm/common/{alm,dff,misc}_sim.v`),
against the RTL (`tests/designs/*/calib.v`), free-running clock, all 16
outputs compared after every rising edge:

| Design | cycles | differing | cycles where the outputs change |
|---|---:|---:|---:|
| calib1 | 2000 | 0 | 1999 |
| calib_logic | 2000 | 0 | 1999 |
| calib_arith | 2000 | 0 | 1999 |

Port names come from `calib.pin` (`--pin`). Registers power up at 0 in the
cell model as in the device; the RTL's non-zero initial values come out of
Quartus's inverted registers, which the decoded LUTs reproduce.

### An edit survives (`tests/k6/edit_test.sh`, ctest `k6_edit_calib1`)

`edit_luts.py` inverts three LUTs that feed registers driving pins, as
`t.mask`/`b.mask` keys in the `.pack` (the netlist file stays as unfit wrote
it), and the same edit in a copy of the netlist (the prediction). Assembling
the edited `.pack` changes exactly those three LUT masks (192 CRAM bits, 64
per mask; nothing else). The edited bitstream, decoded again, simulates
identically to the prediction for 1000 cycles (0 differing) and differs
from the RTL in all 1000.

### Not from Quartus's bits (`tests/test_asm_handmade.cc`, ctest `asm_handmade`, `k6_handmade_sim`)

A 4-bit counter written in the test as netlist, `.pack` and `.place` (two
ALMs with 5-LUT pairs and registers, a clock pin through `CMUXVG.42.0`
output 1, four output pads), routed with qfit's A* router on an empty device,
assembled with no side file and no hints, decoded again: unfit finds the
same 4 LUTs, 4 registers, 5 pads and 1 clock buffer, needs no hint (the
encoder's own choices), and the decoded netlist simulates like the counter
RTL for 200 cycles.

### Design rules (`src/asm/drc.h`)

`asm` runs `drc_route` and `drc_config` on every result. calib1: 0
violations. fdtd2d: 0 routing violations; 6 configuration findings, all
MLAB inputs fed from top-row `GIN.20/32.80.*` wires whose driver Mistral
does not map (HPS outputs; the same in Quartus's file).

## 2. How unfit works

1. Load the bitstream into Mistral; recover every routed net with qfit's
   `PhysNetlist::extract` (a forest of active mux links); read every block
   mux, inverter and the option RAM.
2. **LABs** (`src/asm/lab.h`) are read into typed fields, one per Mistral
   mux. A LAB with memory-mode ALMs (`TMODE/BMODE` = ram/rom) or unmodelled
   non-default muxes is opaque.
3. **Logical nets.** A physical net is identified by its driver: an ALM
   output port carries the LUT/adder output of its half or register 0/1 (by
   `xDFFk`), a pad's DATAIN.0, a clock mux output, an opaque block port. The
   physical nets with the same source form one logical net, with one routing
   tree per physical driver: e.g. register 1 of a half leaves through FFx1
   (general routing) and FFx1L (local lines), two roots of one net.
4. **LAB decode** (`decode_lab`, `src/asm/labcodec.cc`): for every used
   half, the LUT output as a function of the nets on the routed pins and the
   register feedback, by enumeration over the physical evaluation (`lab.cc`,
   qfit's calibrated semantics), reduced to its support. Adders: q0/q1 read
   directly from the mask; carry and share chains; registers with their
   clock, enable, clears, load (section 3).
5. **Pads, clock buffers, opaque blocks** (section 5).
6. **Self-check.** Every LAB is encoded again from the decoded logic and
   compared mux by mux with the source. A difference in a setting the logic
   fixes is a problem (none remain); a difference in a free setting becomes
   a hint; LUT-mask differences in bits no used output reads become an
   `x.dc.<alm>` key. Then the whole set of files is assembled in memory, and
   bits of opaque blocks that still differ become raw bits in the side file.
7. Write the netlist (Yosys JSON; read back with `read_yosys_json` to take
   its hash and to check that every `.route` net is a netlist net), `.pack`,
   `.place`, `.route`, `.bits`.

Netlist cells use `synth_intel_alm`'s types and ports: `MISTRAL_ALUT2..6`,
`MISTRAL_ALUT_ARITH`, `MISTRAL_FF`, `MISTRAL_NOT`, `MISTRAL_IB/OB/IO`,
`MISTRAL_CLKBUF`; opaque blocks are `QCV_OPAQUE_<BT>` cells whose ports are
the Mistral ports in use (`PORT[.b<bindex>]`, bit = pindex). Names:
`a<x>_<y>_<alm>.t|b.lut|arith|ff0|ff1|share`, nets `a<x>_<y>_<alm>.t|b[.q0|.q1|.co|.sh]`,
`l<x>_<y>.n<k>` for inverted control signals, `clk_<CMUX>_<x>_<y>_<k>` for
clock buffer outputs, top-level ports by the `.pin` file or `PIN_<ball>`.

How each physical feature becomes cells:

| Physical | Netlist |
|---|---|
| a half's LUT output, up to 6 inputs | `MISTRAL_ALUT<n>` (n < 2 padded with constant inputs); a 6-input function with the other half unused goes in slot `lut6` |
| two 6-input functions in one ALM (same mask, five shared inputs, own F) | two `MISTRAL_ALUT6`, slots `t.lut` and `b.lut` |
| a 7-input (extended LUT) output | `MISTRAL_ALUT3` mux in the slot, two absorbed `MISTRAL_ALUT6` cofactors (`.lut.c0/.c1`) |
| an adder half | `MISTRAL_ALUT_ARITH`: A B C = physical A B and own P, D0 = TA source (own E, own register, or the other P), D1 = own F; CI/CO nets along the chain |
| shared arithmetic (SHARE) | the half's D1 is the share-in, LUT1 = `00ff` (q1 = !D1); the share-out is an absorbed `MISTRAL_ALUT4` over the half's A B C D0 |
| a register | `MISTRAL_FF`; an inverted clock/enable/clear/load line is a `MISTRAL_NOT` (one per LAB and net, absorbed by the LAB's first ALM) |
| an unrouted LUT input | constant 1 (it reads physical 0) |
| an unrouted DATAIN line | constant 0 |

## 3. ALM and LAB: what the bits can express

This is the reference the prepack/packer legality rules are checked against
(formats.md section 3 and its open questions 4 and 5 point here).

**Inputs.** An ALM has eight inputs A B C D E0 F0 E1 F1. A and B are shared
by both halves; C is the top half's private input ("own P"), D the bottom's;
E0/F0 belong to the top half, E1/F1 to the bottom. A net may reach several
pins of one ALM. Physically a LUT input reads the complement of the net and
a LUT output is the complement of the stored mask bit; an unrouted pin reads
physical 0 (logical 1).

**LUT arrangements** (`TMODE`/`BMODE` per half, qfit's decode):

| Half mode | TA (4th sub-LUT address bit) | TS (which half's sub-LUT pair the output reads) |
|---|---|---|
| `e` (e_0/e_1) | own E | own half |
| `fb` (f_0/f_1) | own register (x_FEEDBACK_SEL picks FF0/FF1) | own half |
| `pe` (d_e/c_e, default) | other half's P | own E |
| `pfb` (d_f/c_f) | other half's P | own register |

Each half's output is `F ? v[TS] : u[TS]`, with u/v the two 16-bit sub-LUTs
of half TS addressed by (A, B, that half's P, that half's TA). What one ALM
can hold, by consequence:

- **One 6-input function** of A B C D E0 F0 (top output) or A B C D E1 F1
  (bottom output): both halves `pe`.
- **Two functions of up to 5 inputs** sharing A and B: top f(A, B, C, E0, F0),
  bottom g(A, B, D, E1, F1), both halves `e`. Either may replace its E input
  by its own register (`fb`).
- **Two 6-input functions** only when they are the same table of
  (A, B, C, D, E) differing in F (`pe`/`pe`, E0 and E1 carrying the same net).
- **A 7-input function** in one half when the other is unused
  (`pe`/`e`: top = E0 ? u1(A, B, D, E1, F0) : u0(A, B, C, D, F0)).
- **Two adder bits** (`ARITH_SEL` = adder): per half q0 over (A, B, own P,
  TA) and q1 over (A, B, own P, own F); sum = q0 + !q1 + carry. A and B are
  shared, so two adder bits in one ALM share two of their three common
  inputs. With `SHARE`, q1 is replaced by the share-in and the second sub-LUT
  is the share-out (three-input adder trees).
- An ALM is LUT mode or adder mode as a whole.

**Registers.** Four per ALM: FF0 and FF1 in each half.

- Data: register f of half h takes the half's LUT/adder output, or the
  half's register pin when `xPKREG(1-f)` is set ("packed"). The pin is E0 or
  F1 for the top half and E1 or F0 for the bottom (`xEF_SEL`), one choice per
  half: two packed registers of one half take the same pin net.
- Outputs: FF0 drives port FFx0 (general routing); FF1 drives FFx1 (general)
  and FFx1L (the LAB's local lines). Each port can carry the half's LUT/adder
  output instead (`xDFFk` = nlut).
- **Pairing:** `TCLK_SEL` (top half's setting) drives top FF0 and bottom FF1,
  `BCLK_SEL` drives top FF1 and bottom FF0. Registers T0+B1 must share one
  LAB clock line (clock and enable), and so must T1+B0. The async-clear line
  select `xCLR_SEL` is assumed to pair the same way (not calibrated).
- Per half and shared by its two registers: `xSLOAD_EN`, `xSCLR_DIS`.
- Synchronous clear acts on a register only when the half's `xSCLR_DIS` is
  clear and (`xSLOAD_EN` is set or the register is packed); synchronous load
  needs `xSLOAD_EN`, and loads the half's register pin (so `SDATA` must be the
  net on that pin). A register on the LUT path that needs a clear but no
  load gets `xSLOAD_EN` with the LAB's load disabled.

**LAB control** (shared by the 10 ALMs): two clock inputs `CLKIN.0/1`
(global clock network), four data lines `DATAIN.0-3` from general routing,
two global clears `ACLR.0/1`.

| Signal | Source | Polarity |
|---|---|---|
| clock line k (0-2) | A = CLKIN.0 or DATAIN.0 (`CLKA_SEL`), B = CLKIN.1 or DATAIN.1 (`CLKB_SEL`); line takes B when `CLKk_INV` is set | inverted when `CLKk_SEL` = clkb (Mistral's two names are swapped, qfit calibration) |
| enable of line 0 / 1 / 2 | DATAIN.2 / DATAIN.3 / DATAIN.0; always on when `ENk_EN` is clear | inverted when `ENk_NINV` is set |
| synchronous clear | DATAIN.3 or DATAIN.1 (`SCLR_SEL`); off when `SCLR_DIS` | `SCLR_INV` |
| synchronous load | DATAIN.1 or DATAIN.2 (`SLOAD_SEL`); never when `SLOAD_EN` is clear | `SLOAD_INV` |
| async clear line 0 / 1 | DATAIN.3 / DATAIN.2, or global ACLR.0 / ACLR.1 (`ACLRj_SEL`) | `ACLRj_INV`: clear while (line ^ INV) is 0 (settled twice, independently: on the SLD hub of base.rbf, docs/jtag.md, and on ddr_test, docs/flow.md 6) |

So one LAB has at most three (clock, enable) combinations, at most two
clock nets plus two from DATAIN.0/1, one synchronous clear and one
synchronous load signal, two async clears, and its four DATAIN lines are
shared by all of these. An enable fixes the clock line it can use (the line
whose enable comes from the DATAIN carrying it).

**Carry chains** run ALM 0 -> 9 within a LAB in two blocks of five, then on
to ALM 0 of the LAB below (y - 1). The carry into ALM 0 is cut unless
`TTO_DIS`, into ALM 5 unless `BTO_DIS` (qfit calibration). **Carry bypass**
(`BYPASS_DIS` clear, found here on fdtd2d): in a LAB, the carry entering the
LAB goes straight to ALM 5 (with `BTO_DIS`), skipping ALMs 0-4, which then
hold other logic (37 chains in fdtd2d); in an MLAB, the LAB's carry out is
ALM 4's, skipping ALMs 5-9 (62 chains). A chain may start mid-block: its
first half is then a carry initialiser whose carry out does not depend on
its carry in, and its CI is constant 0 in the netlist.

## 4. Choices the logic leaves open: canonical rules and hints

The encoder (`encode_lab`) must reproduce Quartus where the logic does not
decide. The rules below were measured on the four reference bitstreams; with
them, the calibration designs need no hint except for don't-care clear/load
enables.

- **LUT arrangement**: a search over the 16 (top, bottom) mode pairs for
  one that realises every used output on the routed pins. Order: both
  halves used, or an adder: 5-LUT halves first (`e`/`fb`); one half used: the
  6-LUT arrangement (`pe`) first, except a one-input buffer or the constant 1,
  which Quartus puts in `e`/`e`; an ALM with registers only: `e`/`e`. A half
  reads its own register through FB (`fb`/`pfb` first) when the register is
  fed by that half and its net is not on one of the half's private pins
  (C/D, own E, own F).
- **Don't-care mask bits**: a half in `e`/`fb` mode and an adder half hold
  their function as if each input were read from one pin only (own P, then
  own E/TA, then own F, then B, then A); `pe`/`pfb` halves and unused halves
  are 0.
- **Registers**: an unused register of a used ALM gets `xPKREG` set; a
  half without a clear gets `xSCLR_DIS`.
- **Clock lines**: lines with an enable go where their DATAIN puts them;
  the others take the free lines in order of first use; unused lines select
  the other clock source than the first used line.
- **Async clear**: line 0 not used by a clear selects the global ACLR.0
  (`ACLR0_SEL` = aclr0), unused, when the LAB has registers (ddr_test); a
  half without registers of its own xCLR_SEL pairing takes the other half's
  line (INT, docs/flow.md 6).

**Hints** record Quartus's choice where it differs: `.pack` keys
`x.h.<MUX>[.<alm>]=<value>` on the LAB's first ALM object, and
`x.dc.<alm>=<hex>` for don't-care mask bits. The encoder marks every setting
it considers free; asm applies a hint only to a free setting (others are
reported and ignored), mode hints (`TMODE`, `BMODE`, `x_FEEDBACK_SEL`) are
tried first by the arrangement search and used only if they realise the
logic, and `x.dc` only touches don't-care bits. After hints asm decodes the
encoded LAB again and compares it with the logic it was asked for (`compare_logic`);
any difference is an error. So a hint can change bits but never logic, and
an edit to a LUT keeps working with the old hints in place (section 1).

Hints left in fdtd2d: free clear/load enables (`SCLR_DIS` 289, `xSCLR_DIS`
309, `SLOAD_EN` 83), clock-line numbering in LABs with two or more lines
without enable (`xCLK_SEL`, `CLKk_*`, 75; Quartus's order there is not a
function of the logic), clear-line choice for registers without a clear
(`xCLR_SEL`, `ACLR1_SEL`, 49), 7 LUT arrangements, 13 `TEF_SEL` and 4
`xPKREG` of registers whose pin choice is free.

## 5. I/O pads, clock buffers, opaque blocks

**Pads.** A used pad is a `GPIO` block (`pad=` its `MISTRAL_IB/OB/IO` cell)
on site `GPIO.x.y.<pad>`. Output data is the route pin `GPIO.x.y.z:DATAOUT.0`,
or for pads in a hard-memory-controller bank the HMC bypass port
(`HMC.25.0:IOINTDQDOUT.n` and similar); input data leaves on DATAIN.0. Options
that a 3.3-V LVTTL pad gets without keys (from the calibration bitstreams):

| Pad | Options |
|---|---|
| any used pad | GPIO `USE_WEAK_PULLUP` = 0 |
| output | GPIO `DRIVE_STRENGTH` = V3P3_LVTTL_16MA_LVCMOS_2MA, `IOCSR_STD` = DIS; DQS16 `RB_T9_SEL_EREG_CFF_DELAY` = 0x1f in the pad's slot; inverters on `OEIN.0` = 1 and `OEIN.1` = 0 (output always enabled), on the HMC port when the pad is behind the HMC |

Anything else is a key on the pad block: `x.io.<MUX>=<value>` (GPIO, the
pad's index), `x.dqs.<MUX>=<value>` (DQS16, the pad's slot),
`x.inv.<PORT>=0|1`, `default` meaning Mistral's default. With `--qsf`, asm
checks pad locations and refuses other I/O standards without keys.

DQS16 slots (`Periph::dqs16_slot`): a DQS16 holds per-pad settings for four
GPIO blocks, index = 4 kb + pad; kb = 2 is the GPIO block at the DQS16's own
coordinate, the others its neighbours in GPIO-block order along the edge
(bottom edge: kb 3 = previous lower x, kb 1, 0 = the next two higher x;
right edge: kb 1, 0 = the two below, kb 3 = the one above). Top and left
edges are assumed by symmetry (no reference pin there).

**Clock buffers.** A `MISTRAL_CLKBUF` is a block of type CMUXHG, CMUXVG,
CMUXCR, CMUXHR or CMUXVR on site `<BT>.x.y.<k>`, k = the clock mux output
(0-3 for HG/VG, 0-5 CR, 0-11 HR, 0-19 VR). Its input is told by the input
net's pin line on that block: `CLKPIN.n` (a dedicated clock pin: the pad's
net has no routing nodes, only this pin line), `CLKIN.n` (routed through the
DCMUX nodes, ordinary routing) or `PLLIN.n` (dedicated from a PLL output).
asm sets `INPUT_SEL[k]` to the entry of Mistral's link table for that input.
Other per-output settings are `x.cm.<MUX>` keys. The global or regional
clock tree is an ordinary `.route` net rooted at the mux output (`GCLK`/
`RCLK` node of `CLKOUT.k`), down to TCLK nodes and LAB `CLKIN` pins.

**Opaque blocks.** Every block unfit does not decode (M10K, DSP, MLAB memory,
FPLL, HPS_*, CTRL, DLL, LVL, TERM, SERPAR, HMC, DQS16 and GPIO settings not
tied to a used pad, clock-mux settings without a buffer, LABs holding only
settings) becomes `block <BT>_<x>_<y> <BT> [cell=<c>] x.opaque=1`. Its ports
in use are ports of a `QCV_OPAQUE_<BT>` netlist cell, so nets stay connected
(no cell when it has none). Its non-default mux settings, inverters on its
inputs, the MLAB memory bit (G3 class e, `= !RAM_DIS`) and raw bits are in
the side file `.bits` (formats.md), named by the `.pack`'s `meta bits` line.
Raw bits are absolute positions, so a block that has them cannot move.

## 6. How asm works

1. `cv.clear()` (Mistral's defaults: every mux at its default, forced-1
   bits, default inverters), then the constant bits no Mistral table owns
   (60 + 60 peripheral-RAM bits in strips 5 and 12, the same in every Quartus
   file, G3) and the option RAM of an uncompressed Quartus file of this
   device (`devextra_tables.inc`, from `base.rbf`); with a side file, its
   option RAM instead.
2. Routing: every node of every net selects its parent (`try_link`; a node
   whose mux cannot select it is an error).
3. LABs: logic from the `.pack` ALMs and their cells (absorbed LUTs composed
   in; constant and unused inputs folded), pins and roots from the `.route`,
   `encode_lab`, hints, self-check, write.
4. Pads, clock buffers, opaque blocks (section 5).
5. `drc_route` and `drc_config` (reported), then `rbf_save` with
   `COMPRESSION_DIS` set and the uncompressed option field (G3: Mistral's
   compressed output differs from Quartus's; framing, CRCs and the EDCRC
   words are Mistral's).

`--shell` copies the HPS/DDR shell image (H1, docs/hps.md). unfit of a
bitstream with the HPS configured writes `<prefix>.shell` and a `soc_system`
cell instead of opaque HPS/DDR blocks; the `.pack`'s `meta shell` names that
file, and a design with `soc_system` and no shell is refused.

## 7. Limits and open points

- Async clears: polarity settled independently on the SLD hub in base.rbf
  (docs/jtag.md) and on ddr_test (docs/flow.md 6); the pairing of xCLR_SEL
  with registers is still not calibrated.
- Pads with I/O registers (27 in fdtd2d) are carried as raw options; the
  netlist omits the I/O register.
- MLAB memory, M10K, DSP, PLL: cells (B1-B4: [m10k.md](m10k.md),
  [mlab.md](mlab.md), [dsp.md](dsp.md), [pll.md](pll.md)); HPS: opaque (H2).
- `drc_config` cannot name the driver of some HPS-side wires (Mistral's
  HPS_CLOCKS mapping is incomplete), so those inputs are reported.
- The 7-input LUT and the two-6-LUT ALM come from the reference designs;
  the packer should produce them only in the forms of section 3.

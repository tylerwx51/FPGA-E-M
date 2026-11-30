# INT: the flow end to end (`qcvfitter build`, `drc`, `bitsim`)

Work package INT makes the stages work together on designs that never went
through Quartus, and proves the result: every design below goes RTL → Yosys →
`qcvfitter build` → `.rbf`, passes `drc`, is decoded again by `unfit` and
simulated against its RTL (`bitsim`), and `unfit` + `asm` of the produced
bitstream give it back byte for byte. Code: `src/cmd/{build,drc,bitsim}.cc`,
`src/flow/` (`physmap` physical endpoints, `drc_gate` rules). Tests:
`tests/int.cmake`, `tests/int/`, `tests/test_int.cc`, designs in
`tests/designs/`.

```
qcvfitter build <netlist.json> --qsf f --sdc f -o <outdir> [--name N] [--seed N] [--threads N]
                [--pins quartus.pin] [--io-banks B,..] [--lab-inputs N] [--place-opt "ARGS"] [--route-opt "ARGS"]
                [--allow-timing-fail]
qcvfitter drc <in.rbf> --qsf f [--netlist j] [--pins quartus.pin] [--route f] [--sta f]
              [--allow-timing-fail] [--compressed-ok] [-o report]
qcvfitter bitsim <in.rbf> --rtl <dir|a.v,b.v> --sdc f [--pins f.pin] [--top T] [--cycles N] [--seed S] [-o workdir]
nix develop -c tools/qcvFitter/tests/int/rtl2rbf.sh <design-dir> <out-dir> [build options]   # RTL -> .rbf
tools/qcvFitter/tests/int/e2e.sh <qcvfitter> <design-dir> <work> <seed> <cycles> [build options]
python3 tools/qcvFitter/tests/int/quality.py <qcvfitter> build/tests/int > table.md          # section 2
```

`build` runs, in one process, stopping at the first stage that fails (its
exit code, and `report.txt` says which stage):

1. `prepack` (`<name>.pack`)
2. `place` (`<name>.place`), clock buffers left unplaced (`--skip-type CMUXHG,CMUXVG`)
3. clock buffers: each `MISTRAL_CLKBUF` on a global clock mux output its pad
   reaches through a dedicated clock input (`CLKPIN`), or, for a clock from
   logic, one with a `CLKIN` input (`flow::place_clock_buffers`); a
   Quartus-style `<name>.pin` (ports by ball) for `unfit --pin`
4. `route` from netlist + `.pack` + `.place` (`<name>.route`, `--check`, `--hot 1`)
5. `sta` (`<name>.sta`, `<name>.sta.rpt`)
6. `asm` (`<name>.rbf`; its own decode-and-compare self-check on every LAB)
7. `drc` (`<name>.drc`)

Defaults that differ from the stages' own: `--lab-inputs 36` (section 3.2),
router `--hot 1`. `report.txt` has run time and peak memory per stage.

## 1. What passes (30 Nov)

Each line is a ctest (`tests/int.cmake`): build (drc included), bitsim for
2,000 cycles of the first clock with every output compared after every rising
edge, and the byte-for-byte round trip. "Changes" is the number of cycles in
which the outputs changed (the comparison proves something only if they do).

| Design | Seeds | Cycles differing | Changes (seed 1) | drc | Round trip |
|---|---|---:|---:|---|---|
| `counter_leds` | 1 | 0 | 1999 | pass | identical |
| `sync_ctl` | 1 | 0 | 766 | pass | identical |
| `async_rst` | 1 | 0 | 874 | pass | identical |
| `two_clocks` | 1 | 0 | 1999 | pass | identical |
| `wide_lut` | 1 | 0 | 1977 | pass | identical |
| `comb_path` | 1 | 0 | 1999 | pass | identical |
| `calib1` | 1, 2, 3 | 0, 0, 0 | 1999 | pass | identical |
| `calib_logic` | 1, 2, 3 | 0, 0, 0 | 1999 | pass | identical |
| `calib_arith` | 1, 2, 3 | 0, 0, 0 | 1999 | pass | identical |

Plus `int_drc_negative` (12 of 12), `int_drc_quartus_calib1`, `int_drc_quartus_calib_logic`, `int_roundtrip_H` (ddr_test), `int_roundtrip_A`, `int_roundtrip_C`.

Designs (`tests/designs/<name>/`, pins and I/O standards from
`hw/fdtd2d/fdtd2d.qsf`, all 3.3-V LVTTL):

| Design | What it covers |
|---|---|
| `counter_leds` | 26-bit counter on `FPGA_CLK1_50`, `LED[7:4]` = bits 25..22 (visible blink), `LED[3:0]` = bits 3..0 |
| `sync_ctl` | synchronous clear (`KEY`), clock enable and load (`SW`): Yosys maps clear to SCLR, enable to ENA; load becomes LUT logic (Yosys emits no SLOAD) |
| `async_rst` | asynchronous reset from a pin (`KEY[0]`): a counter cleared and a shift register preset (inverted register) |
| `two_clocks` | two clock pins (`FPGA_CLK1_50`, `FPGA_CLK2_50`) on two global networks, and a register on the falling edge |
| `wide_lut` | 8:1 mux (11 inputs), 10-bit parity, 12-bit compare, 7-input majority, registered |
| `comb_path` | combinational paths from pins (`SW`, `KEY`) to pins (`LED[5:0]`), plus a registered pair |
| `calib1`, `calib_logic`, `calib_arith` | qfit's calibration designs (about 2,000 / 270 / 2,500 ALMs, long carry chains), on `tests/int/calib_board.qsf` |

Block designs (M10K, DSP, PLL, JTAG, I/O registers, open drain) and commit
8703173: section 8.

## 2. Quality against Quartus (calibration designs, same RTL)

Ours: seeds 1-3 of the ctests above, on board pins (Quartus placed `q_out` on
pads of its choice). Quartus: its fit report (ALMs needed, LABs) and its
bitstream decoded by `unfit` (ALMs and LABs with logic, routing nodes in the
bits); worst setup slack from our `sta` on Quartus's placement and routing and
from Quartus's own timing summary (slow 1100 mV corner, 20 ns clock). Our
netlist is Yosys's, not Quartus's: calib_arith has 2,796 adder bits where
Quartus has 2,330 adder halves (docs/alm.md 7).

| Design | Fit | ALMs | LABs | Routing nodes | Worst setup slack, our sta (ns) | Quartus's own (ns) |
|---|---|---:|---:|---:|---:|---:|
| calib1 | ours, seed 1 | 2019 | 374 | 43760 | 3.679 | – |
| calib1 | ours, seed 2 | 2019 | 373 | 43714 | 3.424 | – |
| calib1 | ours, seed 3 | 2019 | 373 | 43306 | 4.397 | – |
| calib1 | Quartus (report / bits) | 1944 / 2190 | 308 / 308 | 33536 | 9.519 | 9.450 |
| calib_logic | ours, seed 1 | 270 | 47 | 6807 | 13.257 | – |
| calib_logic | ours, seed 2 | 270 | 49 | 6757 | 12.876 | – |
| calib_logic | ours, seed 3 | 270 | 46 | 6743 | 13.423 | – |
| calib_logic | Quartus (report / bits) | 295 / 370 | 55 / 55 | 6159 | 14.676 | 14.682 |
| calib_arith | ours, seed 1 | 2565 | 502 | 51252 | 4.786 | – |
| calib_arith | ours, seed 2 | 2565 | 493 | 51146 | 5.563 | – |
| calib_arith | ours, seed 3 | 2565 | 487 | 50901 | 5.686 | – |
| calib_arith | Quartus (report / bits) | 2114 / 2324 | 309 / 309 | 35764 | 7.168 | 7.376 |

Run time per stage (s, shared desktop, 4 threads; each stage that loads the
device model pays about 1.4 s for it):

| Design | Seed | yosys | prepack | place | clocks | route | sta | asm | drc | total (build) | router iterations |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| calib1 | 1 | 5.1 | 0.2 | 3.1 | 1.4 | 2.8 | 1.6 | 2.1 | 11.5 | 22.7 | 7 |
| calib1 | 2 | 5.1 | 0.2 | 3.2 | 1.4 | 2.8 | 1.6 | 2.0 | 11.4 | 22.6 | 7 |
| calib1 | 3 | 5.0 | 0.2 | 3.1 | 1.4 | 2.8 | 1.6 | 2.0 | 11.6 | 22.7 | 8 |
| calib_logic | 1 | 0.8 | 0.0 | 1.6 | 1.4 | 2.3 | 1.5 | 1.9 | 11.4 | 20.2 | 6 |
| calib_logic | 2 | 0.8 | 0.0 | 1.5 | 1.4 | 2.3 | 1.5 | 1.9 | 11.3 | 20.0 | 6 |
| calib_logic | 3 | 0.8 | 0.0 | 1.5 | 1.4 | 2.3 | 1.5 | 1.9 | 11.4 | 20.2 | 6 |
| calib_arith | 1 | 6.4 | 0.1 | 3.7 | 1.4 | 2.9 | 1.6 | 2.0 | 11.5 | 23.4 | 6 |
| calib_arith | 2 | 6.4 | 0.1 | 3.6 | 1.4 | 2.9 | 1.6 | 2.1 | 11.5 | 23.4 | 7 |
| calib_arith | 3 | 6.3 | 0.1 | 3.7 | 1.4 | 2.9 | 1.6 | 2.0 | 11.6 | 23.4 | 6 |

Where we lose: worst slack is 2-3x worse on the designs with carry chains
(calib1 3.4-4.4 ns against Quartus's 9.5; calib_arith 4.8-5.7 against 7.2-7.4;
calib_logic 12.9-13.4 against 14.7): `build` runs neither a timing-driven
router (`--timing` off) nor the placer with `.sta` feedback. Routing uses
about 25-45 % more nodes (adder inputs are fixed pins, the falling-edge and
LAB-local tricks Quartus uses are missing). LABs: +21 % on calib1 and +60 %
on calib_arith (the 36-input limit, empty chain spares by default; the
placer's E4 mode `--chain-spare fill --chain-head 0,5` was not tried in the
flow). drc takes half of the build time (it loads the device model three
times and compares every pad).

## 3. How the stages meet

### 3.1 Physical endpoints (`src/flow/physmap.{h,cc}`)

Between placement and routing something must decide which physical port
carries which net. `physical_endpoints` does it once, with the rules the
assembler encodes (docs/asm.md section 3), and the router's netlist front end
(`src/route/frontend_netlist.cc`) routes exactly those ports:

- **ALM inputs**: `alm::check_alm`'s pin assignment for the `.pack` ALM
  (the same model prepack and the placer use), so LUT inputs after inverter
  folding (`t.in`), register data on the E/F pin path (`x.reg` P) and
  route-through LUTs land where the encoder expects them. A constant-1 pin
  path keeps its pin unrouted (it reads 1).
- **Exchangeable inputs**: two pins may be swapped by the router when the
  nets on them are read by exactly the same functions of the ALM (top LUT,
  bottom LUT, 6-LUT, top or bottom register pin path) and both pins are legal
  for all of them: top LUT {A B C E0 F0}, bottom {A B D E1 F1}, 6-LUT
  {A B C D E0 F0}, top pin path {E0 F1}, bottom {E1 F0}. Free legal pins join.
  Adder ALMs and nets on two pins of one ALM stay fixed. (The router author's
  `--permute-alm` treated all eight inputs as one set, which the LUT modes do
  not allow.) Route's `--check` compares pins per ALM in this mode.
- **ALM outputs**: register 0 on FFx0; register 1 on FFx1 and FFx1L; the LUT
  or adder output on FFx1+FFx1L when register 1 does not leave the ALM (the
  local copy saves a TD wire), else on FFx0. Fixes the reported "source used
  by another net".
- **LAB lines**: a search over legal assignments: clock nets on CLKIN.0/1
  (global) or DATAIN.0/1, one per clock source; each (clock, enable) line's
  enable on the DATAIN of its clock line (DATAIN.2/3/0); synchronous clear on
  DATAIN.3/1, load on DATAIN.2/1; async clears on ACLR.j (from a clock buffer)
  or DATAIN.3/2, and on line 1 when some register of the LAB has no clear
  (line 0 is then the unused global ACLR.0, as Quartus does).
- **Pads**: input data leaves on the pad's `DATAIN.0`, output data arrives on
  `DATAOUT.0` (or the HMC bypass port in front of it).
- **Clocks**: the pad → clock buffer connection is dedicated: a locked net
  with no nodes and the pin line `CMUX..:CLKPIN.n` (formats.md 5); the
  buffer's tree is rooted at the mux's `CLKOUT.k` (a GCLK) and reaches the
  LAB `CLKIN` lines. A clock from logic (Yosys builds a falling-edge clock as
  buffer → inverter → buffer) is routed into a `CLKIN.n` of a global mux.
  Quartus would use the LAB clock-line inversion instead; that is a quality
  gap, not a correctness one.
- **Blocks** (F2a, section 8): M10K, DSP, FPLL, the hard JTAG block, I/O
  output registers, open-drain pads, PLL-fed and cell-less clock buffers.
  Anything else (MLAB memory, HPS, other bidirectional pads, other I/O
  registers) is an error, so nothing is silently left unrouted.

### 3.2 LAB input limit

The placer's LAB rule counted 46 external inputs (one per TD wire) and nets
driven inside the LAB as free. Both were too optimistic for real routing:
with the first placements LABs held 46-47 input nets and the router stalled
at 125-260 overused TD wires. Two changes:

- `alm::make_req` lists as "driven inside the LAB" only nets that leave on
  FFx1 (which has the LAB-local copy FFx1L), by the same output rule as
  physmap; register 0 and a LUT on FFx0 need a TD wire like any other input.
  This is a switch (`alm::set_local_drives_only`) that `build` turns on; the
  stand-alone commands keep the old count, because the placer's partial
  placements (`place_kept`) assume a kept subset of a legal LAB is legal,
  which the stricter count breaks (test `place_dense_calib1`: a kept half of
  a LAB had 47 inputs once its other drivers were left out). That is the
  placer's to fix (section 7).
- `build` lowers the limit to 36 (`--lab-inputs`, `alm::set_default_ext_inputs`
  for prepack and place in its process; the stand-alone commands keep 46).
  calib_arith at 40 converged after 104 router iterations, at 36 after 6.

### 3.3 Pads, clocks, unused pins

- **Pins**: designs give every port a location in the `.qsf`. The
  calibration designs constrain only `clk`, and Quartus's `calib.pin` puts
  four `q_out` outputs of calib_logic on the slide switches SW0-SW3 (drc D10
  refuses that file, test `int_drc_quartus_calib_logic`), so the flow runs
  them on `tests/int/calib_board.qsf`: `LED[7:0]` and `HDMI_TX_D[7:0]`, pins
  the board's projects drive as outputs.
- **Unused pins**: asm starts from Mistral's cleared configuration, and every
  pad it does not use keeps it: `USE_WEAK_PULLUP` = 1 (weak pull-up on),
  `DRIVE_STRENGTH` = OFF (output driver off), `IOCSR_STD` = NVR_HIGH, DQS16
  delay 0, output-enable inverters at their defaults, no routing into
  `DATAOUT`/`OEIN`: an input with weak pull-up, which is Quartus's "as input
  tri-stated with weak pull-up". Evidence: the K6 round trips of Quartus's
  calibration bitstreams are identical in the I/O class with exactly this
  start, and drc D9 passes on Quartus's own calib1 and calib_logic files
  (tests `int_drc_quartus_*`).
- **Clock**: `FPGA_CLK1_50` (PIN_V11) reaches `CMUXVG.42.0` through
  `CLKPIN.1`; `FPGA_CLK2_50` (PIN_Y13) through `CLKPIN.0`.

## 4. drc: the gate before the board

`qcvfitter drc` prints every rule, whether it ran, how much it checked and
each violation; it exits 0 only when every rule ran and passed. `build`
runs it with the netlist, `.route` and `.sta`.

| Rule | Checks |
|---|---|
| D1 | framing: Mistral re-serialises the file byte for byte (frames, CRCs, padding) and it has this die's uncompressed size (7,007,204 bytes) |
| D2 | device: the option RAM is the 5CSEBA6's, as asm writes it |
| D3 | every routing mux holds a value Mistral lists for it |
| D4 | every block mux holds a value Mistral lists for it |
| D5 | no routing node driven twice or used by two nets (each wire in one tree of the configured muxes; the `.route` too) |
| D6 | every used block input has exactly one driver, and it is a block output (no tree rooted at an undriven wire) |
| D7 | the bitstream's routing is exactly the `.route` (no wire added or missing) |
| D8 | every pin the `.qsf` assigns is configured with its port's direction and I/O standard: exactly the options asm gives a 3.3-V LVTTL input or output, nothing else; with `FAST_OUTPUT_REGISTER ON` exactly Quartus's I/O-register settings and a clock on `CLKOUT.0` (and without it, neither); an inout port exactly Quartus's open-drain I2C pad (no `OEIN` routing); an input pad has no routing into its `DATAOUT`/`OEIN`; other standards are refused |
| D9 | no pad outside the `.qsf` is configured or reached by routing: every GPIO, DQS16-slot and inverter setting of the pad is the unused state of section 3.3 |
| D10 | no output on a pin the board drives: `FPGA_CLK1_50` V11, `FPGA_CLK2_50` Y13, `FPGA_CLK3_50` E11, `KEY[0..1]` AH17 AH16, `SW[0..3]` Y24 W24 W21 W20, `HDMI_TX_INT` AF11 (from `hw/fdtd2d/fdtd2d.qsf`, `hw/hps_ddr/ddr_test.qsf`; Y13 and E11 from the DE10-Nano manual); such a pad must look unused or like an input |
| D11 | the timing report has no failing constrained setup path (`--allow-timing-fail` turns failures into notes, printed) |
| D12 | (F2a) every M10K, DSP, FPLL and CTRL block decodes into cells (unfit's decoders: no setting outside their model; FPLL(0,73)'s aux bit alone is allowed), and the bitstream has as many M10K blocks, multipliers, PLLs and JTAG blocks as the netlist |
| D13 | (F2a) every block clock input in use (LAB `CLKIN`, M10K `CLKIN.0/1`, DSP `CLKIN.0-2`, the pad's `CLKOUT.0`) is fed by a global clock mux output, the PLL feedback input by a mux's `CLKFBOUT`; no M10K clock from local routing |
| D14 | (F2a) every FPLL with settings decodes (`pll::decode`), each of its settings has a provenance in docs/pll.md (computed, fitted or copied), it implements an `altera_pll` request of the netlist (frequency, phase, duty of every output), and every clock mux output in use that selects a PLL counter selects an enabled one |

HPS and configuration pins are dedicated and not fabric GPIO, so they are
outside D8-D10. `--compressed-ok` is for reference files from Quartus only:
D1 does not re-serialise them, and D2 reports option-RAM strips 4, 5
(COMPRESSION_DIS and the compressed-stream field, G3) and 7 (a per-design
field) as notes.

**Negative tests** (`test_int drc-negative`, ctest `int_drc_negative`, on the
passing `counter_leds` build; each must make its rule fail, and the clean
files pass every rule): one byte of a frame flipped (D1), file truncated (D1),
option RAM strip 3 changed (D2), random frame bits until a routing mux holds
no listed value (D3), the same for a block mux (D4), a node of one net copied
into another net of the `.route` (D5), a LUT input re-pointed at an undriven
wire (D6), an extra wire driven from a used one (D7), an assigned LED pad
with the default drive strength (D8), an unused pad (AD12) configured as an
output (D9), the SW[0] pin configured as an output (D10), a `.sta` with
-250 ps worst slack (D11). 12 of 12 caught. On Quartus's own files
(`int_drc_quartus_*`): D8 and D9 pass, D10 catches calib_logic's outputs on
the switches.

**What drc cannot check** (look at these first): that the board is a
DE10-Nano with nothing plugged into the pins the design drives (the HDMI
transmitter's inputs are safe only while it is unconfigured; GPIO headers
are not used by any design here); analogue I/O settings beyond comparing
with the calibration bitstreams (slew, termination, VCCIO of a bank: the
banks' VCCIO is fixed by the board, 3.3 V for every pin used here); the
HPS/DDR shell (no design here has one); timing outside the modelled corner,
I/O timing, and recovery/removal of async clears (sta does not analyse them);
that the async-clear polarity and pairing (section 6) are right in silicon;
the option-RAM strip 7 our files carry (fdtd2d's value, section 7).

## 5. bitsim: the proof of function

`qcvfitter bitsim` decodes the bitstream with `unfit` (port names from the
build's `.pin`), converts the decoded netlist to Verilog with Yosys, and
simulates it with iverilog against the RTL, with Yosys's cell models
(`intel_alm/common/{alm,dff,misc}_sim.v`). Stimulus: every `.sdc` clock port
toggles with its period; every other input bit flips with probability 1/16 a
quarter period after each rising edge of the first clock (away from every
edge, so falling-edge registers do not race the stimulus), from a fixed
seed, identically for both models. Every output port is compared one
nanosecond after every rising edge. It fails when unfit reports a problem,
when any output differs in any cycle, or when the outputs never change. It
is independent of the netlist the packer saw: what it checks is the bits.

## 6. Gaps fixed (the stage authors' list)

1. **Router netlist front end**: replaced by physmap (section 3.1): outputs
   by the asm rules, folded inverters through `t.in`/`absorbed`, E/F pin-path
   registers, pads, top-level ports, the clock from its pin through a clock
   buffer, SCLR/SLOAD/ENA/ACLR on their LAB lines; input permutation only
   within provably exchangeable pins. Tests: every e2e test.
2. **Assembler without hints**: asm now encodes prepack's output with no
   hint: `x.tout`/`x.bout` (inverter folded on a LUT output), route-through
   halves (including constant ones), adder masks and inputs from `t.mask`/
   `t.in`, control signals resolved only through inverters the `.pack`
   absorbed, xEF_SEL marked free when both E and F carry the data (ddr_test),
   a constant-1 pin path on the unrouted pin. Tests: every e2e test (asm's
   self-check decodes every LAB it encodes).
   - **Async-clear polarity, settled by ddr_test**: `rst_sr[2:0]`
     (`hw/hps_ddr/rtl/ddr_test_top.sv`: preset on `!locked`) are three
     registers whose clear comes straight from the PLL's LOCK port with
     `ACLRj_INV` clear, so `ACLRj_INV` clear means MISTRAL_FF's active-low
     ACLR equals the line. nextpnr-mistral writes the same
     (`ACLRk_INV` only for an inverted control signal). K6's guess was the
     opposite; encoder and decoder are changed together.
   - **Unused clear line 0**: Quartus selects the global ACLR.0 for line 0
     whenever no clear uses it (22 LABs of ddr_test had a clear on line 1),
     as nextpnr notes too.
   - **xCLR_SEL pairing is not settled**: K6 pairs it like xCLK_SEL (top
     FF0 with bottom FF1), the Quartus validator and nextpnr per half. Both
     readings are self-consistent on fdtd2d (8,885 same-half and 13,898
     cross-half register pairs, all agreeing under K6's) and on ddr_test.
     So packing requires all registers of an ALM to share their async clear
     (`AlmReq::aclr_shared`, on for prepack and the placer, off for the
     Quartus validator), and the encoder gives a half without registers of
     its own pairing the other half's line: right under either reading.
   - **ddr_test round-trips bit for bit** (ctest `int_roundtrip_H`). unfit
     still exits 3 with one listed problem: an inverter on `GOUT.51.80.45`,
     an HPS-side wire Mistral maps to no block port; the bit is carried and
     reproduced.
   - **unfit "crashes" on A.rbf and C.rbf**: not reproducible, neither at the
     starting commit 8d75946 (built separately) nor now, with or without
     `--pin`, at 8 GB and 2.2 GB memory caps; below about 2.1 GB the device
     model itself fails to load (`bad_alloc`). What those files did have were
     4 self-check problems each (two unused-clear-line-0 LABs and two
     xEF_SEL choices), fixed above: both now decode with 0 problems and
     round-trip bit for bit (ctests `int_roundtrip_A`, `int_roundtrip_C`).
     C.rbf is the e2e fdtd2d fit, so its "4 LAB self-check differences" are
     these.
3. **Prepack versus asm conventions**: asm checks every `x.reg` letter
   against what it derives from the cells (D is the half's LUT/adder output,
   or not) and refuses a disagreement; physmap places register data by the
   same `x.reg` (through `check_alm`). Every e2e build prints
   "prepack's register choices (x.reg) agree with the cells".
4. **Pads and clocks**: section 3.3; drc D8-D10.

Other defects found on the way: unfit attached a decoded input pad's port to
an opaque block of its GPIO tile when an unused pad shared the tile (two
drivers in the decoded netlist); unfit named the net on a pin that an adder's
sub-LUTs do not read, which made a false loop (a chain head's carry
generator reading its own sum) that holds X in simulation, now tied to a
constant; the route checker refused dedicated connections; bitsim's first
stimulus raced falling-edge registers.

## 7. Open

- The router is not timing-driven in `build`; slack on calib_arith is below
  Quartus's.
- Clock from logic through a global buffer instead of the LAB clock
  inversion (`two_clocks`).
- Adder ALMs keep fixed input pins; exchangeable sets for adders (A/B/own P
  for inputs both sub-LUTs read) would help routing.
- Registered and bidirectional pads, I/O standards other than 3.3-V LVTTL.
- Our bitstreams carry option-RAM strip 7 from fdtd2d's `base.rbf` (the
  device table asm starts from): it differs between every Quartus file and
  looks like a per-design checksum or JTAG user code. Harmless for loading as
  far as known; worth replacing with a value computed for the design.
- Placer: `place_kept` refuses a partially kept LAB that exceeds the input
  limit on its own; with the strict LAB input count (3.2) a kept subset of a
  legal LAB can. Not changed in `src/place/` (placer package).
- The xCLR_SEL pairing (section 6) needs a calibration design with registers
  of different clears in one ALM.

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
router `--hot 1 --max-iters 500` (section 8.4), prepack `--local on` (K3b;
`--prepack-local off` turns it off). `report.txt` has run time and peak memory per stage.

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
  F2c (section 9) adds MLAB memory LABs and the soc_system block. Anything
  else (other bidirectional pads, other I/O registers) is an error, so
  nothing is silently left unrouted.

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
  a LAB had 47 inputs once its other drivers were left out). The placer
  (K3b) now takes `--lab-inputs N --strict-inputs` to run under the same
  count stand-alone.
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
| D15 | (F2c) HPS/DDR shell: every shell-owned bit equals the recorded shell (`shell_diff`), and the shell `unfit` reads back from the bitstream has the recorded key; a design without soc_system: no HPS block setting or HPS inverter away from its default and no shell-owned setting of the recorded shell configured; a soc_system design without `--shell` fails |
| D16 | (F2c) every soc_system input bit is routed (a netlist net: its tree starts at a root the `.route` gives that net, from a block output; the `.route` pin is that net; inverter clear) or tied (a netlist constant: unrouted, inverter = NOT value) exactly as the netlist says; the generated tie-offs of the HDL likewise; each read output's `.route` root is the netlist net, waitrequest's is its port inverter's output (cmd_ready); the port clock comes from a clock mux output; `RIGHT_CLOCK_SEL[0]` = 2 exactly when the netlist reads h2f_reset (and a clock mux output takes it), every other index 3, `TOP_CLOCK_SEL` default |
| D17 | (F2c) no routing tree reaches an input the shell ties (CFG_*, HPS_BOOT, HPS_DBG_APB), an input of a shell pad (DDR3, reference voltage) or of a shell block (DQS16, DLL, TERM, SERPAR, LVL), carries a shell-owned wire, or starts at a shell pad |
| D14 | (F2a) every FPLL with settings decodes (`pll::decode`), each of its settings has a provenance in docs/pll.md (computed, fitted or copied), it implements an `altera_pll` request of the netlist (frequency, phase, duty of every output), and every clock mux output in use that selects a PLL counter selects an enabled one |

HPS and configuration pins are dedicated and not fabric GPIO, so they are
outside D8-D10: with `--shell`, D9 skips the shell's pad blocks, which D15
and D17 check. D12 also counts memory LABs (an opaque one fails) and
`MISTRAL_MLAB` cells against the netlist (F2c). `--compressed-ok` is for reference files from Quartus only:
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
- I/O standards other than 3.3-V LVTTL; input and output-enable I/O
  registers; bidirectional pads other than open drain (section 8).
- Our bitstreams carry option-RAM strip 7 from fdtd2d's `base.rbf` (the
  device table asm starts from): it differs between every Quartus file and
  looks like a per-design checksum or JTAG user code. Harmless for loading as
  far as known; worth replacing with a value computed for the design.
- The xCLR_SEL pairing (section 6) needs a calibration design with registers
  of different clears in one ALM.

## 8. Hard blocks (work package F2a, 30 Nov)

F2a carries M10K, DSP, the PLL, the hard JTAG block, I/O output registers
and open-drain pads through `physmap`, the router, `asm`, `drc` and
`bitsim`, and builds the first fdtd2d commit, 8703173, from RTL to a
bitstream that is proven at the pins.

### 8.1 Result for commit 8703173

`git archive 8703173 hw/fdtd2d`, `synth/run.sh` (106 s, 2.2 GB), then
`qcvfitter build fdtd2d.json --qsf fdtd2d.qsf --sdc fdtd2d.sdc
--allow-timing-fail` (all other options default):

| | |
|---|---|
| build | **PASS**: every net routed, 0 overused, `route --check` OK (106,618 nets, 203,107 pins, 0 errors), drc 14 of 14 rules pass (D11 only by `--allow-timing-fail`) |
| round trip | `asm(unfit(x))` = x, byte for byte (7,007,204 bytes) |
| pin-level simulation | decoded bitstream in `bitsim/` (`tests/f2a/bs_8703173.sh fit`): Ez, Hx, Hy after 64 steps match the NumPy model bit for bit (`scripts/compare.py` of the commit), the HDMI frame matches the model render, the hub enumerates (0x08086E04, one source/probe node), the probe reads `init_ok 1, nack_count 0, reg42 0x60, reg3e 0x10, reg9e 0x10, step_count 64` over the simulated JTAG. The RTL control passes the same run, and `difflog.py` finds the two runs identical (log lines, fields, frame) |
| resources | 34,228 ALMs of 41,910 (82 %) in 4,118 LABs (of 4,191 LAB/MLAB tiles); M10K 479 of 553; DSP 97 of 112 (193 multipliers); 1 FPLL (FPLL(0,14), as Quartus); 5 global clock buffers; 46 pads (27 with the output register, 2 open drain) |
| routing | 916,136 nodes, 166 iterations. Overused nodes by iteration: 1: 73,235 (724k nodes), 2: 42,706, 3: 24,020, 4: 12,979, 5: 6,045, 6: 3,008, 20: 758, 40: 373, 60: 195, 80: 98, 100: 58, 120: 46, 140: 20, 155: 3, 157-165: 1-2, 166: 0 |
| timing (our sta) | clk50: +8.085 ns (311 endpoints). Pixel clock u_pll\|outclk[0] (13.468 ns): **WNS −35.615 ns**, TNS −76,308 ns, 13,293 of 95,198 endpoints failing. Worst path: one 25.2 ns wire from a broadcast register (`u_core.m_w[0]`, LAB(42,34)) to LAB(17,71), then 12 LUT levels. TCK is not analysed: sta does not see the hub's clock behind the `cyclonev_jtag` cell (156 registers "without a defined clock") |

Per stage (4 threads, shared desktop, `ulimit -v 8000000`):

| Stage | Time | Peak memory (process) |
|---|---:|---:|
| yosys (`synth/run.sh`) | 106 s | 2.2 GB |
| prepack | 2.6 s | 326 MiB |
| place | 64.3 s | 670 MiB |
| clocks | 1.9 s | 718 MiB |
| route | 700.8 s | 1,314 MiB |
| sta | 9.7 s | 1,314 MiB |
| asm | 4.6 s | 1,314 MiB |
| drc | 16.9 s | 1,543 MiB |
| build total | 800.9 s | 1.58 GB |
| unfit / asm of the decoded files | 7.3 s / 5.1 s | 1.8 GB / 0.7 GB |
| bitsim: Verilator build (decoded) / 64-step run | 270 s / 336 s | — / 15 MB |

**What it took to route.** With the placer as it was at the start of F2a,
the design did not route: placement HPWL 2.19 M, every LAB tile in use
(976 LABs with 1-3 ALMs), 214,545 overused nodes after the first iteration
spread over every wire type (H6 68k, V4 36k, V2 30k, TD 29k, H3 19k), and
iteration 2 worse (255,781, 702 s). Its existing knobs, each measured by one
router iteration (`--lab-inputs 40`, needed then because a 22-ALM carry
chain had a LAB over 36 inputs): `--chain-head 0,5` 213k, `--inner 4` 195k
(HPWL 1.98 M), `--cong-weight 4 --cong-target 1.2` 217k, `--lab-inputs 46`
203k. None close. What made it route is K3b's placement (merged into F2a):
prepack `--local on` and the new placer defaults give HPWL 0.60 M, and the
design then places at the default 36 inputs and routes as above. The other
knob used: router iterations (the build default is now 500; one run of the
same placement stopped at 200 with 1 overused node, the next converged at
166; the router is not deterministic with 4 threads).

### 8.2 The blocks in `physmap` (`src/flow/physmap.cc`)

- **M10K**: `m10k::pin_uses` of the cell; inputs on every port listed
  (replicated narrow-mode lanes), WE/RE/CE as exchangeable groups
  (`WREN/RDEN/ENABLE.0` or `.1`, the router's choice; `route --check`
  accepts either: `pin_key`); outputs as roots; clocks on `CLKIN.0/1` only
  from a global clock (else an error).
- **DSP**: `dsp::plan_block`'s DATAIN pins, a slot's clock on `CLKIN.k`
  when it is a global clock, else `CLKIN.k+3`, its enable on `ENABLE.k`,
  RESULT roots. The router writes the pins of the two top blocks (y = 79)
  with `dsp::rnode_to_pnode` (dsp.md 2.3); before this fix 70 nets of
  8703173 lost operand pins of those blocks in the `.route` (found by the
  route checker: "pins differ from the input").
- **FPLL**: placed by the clock step (not the placer) on a site its
  reference pad reaches on a dedicated `CLKIN` with a feedback path, the
  reference fits' site first (V11 → FPLL(0,14) CLKIN.0). The reference is a
  dedicated pin line on the pad's net (also through the clock buffer the pad
  feeds: `pll_hooks` follows it); `locked` is a root at `LOCK0`, `rst` a
  pin on `NRESET0`; the feedback is routed as net `$pllfb:<block>` from the
  mux's `CLKFBOUT` to `FBCLK_IN` (`pll::feedback_route`), a net of no
  netlist net that asm and drc accept by name.
- **Clock buffers**: pad-fed first, then PLL-fed (a free counter's `PLLIN`,
  recorded as `x.pllin`; global muxes, counters from the highest), then
  from logic (TCK, the hub's inverted TCK: routed `CLKIN`). A PLL output no
  `MISTRAL_CLKBUF` reads (fdtd2d's `pclk_out` → HDMI_TX_CLK) gets a
  cell-less buffer `<net>$gbuf` (role `x.net`): PLLCOUT reaches the fabric
  only through a clock mux. Every buffer on a CMUXHG gets
  `TESTSYN_ENOUT_SELECT = PRE_SYNENB` (copied from Quartus, pll.md 2). A net
  may now have routed sinks and dedicated pin lines; the router's front end
  carries the dedicated ones through.
- **JTAG**: the CTRL ports of `jtag::ports()`, TDOUTAP a pin, the TAP
  outputs roots.
- **Pads** (`src/flow/padpack.cc`, called by prepack): a register whose
  only sink is an output pad with `FAST_OUTPUT_REGISTER ON`, with no
  enable, clear or load and a global clock, goes into the pad (role
  `ff.out`): its data on the DATAOUT path, its clock on the pad's
  `CLKOUT.0`, and exactly the DQS16 keys unfit reads from Quartus's HDMI
  pads. Yosys's `assign pin = x ? 0 : 'z` (a `$_TBUF_` with A = 0 in front
  of a `MISTRAL_IO` with OE = 1) becomes one open-drain pad (role `tbuf`,
  `USE_OPEN_DRAIN = 1`, DATAOUT inverter), x routed to DATAOUT, as Quartus
  encodes the I2C pins; Yosys connects the design's reads of the pin to the
  tristate's output net, so that net is rooted at the pad's input. Other
  tristates are refused.

### 8.3 drc for blocks

D8 is extended (I/O registers exactly as the `.qsf` says, open drain for
inout ports) and D12-D14 are new (table in section 4). They decode the
bitstream independently of what asm was given: D12 runs `unfit`, D13 the
routing trees, D14 `pll::decode`. Negative tests (`test_f2a drc-negative`,
ctest `f2a_drc_negative`, on the block designs' passing builds), 9 of 9
caught: HDMI_TX_DE's output register removed (D8); the clean bitstream
against a `.qsf` without `FAST_OUTPUT_REGISTER` (D8); HDMI_I2C_SDA made
push-pull (D8); HDMI_I2C_SCL's DATAOUT inverter cleared (D8); an M10K
setting outside the model, `A_ADDCLR_EN` (D12); the bitstream against
another design's netlist (D12); an M10K clock input re-pointed off the
clock network (D13); the PLL's M counter changed (D14); the counter of
output 0 disabled (D14). The clean builds pass every rule.

### 8.4 Small block designs (`tests/designs/blk_*`, ctest `f2a_*`)

Synthesized with qcvFitter's own flow (`tests/f2a/synth_blocks.sh`: qcv_flow,
vendor black boxes, JTAG library and hub), then `build`, `bitsim` 2,000
cycles against the RTL (0 differing cycles required), round trip
(`tests/f2a/e2e_blocks.sh`):

| Design | Covers |
|---|---|
| `blk_ram` | M10K: 512 × 20 RAM with a write enable, 256 × 40 RAM, 1024 × 10 ROM with contents (the Yosys configurations, as in 8703173) |
| `blk_mul` | DSP: two signed 18 × 18 with operand and product registers in one block, a signed 9 × 9, a product into an accumulator |
| `blk_pll` | the fdtd2d PLL (50 → 74.25 MHz, 0° and 180°), a counter on output 0 cleared by `locked`, output 1 straight to HDMI_TX_CLK (cell-less buffer), HDMI_TX_DE through the pad's output register |
| `blk_od` | two open-drain pins written as fdtd2d writes its I2C, read back through synchronisers (bitsim pulls inout ports up) |
| `blk_jtag` | the SLD hub and a source/probe (80/4 bits); bitsim against the pre-fit netlist (`--ref-netlist`), plus the TCK side: `tests/b5/jtag_bfm.py` compares the TDO streams of the pre-fit netlist and the decoded bitstream (enumeration, source/probe reads and writes, 400 random operations): 843 scans, 0 differing |

`qcvfitter bitsim` now runs the decoded netlist through `bitsim/prep.py`
(pad keys, block models, opaque stubs), adds the M10K/DSP/MLAB models,
`altera_pll_sim.v` and an idle hard JTAG block, pulls inout ports up and
compares them, skips `.sdc` clocks on ports the design does not have, and
prints both values of a differing output.

Found on the way, outside the fitter: **Yosys maps an unsigned 9 × 9
multiply to `MISTRAL_MUL9X9` without `A_SIGNED`/`B_SIGNED`**, i.e. signed,
so the synthesized netlist differs from the RTL (`blk_mul` with unsigned
operands: 1,468 of 2,000 cycles differ, and the decoded bitstream equals
the netlist). 8703173's multipliers are signed 18 × 18; the test design
uses a signed 9 × 9. The synthesis flow should be checked for unsigned
multiplies (synth/, not changed here). Also: the decoded M10K read latch
starts as X in the cell model (power-up value unknown, m10k.md 7), so
`blk_ram` takes read data only from the third cycle. And
`tests/b5/cut_tck.py` now follows a TCK inverter that is a one-input LUT
(in a decoded qcvFitter bitstream it is packed into an ALM).

### 8.5 The 8703173 harness (`bitsim/`)

`commits/8703173.json`; `run.py --proj <tree>` (the commit's checkout),
`--fit P --fit-netlist J` (the fit whose bitstream is decoded). No HPS
(`BS_HPS` undefined: `bs_top` without DDR pins and trace), no virtual JTAG,
probe of 80 bits. The fields are in M10K: `m10k_fields.py map` reads, from
the pre-fit netlist, which read lane of which `MISTRAL_M10K` cell carries
bit k of `u_core.u_ez.ra` (each cell holds the memory's full depth), and
from the fit's `.pack`/`.place` the block's site, which is unfit's
`M10K_<x>_<y>`; the generated `bs_dump` writes those 384 blocks' contents
on `dump`, and `m10k_fields.py assemble` writes `build/sim_{ez,hx,hy}.hex`
as the commit's `sim_top.sv` does. The RTL control dumps the memories
directly. Stepping: 8703173's SW2 stops stepping at once (later commits
finish the frame's budget), so the harness pauses only once the granted
steps are done (`cfg idle count_stable`, which also takes "idle" as a step
count that does not move over 3,000 pixel clocks). ctest:
`f2a_bs_8703173_rtl` (opt-in `QCV_F2A_BS=1`); the decoded run by hand:
`tests/f2a/bs_8703173.sh fit <work> <qcvfitter> <build dir>` (the build
dir holds `fdtd2d.{rbf,pin,pack,place}` and `syn/fdtd2d.json`).

### 8.6 First board test, and open points

**First board test: the 8703173 bitstream of section 8.1**, with
`make status` (`scripts/read_status.tcl` of the commit reads the probe).
It has the probe, so the result is machine-readable: `init_ok = 1`,
`nack_count = 0`, `reg42 = 0x60` with a monitor attached, `reg9e = 0x10`,
and a `step_count` that advances by the switch setting. **Look first at**:
the hub enumerating at all (`quartus_stp` accepting a hub whose design hash
is 0, jtag.md 7), LED3 (PLL locked: the FPLL and its feedback route are
ours), then the step count. **Expect the picture and possibly the stepping
to be wrong**: the pixel-clock domain misses timing by 35.6 ns in our model
(section 8.1); the 50 MHz domain (I2C, probe source side) and TCK are the
parts most likely to work. A version with timing closure needs a
timing-driven router in `build` and placement with `.sta` feedback.

**BRD (30 Nov, docs/board.md):** the loader, JTAG hub, PLL lock and
frequencies, LAB logic, every M10K configuration of the flow, DSP and the
open-drain pads are now confirmed on the board; step 4 there has 8703173.
The paragraph below is the state before.

Not verified on hardware: the extrapolated Yosys M10K configurations
(m10k.md 4.3; 8703173 uses only those), the open-drain and I/O-register
encodings (copied from Quartus's decoded pads, modelled in bitsim from the
keys), the cell-less PLL output buffer and the counter choice (C8 for
outclk0, C7 for outclk1; Quartus used C7 and C5), TESTSYN on CMUXHG
(copied), the inverted-TCK clock through a global buffer (Quartus uses the
LAB clock inversion).

Open:

- Timing: pixel clock −35.6 ns (above); sta does not analyse TCK behind
  `cyclonev_jtag`.
- The router is not deterministic with threads (8.1).
- Unsigned DSP multiplies in synthesis (8.4).
- Input and output-enable I/O registers, other tristates in `physmap`
  (refused with an error). MLAB memory and the HPS: section 9.
- ctest `b5_fdtd2d` fails before any fitter code runs: `tests/b5/synth_commit.sh`
  stops in Yosys (`QCV_M10K` referenced by d204602's dual-clock snapshot RAM
  `u_snap.u_ring` is not declared). `synth/` and that script are unchanged
  since this branch's base (4fcc66f), so it predates F2a. The rest of the
  suite passes (117 of 118 at the end of F2a).

## 9. MLAB memory and the HPS (work package F2c, 30 Nov)

F2c carries memory LABs (MLAB RAM) and the HPS (`soc_system`) through
`physmap`, the router, `asm`, `drc` and `bitsim`. The HPS details (the
netlist rewrite for `waitrequest` and `h2f_reset`, DDR3 pads, the shell in
`build`) are in docs/hps.md 8.

### 9.1 What passes

| Design (ctest) | Covers | build + drc | bitsim | round trip |
|---|---|---|---|---|
| `f2c_mlab` (`tests/designs/f2c_mlab`) | four MLAB memories: 32x8 asynchronous read, 32x12 with the read register in the memory ALMs and its own write enable, 16x4 (constant address bit folded), 32x24 over two memory LABs with write data from another memory's read | PASS, 17/17 rules | 2,000 cycles against the RTL, 0 differing, 1,928 output changes; all 5 memory LABs decode | identical |
| `f2c_hps` (`tests/designs/f2c_hps`) | soc_system on the 50 MHz clock: bursts of 2 or 4 beats written on port 1 and read back on port 0, both waitrequests read through the port inverter, `h2f_reset` as the reset (through a register) and straight to LED[7], constant address bits and byteenable as ties | PASS, 17/17 rules (D15-D17 included) | 2,000 cycles against the RTL with `tests/f2c/soc_system_tb.v` on both sides, 0 differing, 504 output changes; negative control: the RTL reading `wr_wait` with the wrong polarity differs in 1,961 cycles | identical; the shell unfit reads back has the recorded key `53cb6aed4335d29c`, `shell check` 0 differences, Quartus's `base.rbf` decodes to the same key |
| `f2c_hps_ddr` (`hw/hps_ddr`, staged) | the DDR test design: PLL at 150 MHz, source/probe on the hub, `h2f_reset` to the probe and a LED | PASS with `--allow-timing-fail` (D11: 150 MHz domain −11.1 ns; the rest 17/17) | 3,000 cycles against the pre-fit netlist, 0 differing, 1,772 output changes | identical, shell key as above |
| `f2c_drc_negative` | 15 corruptions of the two builds above | 15 of 15 caught by their rule; clean files pass every rule | | |
| `f2c` | the rewrite: port inverter, double inversion into the reader, h2f_reset buffer, idempotent (same hash on a second read) | | | |

`f2c_hps` and `f2c_hps_ddr` need the generated `soc_system.qsys` (main
checkout, docs/hps.md 8.3) and are skipped without it.

### 9.2 Memory LABs in `physmap`

`mlab::from_pack` reads the LAB from its ALMs (constant address bits folded
to unrouted pins, as asm encodes them); then: write address on F1 of ALMs
2 3 7 6 1, write data on E0/E1, write enable on DATAIN.2, write clock on
CLKIN.0 (a global clock only), read address on A B C D F0 of each used
ALM, read data rooted on FFT1 / FFB0, read registers on FFT0 / FFB1. One
output each: the first version also offered FFx1L (as for LUTs), the router
left it unused, and the decoder could not explain the `xDFF1L = nlut`
setting asm wrote for it (4 of 5 LABs stayed opaque). drc did not notice
that, so D12 now counts memory LABs: an opaque one, or a `MISTRAL_MLAB`
count different from the netlist's, fails.

### 9.3 bitsim

`qcvfitter bitsim --models a.v,b.v` adds simulation models of black boxes
to both sides. `tests/f2c/soc_system_tb.v` is a deterministic HPS for
iverilog: 128 words of 256 bits, burst writes and reads, LFSR-driven
waitrequests and read gaps, `h2f_reset_reset_n` released after 24 clocks,
and a `protocol error` stop (burstcount 0) that the e2e script fails on.

### 9.4 drc negative tests (`test_f2c drc-negative`, ctest `f2c_drc_negative`)

| Corruption | Rule |
|---|---|
| the HPS design checked without `--shell` | D15 (does not run) |
| a DQS16 setting of the shell back to its default | D15 |
| an f2sdram `CFG_*` inverter of the shell flipped | D15 |
| the clean bitstream against a shell with another key | D15 |
| a no-HPS design (f2c_mlab) with an HPS tie-off inverter set | D15 |
| a no-HPS design with the DDR3 shell applied | D15 |
| `f2h_sdram1_address[26]` (0 in the netlist) reads 1 | D16 |
| a tie-off of the generated HDL (value 0) reads 1 | D16 |
| `RIGHT_CLOCK_SEL[0]` = 3 while the design reads h2f_reset | D16 |
| a `f2h_sdram1_writedata` bit re-pointed at an unused wire | D16 |
| a `.route` that roots waitrequest itself (not cmd_ready) at CMD_READY | D16 |
| a shell-tied HPS input (`CFG_RFIFO_CPORT_MAP`) reached by routing | D17 |
| an input of a shell block (`LVL(17,0).CORE_DQCLK`) routed (no fabric source reaches the DDR3 pads' own inputs) | D17 |
| a memory LAB with `WRITE_EN` flipped (outside the model) | D12 |
| a memory LAB's write clock re-pointed off the clock network | D13 |

### 9.5 Shared files changed

| File | Why |
|---|---|
| `src/netlist/yosys_json.cc` | one call: `hps::rewrite_netlist` before `finalize` (every stage sees the same netlist) |
| `src/alm/packreq.cc` | soc_system outputs are not global (clock-network) nets |
| `src/prepack/prepack.cc` | port inverters and DDR3 pads become roles of the soc_system block (never LUTs or GPIO blocks) |
| `src/flow/physmap.{h,cc}` | memory LABs, the soc_system block, the HPS-fed clock buffer (endpoints and the clock step) |
| `src/cmd/build.cc` | shell selection (`--shell`, `--qsys`), shell pins in the `.pin`, `--shell` to asm and drc |
| `src/flow/drc_gate.{h,cc}`, `src/cmd/drc.cc` | `--shell`, D15-D17 called, D9 skips the shell's pads |
| `src/flow/drc_blocks.cc` | D12 counts memory LABs and MLAB cells; D14 lets the HPS feed a clock mux `PLLIN` |
| `src/cmd/bitsim.cc` | `--models` |
| `src/blocks/hps/hps_hooks.cc` | asm's DDR-pin check looks through the pad cell |

### 9.6a d204602: what happened

Everything up to routing works on the full design: the netlist rewrite
(2 port inverters; 571 constant-0 M10K data bits in 41 blocks get drivers),
prepack (195 memory LABs, the soc_system block with 2 port inverters and
74 DDR3 pads, 7 dual-clock `QCV_M10K`, the three-node hub), the shell chosen
from the `.qsys` hash, placement, the clock step (both PLL outputs, TCK and
its inverse, the HPS port clock on the global network), and physmap
(233,760 connections, among them the 10 `DCMUX` port-clock sinks, 277-325
HPS input bits and 260 HPS outputs). **It does not route.**

| Run (4 threads, shared desktop, `ulimit -v 8000000`) | ALMs | LABs used / 4,191 | place | router |
|---|---:|---:|---|---|
| flat, `--lab-inputs 36` (build default) | 37,683 | – | **no legal slot** after 196 s | – |
| flat, 40 | 37,683 | – | no legal slot after 51 s | – |
| flat, 46 (strict count) | 38,239 | 4,179 | legal, 2.0 min | 103k overused at iteration 1, 33.8k at 6, then rising (39.9k at 13); ~85 s per iteration; stopped |
| same placement, `--pres-mult 1.3 --hist 1.0 --margin 14 --margin-max 30` | | | | 102.9k, 59.6k at 5, 44.5k at 9, rising at 10; stopped |
| hierarchical (`QCV_HIER=1`), dense pack, 36 | 38,274 | – | no legal slot after 607 s | – |
| hierarchical, dense, **40** | 37,496 | 4,176 | **legal**, 107 s (HPWL 1.17 M at the start) | 110k at 1, 42.2k at 6, 48.4k at 12 (FAILED, 543 s, 1,081k nodes in use, peak 1.36 GB) |

Overuse at the end of the last run, by node type (nodes): H6 14,273, V2
9,696, H3 8,001, TD 6,099, V4 5,723, V12 1,711, WM 1,251, GOUT 920, H14
712. By region: columns x = 9..50 carry 800-1,160 overused nodes each,
columns 51..88 (below the HPS) 90-350, columns 0..8 230-440. Unlike M1's
46-input runs (93-100% TD), this is wire supply across the whole left
two thirds of the die, where the engines sit along the DSP columns.

For scale: the router converges on Quartus's placement of the same design
(docs/router.md: 48k overused at iteration 1, 767k nodes, 101 iterations).
Ours starts at 103-110k overused with 835-843k nodes: the placement needs
about 30% more wire (K3b: HPWL 1.26x Quartus's, 4,160-4,180 LABs against
Quartus's 3,877). The router and the 36/40-input rules cannot make that up;
what stops d204602 is placement quality at 90% fill (and the 195 memory
LABs, 64 of which hold one bit: the 21st bit of the `ke` tables). Not tried
for time: M1's E3 loop from 40 (it repairs a few dozen TD hot spots, not 48k
general wires), placing with `.sta`/congestion feedback at full scale.

Timing (not required here; placement-only estimate of the hierarchical-40
placement, `qcvfitter sta` without a route): clk50 +10.60 ns (311
endpoints); pixel clock `u_pll|outclk[0]`, which is also the f2sdram port
clock (`clk_clk = pclk`): −5.51 ns, 16,909 of 194,366 endpoints failing;
TCK not analysed (docs/sta.md; the timing package is adding it).

So the d204602 pin-level simulation of a qcvFitter bitstream (`bitsim/run.py
test --dut unfit:<prefix>`) could not be run: there is no bitstream. The
decoded Quartus bitstream of the same RTL passes that harness (docs/bitsim.md),
and every block this design uses has passed through the open flow on a small
design here or in F2a (MLAB, HPS, dual-clock M10K on the board, the hub).

### 9.6 Before the first HPS bitstream is loaded on a board

drc D15-D17 prove that the bitstream's HPS/DDR side is the recorded shell
bit for bit and that the fabric touches the HPS only where the netlist says.
What they cannot prove, and what a person should check first:

1. **The shell itself.** It is Quartus's, copied (key `53cb6aed4335d29c`,
   from `base.rbf`, which ran on this board). Run `qcvfitter shell check
   tools/qcvFitter/shell/soc_system.shell <file.rbf>` once more by hand: 0
   differences. Check the `.qsys` hash `build` printed is `ca2b0ead…`.
2. **The preloader / U-Boot handoff** on the SD card must be the one
   generated from the same `.qsys` (`hps_isw_handoff`): the DDR3 controller is
   configured by the HPS software, not by the bitstream. A mismatched
   handoff and a running DDR3 controller is the main way to crash Linux.
3. **Load from U-Boot, or with the f2sdram bridges disabled**, the first
   time. Loading a new FPGA image while Linux runs and the FPGA-to-SDRAM
   ports are enabled lets the fabric issue DDR3 traffic during configuration;
   the bridge reset (`fpga2sdram` in the SDRAM controller's `fpgaportrst`)
   should be held until the image is in user mode. A fabric that writes DDR3
   (port 1 of fdtd2d, `f2c_hps`) writes wherever its addresses point: check
   that the design's DDR window (fdtd2d: `DDR_BASE`, 16 MB) is reserved from
   Linux (`mem=` or a reserved-memory node), or Linux memory is overwritten.
4. **Timing.** Our sta does not meet timing on the large designs (pixel
   clock); the f2sdram port clocks are the fabric clock, and a timing failure
   on the Avalon side can hang the port (waitrequest never seen), which U-Boot
   or Linux will then see as a stuck bridge, not a crash. The fabric side is
   modelled only by our sta.
5. **What could go wrong with the HPS running:** a bus hang on the f2sdram
   ports (bad handshake timing) stalls the SDRAM controller's other ports and
   can freeze Linux; DDR3 writes into Linux memory (point 3); the
   configuration itself resets the FPGA-side interfaces, which Linux drivers
   for the bridges may not expect. None of these are visible to drc.

### 9.7 Open

- **d204602 does not route** (9.6a): placement quality at 90% fill. Next
  steps belong to the placer: a start that may be illegal (M1 section 8),
  congestion-driven spreading of the engine region, and fewer memory LABs
  (the 64 one-bit `ke` LABs: per-ALM read addresses in one LAB, mlab.md 8,
  would pack the two lanes' 21st bits together; or synthesis putting
  21-bit tables in 20 + M10K).
- **`build` on a clean checkout** needs the generated `.qsys`
  (docs/hps.md 8.3).
- MLAB initial contents stay untested: Yosys maps no memory with contents
  to MLAB (board finding); d204602 does not need it.
- MLAB memory and the HPS through the open flow rest on decode and
  simulation, not on the board.

## 10. Commit 8703173 to the board (work package T1, 1 Dec)

Results per acceptance check, slack per seed and the board: docs/timing.md 7
and docs/board.md 7. What changed in the flow:

### 10.1 bitsim field map (`bitsim/m10k_fields.py map`)

The A1 area passes move the registers after the field memories into the
M10K output registers (`qcv_m10k_outreg`), so `u_core.u_ez.ra` no longer
exists and the map stopped ("no 1280-bit net"). The map now finds the cells
by name (`<memory>.mem.<i>.0.0`, `MISTRAL_M10K` or `QCV_M10K`; read data on
`B1DATA`, `B_DATA` or `A_RDATA`, whichever is connected) and takes the bit
order (1) from any named net of exactly `width` bits whose bits are the
cells' read-data bits (today `u_core.ez_qa`, on the F2a netlist
`u_core.u_ez.ra`), else (2) from the lane order, lane j of cell i = bit
i·DBITS + j. Where both exist they must agree (they do on both netlists);
the log says which was used. On the F2a netlist the map is identical to the
old one.

### 10.2 Placer race (row bands)

`propose_span` and `propose_chain_slots` stop at the worker's strip edge
before reading anything there (docs/timing.md 7.2). Test
`int_det_mid_twice` (slow label): `tests/designs/det_mid` (10,770 ALMs,
160 carry chains of 20 ALMs, so 4 workers and spans near strip edges)
built twice, seed 1, 4 threads; `.place` (without its source-path line),
`.route`, `.rbf` identical.

### 10.3 Router polish (`route --polish N`, build 12)

After the routing is legal: rounds of rerouting critical connections by
delay on free nodes, or through nodes of one non-critical net that is then
rerouted on free nodes with a bounded loss; kept only where the connection
gains; serial (docs/timing.md 7.3).

### 10.4 prepack: registers into over-limit chain windows

A register fed by its own adder may join a chain window whose adders alone
exceed the LAB input limit, if it adds no input (docs/timing.md 7.4).

### 10.5 JTAG hub: no decoded async clear

The hub's TAP state lines and its `tlr` asynchronous clear come from a
registered one-hot copy of the state instead of a LUT decode of the binary
state (docs/board.md 7.3, docs/jtag.md 3). All asynchronous clears in the
8703173 netlist are now register outputs, a register through an inverter,
or the PLL's `locked`.

### 10.6 drc D11 hold margin

Hold slack at sta's slow corner must be at least 300 ps (docs/timing.md
7.5); setup unchanged.

### 10.7 Tests: `fast` and `slow` labels

`build.sh` runs the `fast` label by default (about 9 minutes serially:
unit tests under ~10 s and one end-to-end design per block type),
`build.sh --all` everything. The list of slow tests and the reasoning are in
`tests/CMakeLists.txt` (last block); a new test is fast unless listed there.

Measured on 1 Dec: `build.sh --all` 168 of 168 tests pass in 60 min
(serial); the 98 `fast` tests took 9.0 min of that.

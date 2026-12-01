# BRD: first board tests (30 Nov)

The first bitstreams of qcvFitter's own making loaded on the DE10-Nano
(5CSEBA6U23I7, USB-Blaster "DE-SoC [1-10.3]"), and what they did there.
Everything here was loaded by `scripts/board-test.sh`; every load is in
`board/logs/loads.log`, every reading in `board/logs/<design>.txt`.

```
nix develop -c tools/qcvFitter/board/run.sh <design> [--rebuild] [--no-load]   # one design, one command
nix develop -c tools/qcvFitter/scripts/board-test.sh <build-dir> --name N [--allow-timing-fail] [--dry-run]
nix develop -c tools/qcvFitter/scripts/board-test.sh --quartus-sof <f.sof> <f.rbf>         # Quartus reference
RTLSIM_DEFS=-DBRD_ZERO_INIT tools/qcvFitter/board/rtlsim.sh <design> <cycles> > board/checks/<design>.expected
nix develop -c tools/qcvFitter/board/build_8703173.sh                               # step 4: build + pin-level proof
```

## 1. The loader and its gate

`scripts/board-test.sh <build-dir>`, for a qcvFitter build, refuses to load
unless, for the exact bytes it loads (sha256 recomputed by the script):

1. `qcvfitter drc` **rerun at that moment** with the netlist, `.route`,
   `.sta`, `.pin` and `.qsf` exits 0, prints PASS, has no rule FAIL or NOT
   RUN, and at least 14 rules passed. D11 (timing) may be waived only with
   `--allow-timing-fail`, which is written into the log (used once: step 4).
2. `<build-dir>/bitsim.ok` names that sha256. Only `board/bitsim-gate.sh`
   writes it, after the proof command passed (e2e: `qcvfitter bitsim` +
   JTAG TDO comparison + `unfit`/`asm` round trip; step 4: the pin-level
   harness `tests/f2a/bs_8703173.sh fit`).

Then it checks that no `make serve` web server and no other
`quartus_stp/jli/pgm` runs, that `jtagconfig` lists exactly
`4BA00477 02D020DD` on cable 1, splices the `.rbf` into the JTAG stream of
the user's qfit base SVF (`tools/qfit/scripts/rbf2jam.py`: our files carry
the base's 512-byte option header, so the splice applies unchanged) and plays
it with `quartus_jli -c 1 -a CONFIGURE` (no `.sof` needed, PLAN H4). It
captures the HPS UART (`/dev/ttyUSB0`, read only) around the load and checks
the chain again afterwards. One board job at a time (`flock`
`/tmp/qcvfitter-board.lock`). `--quartus-sof` loads a Quartus reference
only if `quartus_cpf` turns the given `.sof` into exactly the given `.rbf`.

`openFPGALoader` was not needed: the `quartus_jli` path worked first time.

**Observed on every load:** `quartus_jli` 3.0-3.3 s; U-Boot on the HPS prints
`FPGA reconfiguring: f2sdram ports held in reset` and `FPGA in user mode:
bridge enabled` (the HPS stays alive and follows each reconfiguration); the
chain is unchanged afterwards. **Three times** (12:37, 12:51, 13:13) the
first `jtagconfig` query of a run returned no devices at all, right after a
`quartus_stp` session; the next query, 0.1-3 s later, was normal. The first
two were refused loads (the script stopped, nothing was loaded); since then an
empty answer is retried up to 3 times and logged as NOTE (13:13, one retry).
A non-empty wrong chain still refuses. No USB power meter was on the bus
(`lsusb`: no FNIRSI device), so no current was logged.

**Board state recorded before the first load** (`board/logs/baseline.txt`):
the user's design (`output_files/fdtd2d.sof`, build ID b1fdbd54, design hash
076A1FFD71F417BEFBA8, nodes Virtual JTAG #0, #1, Source/Probe #0), `make
status`: init_ok 1, 0 NACKs, reg 0x42 0x90, 0x3E 0x10, 0x9E 0x12, 60
steps/s, DDR idle/probe passed/maps loaded. `make program` of that checkout
loads the `.sof` (no `build/qfit/active`).

## 2. Every load

drc: "14/14" = every rule ran and passed when board-test.sh reran it.
Expected values: the same RTL in simulation (`board/rtlsim.sh`, iverilog,
KEY released, SW 0; RAMs started at 0 as after configuration where marked
"zero-init"), unless said otherwise.

| # | Design | sha256 (first 16) | drc | Proof (bitsim.ok) | Read back on the board | Simulation / expected | Result |
|---|---|---|---|---|---|---|---|
| 1 | Quartus `fdtd2d.sof` = `qfit-base/base.rbf` (step 1) | 70f734a00c2b3c72 | n/a (reference; `quartus_cpf` identity checked) | n/a | `make status`: init_ok 1, NACKs 0, 0x3E 0x10, 0x9E 0x12, 60 steps/s from step 1101, DDR maps loaded | the user's baseline | **pass** |
| 2 | `blk_jtag` (step 2) | ae110440bf3c74ed | 14/14 | e2e vs pre-fit netlist, 2,000 cycles; TDO streams 206 + 637 scans identical | jtagconfig: design hash 0000…, `Source/Probe #0` (0x00486E00); instance `0 4 80 STAT`; constants F2A0 1234567; count rate 50,000,985 /s at source 0, 300,004,519 at 5, 549,996,683 at A, 799,996,531 at F; every written source read back on both sides | 50 MHz × (src+1) | **pass** |
| 3 | `brd_regs` | e9b8d53276b978a4 | 14/14 | e2e, 2,000 cycles | res_ff 9fd01294, res_carry 258226bf, res_lut ef93675d; pu 0xA5/0x00/0xFF, no-init register 0; KEY-cleared counter 1024 per window; nbad 0 over ~100k windows | identical | **pass** |
| 4 | `brd_pll` | — (refused: chain query empty) | 14/14 | | not loaded | | refused |
| 5 | `brd_pll` | 56e65cd754696686 | 14/14 | e2e, 2,000 cycles | locked 1, lost 0; output 0: 24,914,166 / 24,914,166, output 1: 24,914,165 / 24,914,166 edges per 2^24 clk50; output 1 − output 0 count stable (−1, 0) | 2^24 × 74.25/50 = 24,914,165.76 | **pass** |
| 6 | `brd_m10k_sdp` | 89d73b72c8ffc07b | 14/14 | e2e, 10,000 cycles | a36fe4c6 6a45a576 820adf4c 43b3b7e8 229f5f6f, nbad 1 | identical (zero-init), nbad 1 | **pass** (see 3.3) |
| 7 | `brd_m10k_rom` | 4cb72943ebcc48ec | 14/14 | e2e, 10,000 cycles | d369517d bf0c664a 479045f0 46638d91, nbad 0 | identical | **pass** |
| 8 | `brd_m10k_dc` | 9bc45cc10038f974 | 14/14 | e2e, 10,000 cycles | rounds 3..0, 1024x10: be46a15d 87f20af4 0c4439b8 35f09211; 256x40: fb6048e2 3149047a edba99be 2793d526; nbad 0 / 0; ~46k passes | identical (zero-init) | **pass** |
| 9 | `brd_m10k_tdp` | c41e430b3f89e62c | 14/14 | e2e, 10,000 cycles | port A 2fa82b1a, port B a90366ed, nbad 0 | identical (zero-init) | **pass** |
| 10 | `brd_dsp` | fbd768c14ff7c429 | 14/14 | e2e, 2,000 cycles | e9276599, nbad 0 | identical | **pass** |
| 11 | `brd_pads` | 85d3eca3dfe4f5e0 | 14/14 | e2e vs RTL (probe stub), 20,000 cycles | I2C: 0 NACKs, ~346 reads/s, reg 0xF5 0x75, 0xF6 0x11, 0x00 0x13, 0x42 0x90; KEY 3, SW 0, HDMI_TX_INT 0 | chip ID 0x75 0x11 (ADV7513), 0x42 as the user's design read it | **pass** |

| 12 | 8703173 (F2a's build, step 4) | 009de4b9edabddb6 | 14/14, D11 waived | pin-level harness, 64 steps | hub not enumerated (no hash, no nodes, also at 6 and 1 MHz TCK); `make status`: no source/probe instance | hub 0x08086E04, init_ok 1, step_count 64 | **fail** (section 5) |
| 13 | restore: the user's `.sof` by `make program` | 827359754de88448 (.sof) | n/a | n/a | as the baseline | baseline | **pass** |

Step 4 (8703173) and the restore: section 5.

## 3. The designs (step 3), and what each one exercised

Each design runs its tests in windows (2^10 or 2^13 cycles), folds the
results into 32-bit signatures (MISR) and latches them; `nbad` counts
windows whose signatures differ from the window before (a timing or
intermittent fault shows as nbad growing). The LEDs show a fold of the
running signatures, so bitsim (which compares pins) sees every signature
bit. Sources: `board/designs/`, shared pieces in `brd_lib.sv`; expected
values `board/checks/<d>.expected` + `<d>.py`.

### 3.1 `brd_regs`

Power-up values 0xA5, 0x00, 0xFF and a register with no initial value
(registers loaded only after 2^64 cycles); synchronous clear + enable;
load; enable without reset; asynchronous clear and preset from logic
(active high) and clear active low; asynchronous clear from `KEY[0]`
(released: the counter ran 1024 per window; the key was not pressed);
carry chains of 3, 8, 17, 33 and 64 bits, a 13-bit subtractor, a 20-bit
compare; 6-, 7-, 11-input functions, 32-bit parity, a 16:1 mux, a 7-input
majority, a 12-bit equality. The placement (`board/logs/brd_regs.chains.txt`):
19 chains, 7 of them start at ALM 5 (mid-LAB) and 10 of 15 LAB crossings go
from ALM 9 into ALM 5 of the next LAB, the bypass.

### 3.2 `brd_pll`

fdtd2d's `altera_pll` (50 → 74.25 MHz at 0° and 180°): the FPLL at
FPLL(0,14) with N 1, M 8, K 0xe8f5c239, C 6 for both outputs, as asm writes
it. Lock and both frequencies are exact (counts within the ±1 of the
sampling). **The 180° phase is not measured**: a third output as a 90°
reference cannot be requested (the flow's `altera_pll` black box,
`synth/vendor_bb.sv`, declares parameters for two outputs only), and
outputs at 0° and 180° have coincident edges.

### 3.3 M10K (`brd_m10k_sdp`, `_rom`, `_dc`, `_tdp`)

One self-test per block, each its own signature. RAMs: write a pattern to
every address; walk again writing LFSR data where an LFSR bit says (the
words not written show the write-enable polarity), reading either the
address being written in the same cycle (read-during-write on the other
port) or a random one; read everything. ROMs: contents from a function of
the address, read in order and at random. The mapped cells (checked in the
netlists):

| Design | Cell | Configuration | Row (m10k.md 4.3) | Status before |
|---|---|---|---|---|
| sdp | MISTRAL_M10K | 1024x10, 2048x5, 512x20, 512x20 + RE | `sdp` | confirmed by Quartus samples |
| sdp | MISTRAL_M10K | 256x40 | `sdp40` | extrapolated |
| rom | MISTRAL_M10K, INIT | 1024x10, 512x20 | `rom` | confirmed |
| rom | MISTRAL_M10K, INIT | 256x40 | `rom40` | extrapolated |
| rom | MISTRAL_M10K, INIT | 2048x5 + RE | `rom-re` | extrapolated |
| dc | QCV_M10K SDP, RDCLK 1 | 1024x10 (write 50 MHz, read 74.25 MHz) | `sdp-rdclk1` | extrapolated |
| dc | QCV_M10K SDP, RDCLK 1 | 256x40 (same) | `sdp40-rdclk1` | extrapolated |
| tdp | QCV_M10K TDP | 1024x10, `ram_tdp.sv` of 464b3d3, port B read only | `tdp` | extrapolated |

All match the RTL on the board. Yosys reported the single-clock read ports
non-transparent and mapped them natively (`transp 0`, no bypass logic), so
the same-clock other-port read-during-write returning old data is the
block's own behaviour; in `tdp` the same-port read returns the new data
and port B the old data, as the cell model says.

`brd_m10k_sdp` reads `nbad = 1`: the first window after configuration
differs from the rest. Cause: in the 512x20 + RE RAM, the first cycle of the
read phase can hold the read made at the end of the write phase, which read
the address being written (old data, i.e. the contents before the test:
zero after configuration, the last window's data later). The RTL with the
RAMs started at zero gives the same `nbad = 1` and the same signatures; with
X contents iverilog hides it (X never compares unequal). It is the test's
start-up dependence, not a fault, and the expected values now come from the
zero-initialised RTL. It also agrees with the M10K contents being 0 after
configuration (not a proof: any initial contents would differ from the
later windows).

### 3.4 `brd_dsp`

Two signed 18x18 with operand and product registers in the block; one
signed 18x18 with no register in the block (operands also used in logic,
product into logic); signed 27x27 with registers and without; an 18x18
whose operand goes through an inverter (18 inverters absorbed as `DATA_INV`
on routed bits); a signed 9x9. Prepack: 7 multipliers → 5 blocks (the four
18x18 as two pairs), 162 operand and 144 product register bits absorbed. One signature over all products: equal to the RTL.

### 3.5 `brd_pads`

An I2C master (~100 kHz, open-drain pins written as fdtd2d writes them)
reads ADV7513 registers 0xF5, 0xF6, 0x00, 0x42 and never writes. Inputs
KEY, SW, HDMI_TX_INT in the probe; LED[7:0] through the pads' output
registers (`FAST_OUTPUT_REGISTER ON`). bitsim runs against the RTL here, not
the pre-fit netlist: in the netlist the design reads an open-drain pin
through the tristate's own output (z when released) rather than the pad,
so the netlist simulation is not the hardware's behaviour (finding 6.4).
The chip answered every byte with ACK and returned its documented ID.

## 4. What the board now confirms, what is wrong, what is untested

### 4.1 Confirmed on silicon

- **Loading** our `.rbf` (asm's framing, CRCs, option RAM with base.rbf's
  strip 7) through rbf2jam + `quartus_jli`; the device enters user mode
  every time.
- **JTAG**: the hard JTAG block (CTRL) as asm leaves it, the rewritten SLD
  hub with design hash 0 and the source/probe node: `jtagconfig -n` and
  `quartus_stp` enumerate it, read probes, read and write sources
  (jtag.md 7's open question: `quartus_stp` accepts a hub whose hash is 0).
  The inverted-TCK clock through a global buffer works.
- **Clocks**: pad → global buffer → LAB clock (50 MHz rate exact), the FPLL
  encoding for fdtd2d's request (lock, both 74.25 MHz frequencies), the
  PLL feedback route, PLL outputs on global buffers.
- **LAB logic**: LUTs up to 6 inputs and wider functions, carry chains
  (heads at ALM 0 and 5, the LAB bypass), register power-up values (including
  0 for registers without one), synchronous clear, load, enable,
  asynchronous clear and preset from logic and from a pin with the polarity
  of flow.md 6 (B5's fix).
- **M10K**: every configuration of section 3.3, i.e. every row the flow
  emits for the ten commits (m10k.md 5.4), including the six extrapolated
  ones (`sdp40`, `rom40`, `rom-re`, `sdp-rdclk1`, `sdp40-rdclk1`, `tdp`);
  Yosys's write-enable polarity for `MISTRAL_M10K` (active low at 5/10/20,
  high at 40) and the flow's active-high `QCV_M10K`; ROM contents layout;
  read enables; same-port new data (TDP) and other-port old data
  (one clock).
- **DSP**: signed 18x18 (single and paired), 27x27, 9x9, operand and
  product registers in the block, `DATA_INV` on routed operand bits.
- **Pads**: 3.3-V LVTTL inputs (KEY, SW, HDMI_TX_INT, clock), outputs
  (LEDs: drive confirmed only indirectly, see 4.3), the open-drain I2C
  pads (pull low, release, read back through the pad, the DATAOUT inverter),
  unused pins left as inputs with weak pull-up (nothing on the board
  misbehaved; HPS unaffected).

### 4.2 Found wrong or missing (none of them from a board result: every board reading matched its simulation)

1. **asm cannot encode constant-0 write data on some 40-bit M10K data pins**
   (`board/findings/README.md`): a 256x40 RAM whose data bits 9, 13, 16, 17
   (block pins DATAAIN.9/.13/.16/.17) are constant 0 stops asm with
   `no inverter on DATAAIN.9; …` (`m10k::write_settings`: Mistral has no
   inverter for those pins). The constant-0-through-inverter encoding
   (m10k.md 4.4) therefore works only on some pins. d204602's `ram_dc`
   (256-bit words with `4'b0` per cell) is likely to hit it. A fix would
   route a constant 0 from a LUT instead (prepack/physmap); not done here.
2. **MLAB memory cannot reach the board**: Yosys maps a 32-word RAM to
   `MISTRAL_MLAB` only without initial contents (`lutram_mlab.txt`:
   `init 0`; with contents it became 402 registers), and without contents
   the router refuses it (`MLAB memory is not supported by the flow yet`,
   flow.md 8.6). Nothing of B2 could be tested.
3. **`altera_pll` with more than two outputs** cannot be synthesized
   (`synth/vendor_bb.sv` declares parameters 0 and 1 only); fine for
   fdtd2d, but it blocked the phase measurement.
4. **bitsim `--ref-netlist` and open-drain pins**: Yosys's `$_TBUF_` has no
   model (iverilog stops), and with one the netlist reads the released pin
   as z, not the pulled-up pad. Designs with open-drain pins are compared
   against the RTL (`E2E_RTL`, `tests/f2a/e2e_blocks.sh`).
5. **`tests/f2a/synth_blocks.sh` did not read the `QCV_M10K` cell
   library** (`QCV_M10K … is not part of the design` for any two-clock or
   TDP RAM); now it uses `qcv_cells_lib` as `synth/run.sh` does.

### 4.3 Still untested on silicon

- The 180° phase of PLL output 1 (3.2), and odd N/M/C, phase taps, other
  FPLL sites, a routed PLL reset (pll.md 8).
- MLAB memory (4.2).
- The pads' output registers: LEDs are driven through them but cannot be
  read back; step 4 (HDMI VIC detection) gave no reading (section 5).
- The cell-less PLL output buffer to HDMI_TX_CLK (blk_pll's form): step 4
  could not read anything.
- M10K: mixed-port read-during-write on two clocks (undefined; not tested),
  true dual port with port B writing (refused by asm), 8192x1, byte
  enables, output registers in the flow's cells (the flow emits none), the
  constant-0 inverter (4.2: the pins that have one were not exercised).
- DSP: unsigned multiplies (synthesis maps 9x9 unsigned as signed, flow.md
  8.4), accumulators, clock slots other than 0.
- I/O: anything but 3.3-V LVTTL; input and output-enable I/O registers.
- Timing: nothing here runs near its limit except step 4. The windows'
  `nbad` would show intermittent faults; none was seen.
- Recovery/removal of the asynchronous clears (not analysed by sta): the
  clears from logic worked at 50 MHz in this placement, nothing more.

## 5. Step 4: commit 8703173 as built by the flow

**Disk-full window (30 Nov, ending about 13:55):** `/home` and `/tmp` were
full for a while. Every load and reading of sections 1-3 was taken and
committed before it (last load 13:13, last commit 13:16; `git status`
clean, `git fsck` only dangling objects, `board/judge_logs.py` re-judges all
nine recorded runs PASS). No load or JAM conversion ran in the window; the
chain read normally afterwards. The first 8703173 build (started 13:17) ran
through the window: it was stopped and deleted unused, and the build below
is a fresh one from synthesis on.

**My rebuild did not route.** The fresh build (synthesis, placement HPWL
0.634 M against F2a's 0.60 M) still had about 2,200 overused nodes after
169 router iterations (55 min, iteration 166 of F2a's run had 0) and was
stopped by its time limit; nothing past placement was written. Instead,
F2a's own build (`/tmp/qcv/f2a/full4`, every file written 11:04-11:18,
before the disk filled; netlist, `.pack`, `.place`, `.route`, `.sta`, `.pin`)
was copied into `build/board/f2a_8703173/out` (`report.txt` notes the
source). Its `.rbf` is the cached one (sha256 009de4b9edabddb6…,
7,007,204 bytes).

| | |
|---|---|
| proof | `tests/f2a/bs_8703173.sh fit` on that file (bitsim.ok): hub 0x08086E04 enumerates in simulation (1 node, source/probe 0x00486E00), status `init_ok 1, nack 0, reg42 0x60, reg3e 0x10, reg9e 0x10, step_count 64`, Ez/Hx/Hy and the frame match the NumPy model; PASS (simulation 368 s) |
| drc (rerun by board-test.sh) | 14 of 14 rules pass, D11 only by `--allow-timing-fail`: clk50 +8.085 ns, pixel clock −35.615 ns (13,293 failing endpoints); report `board/logs/drc/009de4b9….drc` |
| load (14:55) | `quartus_jli` 3.1 s; U-Boot: reconfiguring / user mode, bridge enabled; chain unchanged |
| `jtagconfig -n` | `5CSEBA6` listed, **no design hash, no nodes** (repeated after 10 s) |
| the commit's `make status` (twice) | `ERROR: No In-System Sources and Probes instance was found.` |
| same at a lower cable clock | `jtagconfig --setparam 1 JtagClock` 6M, then 1M: still no hash, no nodes. Restored to 24M (the value read before) |

**What I read: nothing from the design.** The hub does not answer, so
`init_ok`, `nack_count`, the ADV7513 registers and the step count were not
readable; PLL lock is shown only on LED3, which nobody looked at. No
conclusion about function can be drawn, and none about timing-failing data
paths was attempted.

**What this does and does not say about the hub failure** (cause not found here; found in T1, section 7.3):

- It is not the TCK frequency: setup at 1 MHz has 500 ns.
- It is not the clock-buffer arrangement as such: TCK on CMUXVG.42.81.0 and
  the inverted TCK on CMUXVG.42.0.3, both from logic, is exactly
  `brd_pll`'s arrangement, which enumerated on the board.
- It is not the hub RTL or its encoding in general: the same hub works in
  all nine small designs, and the decoded 8703173 bitstream enumerates in
  the zero-delay simulation.
- What differs: the hub and source/probe logic sit at columns 71-88, rows
  9-16 (in `brd_pll`: columns 25-45), far from the JTAG block at CTRL(0,2);
  the design fills 82 % of the ALMs and routes 916k nodes; the TCK domain
  (156 registers) is not timed by `sta` (no clock behind `cyclonev_jtag`),
  so hold and skew between TCK on its global network and TDI/TMS/state
  lines routed straight from CTRL are unchecked, and a hold problem does
  not go away at a slower TCK. That is the leading suspect; the next test
  is a timing report of the TCK domain (sta with a TCK clock at the
  CTRL outputs, hold included), or a small design with the hub forced to
  the far corner.

**Restore (15:00):** `make -C /home/tyler/.t3/projects/fpga-cpu/hw/fdtd2d
program` (the project's procedure; it loaded `output_files/fdtd2d.sof`,
sha256 82735975…), then `make status`: init_ok 1, 0 NACKs, reg 0x42 0x90,
0x3E 0x10, 0x9E 0x12, 60 steps/s, DDR idle / probe passed / maps loaded;
`jtagconfig -n`: design hash 076A1FFD71F417BEFBA8, Virtual JTAG #0, #1,
Source/Probe #0, as in the baseline. The cable clock is 24M as before; no
web server was running before or after. **The board is back in its
original state.**

## 6. Files

- `scripts/board-test.sh`: the gate and loader (section 1).
- `board/run.sh`: one design end to end; `board/bitsim-gate.sh`;
  `board/rtlsim.sh` (+ `sim/tb.sv`, `sim/altsource_probe_stub.v`);
  `board/check.py`, `board/checks/` (Tcl for `quartus_stp`, expected values,
  judges); `board/chains.py`; `board/judge_logs.py`;
  `board/build_8703173.sh`.
- `board/designs/`: the self-test designs; `board/findings/`: reproductions.
- `board/logs/`: `loads.log` (every load), `baseline.txt`, `<design>.txt`
  (every reading, with the verdict).
- `tests/brd.cmake`: `brd_expected_*` (the RTL still gives the expected
  values), `brd_e2e_*` (build + proof, no board), `brd_judge` (the recorded
  readings still pass the checks).

## 7. T1: commit 8703173 runs on the board (1 Dec)

### 7.1 Procedure and loads

Board state recorded first (`board/logs/baseline_t1.txt`): the user's
design, hash 076A1FFD71F417BEFBA8, Virtual JTAG #0/#1, Source/Probe #0,
`make status` init_ok 1, 0 NACKs, 0x3E 0x10, 0x9E 0x12, 60 steps/s, DDR maps
loaded, cable clock 24M. No web server or other Quartus process running.
Every load through `scripts/board-test.sh` (drc rerun, `bitsim.ok` for the
exact sha256), in `board/logs/loads.log`; readings in
`board/logs/8703173_status.txt`, `blk_jtag.txt`, `brd_regs.txt`.

| # | Design | sha256 (first 16) | drc | Proof | Read back | Result |
|---|---|---|---|---|---|---|
| a1 | `blk_jtag`, rebuilt with today's flow (new hub) | 1ee0323643968e72 | 17/17 | e2e + TDO streams 206 + 637 scans identical | hub, S/P #0, instance `0 4 80 STAT`, constants, all source writes read back, count rates 50/300/550/800 M/s | **pass** |
| a2 | `brd_regs`, rebuilt | 1e810aec1477a506 | 17/17 | e2e | every signature = simulation, nbad 0 | **pass** |
| b | 8703173 seed 2 (new hub) | b009abc785ae53aa | **17/17, no waiver** | pin-level harness, 64 steps: PASS | hash 0, S/P #0; `make status`: init_ok 1, NACKs 0, 0x42 0x90, 0x3E 0x10 (VIC 4), 0x9E 0x12 (PLL locked), step_count 420 → 480 (60/s) | **pass** |
| c1 | 8703173 seed 2, **old hub** netlist (A/B) | bd7f99768b10e9f3 | 17/17, D11 waived (−1.016 ns) | pin-level harness: PASS | hash 0, S/P #0; init_ok 1, 0 NACKs, 0x9E 0x13, 60 steps/s | **pass** |
| c2 | the F2a bitstream of section 5, reloaded | 009de4b9edabddb6 | 17/17, D11 waived | pin-level harness rerun today: PASS | **no hash, no nodes**, `make status`: no S/P instance (as on 30 Nov) | **fail, reproduced** |
| d | 8703173 seed 2 again | b009abc785ae53aa | 17/17 | as b | 60 steps/s over 20 s (1714 → 1774); `make turbo TURBO=1`: 71,117 and 71,145 steps/s; TURBO=0: 60/s; init_ok 1, 0 NACKs all along | **pass** |
| r | restore: `make program` of the user's checkout | .sof 827359754de88448 | n/a | n/a | hash 076A1FFD71F417BEFBA8, VJTAG #0 #1, S/P #0; init_ok 1, 0 NACKs, 60 steps/s, DDR maps loaded; JtagClock 24M | **restored** |

The first attempt at b was refused by the gate (the build report names its
netlist by a relative path; nothing was loaded; `--netlist` given after).

### 7.2 Against the model

- Probe over time: step_count advances by exactly 60 per second at the
  board's switch setting (one step per 720p60 frame, as the RTL and the
  user's design); with the turbo source bit, 71,1xx steps per second, i.e.
  about 1,044 pixel clocks per step for the 1,024-word field (74.25 MHz /
  71,131). init_ok 1, init_count 1, no NACKs; ADV7513 0x3E = 0x10 (it
  detects VIC 4, 1280x720p60, from our video timing), 0x9E = 0x12/0x13
  (its PLL locked). 0x42 = 0x90 (HPD 0, no monitor sensed), the same as the
  user's design reads on this board; the simulation's 0x60 models a monitor.
- The fields themselves: 8703173 exposes no field over JTAG (the live view
  came later), so the fields are checked only in the pin-level simulation of
  this exact bitstream (Ez, Hx, Hy after 64 steps bit-identical to the
  NumPy model). The HDMI picture cannot be checked by machine; nobody looked
  at a monitor.

### 7.3 Cause of the hub failure of section 5

The rewritten hub (docs/jtag.md 3) kept its TAP state in a 4-bit binary
register and cleared the IR shadow, `usr0` and `usr1` asynchronously with
`tlr = (s == TLR)`, a LUT decode of that register. In the F2a bitstream the
decode was split over two LUTs nine columns apart (hub spread over x 71-88):
`s[3]` reached the final LUT at 1.35 ns, the `s[0]|s[1]` term after about
2.5-3 ns (`sta --diag`, routed delays). On every Update-DR → Run-Test/Idle
transition (1000 → 0001) the decode therefore reads 0000 = TLR for about
1.3 ns, an asynchronous clear of `usr1`/`usr0` after each DR scan: the
enumeration's USER0 scans then reach no node, at any TCK frequency.
Zero-delay simulation cannot show it and sta does not analyse hazards on
asynchronous clears. In the working old-hub build (c1) the decode is one
LUT next to the state register, its inputs arriving within 0.18 ns, and the
1000 → 0001 race is 13 ps wide; the hub there is compact (x 64-66).

The evidence: c2 fails again today (the failure belongs to that bitstream,
not to the board's state); c1 (same hub RTL, other placement) works; the
skew numbers above. It is not a hardware proof on one placement with only
the hub changed (that netlist change moves the placement). The fix removes
the hazard by construction: the state lines and `tlr` come from a
registered one-hot copy of the state, as in Quartus's hub; in the 8703173
netlist every asynchronous clear is now a register output, a register
through an inverter, or the PLL's `locked` (b works).

### 7.4 TCK as Quartus does it

Decoded from `qfit-base/base.rbf` (Quartus's fit of the HPS-era fdtd2d):
TCK leaves CTRL(0,2) through general routing (H3, H14, V4, V2, TD) to
`CMUXVG.42.0:CLKIN.1`, one global network, as ours (we use CMUXVG.42.81.0).
The hub's TDO register sits at LAB(1,2), next to CTRL, and is clocked by the
LAB's own clock-line inversion (`CLK1_INV = 1` on `CLKB`). Ours makes the
inverted TCK with a LUT inverter onto a second global (CMUXVG.42.0.3) and
places the TDO register with the hub. **Not changed**: the construction
works on silicon in every design here (blk_jtag, all BRD designs, and
8703173 now), the falling-edge domain has 12-15 ns of setup and hold slack
in our model, and its extra insertion delay only matters against half a TCK
period. Doing it Quartus's way needs the LAB line model to carry an
inversion (alm lines, physmap, asm's CLKn_INV, sta's falling-edge capture):
open, a quality item.

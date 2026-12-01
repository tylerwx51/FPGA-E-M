# qcvFitter plan

qcvFitter fits a Yosys netlist onto the DE10-Nano's Cyclone V (5CSEBA6U23I7)
and writes the bitstream. It replaces `quartus_fit` in the build. Its kernel is
design B (ALM-level place, then route); design D (module cache and tile
stamping) sits on top. Design reports: `docs/*.html`.

## 1. Goal and acceptance

**Done means:** for every commit that changed `hw/fdtd2d`, a clean checkout
builds with qcvFitter and runs on the board.

| Tier | Commits | What they need |
|---|---|---|
| 1 | 8703173, 3742404, 464b3d3, 4e11b2c, c4cd91c, 4beca2d, ba384c5 | Some or all of PLL, M10K, MLAB, DSP, JTAG hub, HDMI I/O (G4 lists which). No HPS. |
| 2 | 3e99f5d, 018451f, d204602 | Tier 1 plus HPS, DDR3 and 32 step engines |

Per commit, all of these must pass:

1. `qcvfitter build <project>` exits 0 and writes a `.rbf`.
2. **bitsim:** the bitstream, decoded back to logic, matches the RTL simulation cycle for cycle.
3. **drc:** no routing node with two drivers, every used pin configured as the `.qsf` says, HPS/DDR bits equal to the shell image.
4. **sta:** no setup violation in qcvFitter's own timing analysis.
5. **board:** the commit's own `make status` reads sane values, and where the commit has the JTAG live view, a captured field matches the NumPy model.

Speed targets for d204602 (targets, not measurements): first build under 3 min
including Yosys; rebuild after an edit inside the engine under 45 s.

## 2. Rules

- **Quartus fit:** only to record the HPS/DDR shell image, once per
  `soc_system.qsys` (work package H1). The tool never runs Quartus synthesis,
  fit, timing or assembler.
- **Confirmed by Tyler, 29 Nov:** Quartus output that already exists
  (`hw/*/output_files`, `/tmp/fitlab`) may be read during development as
  reference data for bit encodings and quality comparison. No new fits are run
  for that.
- **Confirmed by Tyler, 29 Nov:** agents commit each work package to the
  `qcvfitter` branch, and may load bitstreams onto the board unattended once
  drc has passed.
- **Still used:** `quartus_stp` on the host for JTAG, because the designs'
  host scripts use it. `quartus_jli` only if no other loader works (H4).
- **Board:** one job at a time, only through `scripts/board-test.sh`, which
  refuses a bitstream that has not passed drc.
- **Design sources at old commits are not edited.** Vendor modules
  (`altera_pll`, `sld_virtual_jtag`, `altsource_probe`, `soc_system`) are
  provided by qcvFitter's library.

## 3. What was measured on 29 Nov

- **The Yosys netlist of d204602 does not fit as it stands.** It needs 88,259
  ALUT halves (30,273 LUTs, 55,478 adder bits, 2,508 MLAB cells) against
  83,820 on the device. Yosys took 101 s.
- **Most of the excess is two signals.** `c_h` and `c_e` in `fdtd_core` cost
  20,027 adder bits. Non-engine core logic is about 31,000 cells in Yosys
  against 3,203 ALUTs in Quartus, which uses 16 DSP blocks there where Yosys
  inferred 3 multipliers. Hypothesis: wide multiplies that missed DSP mapping.
- **An engine is 25% larger than Quartus's:** about 1,714 ALUT halves against
  1,375, and 2,065 registers against 1,413.
- **DSP columns:** x=20 and x=32 hold 39 blocks each (y 2..79); x=54 and x=86
  hold 17 each (y 2..35). An engine needs 3. Eleven engines on each tall
  column and five on each short one gives 32 and leaves 16 for the core.
  So design D needs about four tile classes, one per DSP column.
- **Vendor IP source is readable** in Quartus's `libraries/megafunctions`:
  `sld_hub.vhd`, `sld_virtual_jtag_basic.v`, `altsource_probe_body.vhd`,
  `altera_pll.v`.
- **Earlier nextpnr trial** (8-lane design): placement 9 min, router never
  converged. Not a base to build on.

### Gate results (29 Nov, reports in `gates/`)

- **G3, passed:** the HPS/DDR shell is 14,533 bits and is identical in the
  four distinct Quartus fits that share the `.qsys`. Only one of them
  (`ddr_test`) has a different top level. `HPS_CLOCKS(51,80).RIGHT_CLOCK_SEL`
  is outside the shell and its encoding is unknown; H3 needs it.
  `hw/fdtd2d/output_files/fdtd2d.rbf` is stale; the current fits exist only as
  `.sof`. Uncompressed copies: `hw/fdtd2d/build/qfit-base/base.rbf` and
  `gates/G3/run.sh`'s work directory.
- **G4, done:** all ten commits synthesize; none fits as synthesized.
  With the vendor-stub fix, tier 1 needs 109% of the ALUT halves before the
  live view and 134% after it (and 633 M10K against 553); tier 2 needs 107%.
  The 32 engines are one netlist. The engines are 80,476 of d204602's 90,079
  halves; the `c_h`/`c_e` hypothesis above was wrong (those cells are engine
  logic named after the nets they drive).
- **The first version of `synth/run.sh` dropped logic** (vendor black boxes
  lost their parameterised port widths, which deleted the live view). The
  figures above this heading are from that version. The fix is in
  `gates/G4/synth.sh` (`FLOW=fixed`) and goes into `synth/` with G1.
- **G1, passed:** d204602 synthesizes to 59,376 ALUT halves (was 90,079),
  99 DSP blocks, 370 M10K, in 87 s. Two mapping rules did it: wide compares
  against constants as LUT logic, and no adder bits for constant-zero inputs.
  Formal check on seven modules and a bit-exact simulation of the synthesized
  32-engine core both pass. Prepack turns it into 36,468 ALMs (device:
  41,910). Yosys's M10K simulation model has the write enable inverted in
  256×40 mode; B1 must encode the polarity Yosys's mapping assumes.
- **G2, done:** tiles translate along a DSP column with a period of 4 rows.
  No shift maps one DSP column onto another, and row 32 splits the tall
  columns. A 6-row engine tile therefore needs about twelve fitted variants
  for 32 engines; a 12-row two-engine tile needs six. Delay data differs
  between otherwise identical tiles, so stamped copies get their own timing
  check. D2 chooses the tile shape.
- **Follow-up for tier 1 (G1b, running):** dual-clock RAM to M10K, the 64
  `snap_code` ROMs, the display buffer's second read port, registers into
  M10K and DSP blocks; one synthesis entry point for all ten commits.

## 4. Architecture

```
RTL -> Yosys (synth_intel_alm, per module) -> netlist.json
    -> qcvfitter prepack   ALMs, carry chains, MLAB/M10K/DSP/IO objects
    -> qcvfitter place     ALM-level annealing, LAB rules as a legality check
    -> qcvfitter route     negotiated congestion on Mistral's routing graph
    -> qcvfitter sta       setup check, feeds place and route costs
    -> qcvfitter asm       block and routing bits + shell image -> .rbf
    -> qcvfitter drc / bitsim -> load
```

- **Language:** C++17 with CMake, linking Mistral at the revision qfit pins.
  Python for flow scripts and tests.
- **Every stage is a subcommand with files in and out** (`.json`, `.place`,
  `.route`, `.sta`, `.rbf`), so stages are tested and developed separately.
- **Reused from qfit:** LAB decode/encode (`decode.cc`), routing graph access
  (`physnet.cc`), A* search (`route.cc`), the calibration harness, `.rbf`
  loading. qfit must keep building.
- **Placement unit is the ALM.** A LAB is ten slots with a rule (clock,
  enable and clear lines; input limit). Merging and splitting LABs are ALM
  moves. Carry chains, MLAB memories, M10K and DSP are rigid objects.
- **Design D layer:** modules are synthesized and fitted separately, keyed by
  a hash of netlist, tile class and kernel version. A fitted tile stores
  placement and routing relative to its origin. Stamping translates both and
  reroutes any net whose routing nodes do not exist at the target.

## 5. Phases and work packages

Each package is one Opus 5.5 subagent. "Accept" is a command the
orchestrator reruns itself.

### Phase 0: gates (parallel, no fitter code)

| ID | Task | Accept |
|---|---|---|
| G1 | Tune the Yosys script until d204602 fits: DSP mapping for `c_h`/`c_e`, memory inference, shared-arithmetic candidates | cell report under 70,000 ALUT halves and at most 112 DSP blocks |
| G2 | Tile translation: for each DSP column, which y shifts give identical routing patterns in Mistral | table of valid shifts per tile class, with the script that produced it |
| G3 | Shell independence: are HPS/DDR/periphery bits identical across the existing bitstreams with the same `.qsys` | bit diff report naming every differing block |
| G4 | Inventory per commit: PLL settings, RAM kinds, DSP use, JTAG IP, whether the 32 engines synthesize to identical netlists | one table, one row per commit |

### Phase 1: kernel on LAB-only designs

| ID | Task | Depends | Accept |
|---|---|---|---|
| K1 | Skeleton, netlist reader, `.qsf`/`.sdc` reader, file formats | — | reads the G1 netlist; unit tests pass |
| K2 | Prepack: ALMs, inverter absorption, carry chains | K1 | legal ALMs on qfit's three calibration designs |
| K3 | Placer: ALM-level annealing with LAB legality, timing and congestion terms | K2 | legal placement of the calibration designs |
| K4 | Router: negotiated congestion, LUT input swapping, global clocks | K1 | routes K3's placements with zero overuse |
| K5 | Timing analysis | K1 | paths agree with qfit's estimator on shared cases |
| K6 | Assembler for LAB, I/O and pin clocks, plus drc and bitsim | K1 | bitsim passes; a counter design runs on the board |

K1 is merged; the formats are in `docs/formats.md`. Order after K1, set by
what each package needs as test input:

- **First wave:** K2 (needs only a netlist), K4 (reroutes the endpoints of a
  Quartus fit's routing, exported by `rbf2route`), K6 (`unfit` turns a Quartus
  bitstream into netlist + `.pack`/`.place`/`.route`; `asm` must reproduce the
  bitstream from them bit for bit).
- **Second wave:** K3 (needs K2's packer), K5 (needs `unfit` output, and is
  checked against Quartus's own timing reports), K6b (bitsim and drc on top
  of `unfit`).

**Kernel status, 29 Nov (each merged after its accept commands were rerun):**

| ID | Result | Open |
|---|---|---|
| K1 | readers, device model, stage formats | — |
| K2 | prepack; legality accepts every ALM and LAB of the Quartus fits | — |
| K3 | legal placements; on par with Quartus on calibration designs | full design: wirelength 3× Quartus's (K3b, running) |
| K4 | full Quartus fit rerouted from endpoints: 0 overuse, 183 s, +0.34% nodes | no thread speedup; netlist front end untested (INT) |
| K5 | worst-path delay within 10% of Quartus on held-out fits | block timing is placeholder; two fitted coefficients |
| K6 | `asm(unfit(x))` = `x` bit for bit on the full Quartus fit | async clears, no-hint encoding (INT) |

**Status, 30 Nov (106 tests pass on the merged tree):**

- **INT, merged:** `qcvfitter build`, `drc` (11 rules, 12 negative tests) and
  `bitsim`. Nine LAB-only designs go RTL to bitstream and match their RTL in
  simulation of the decoded bits. Against Quartus on the same RTL: 21–60% more
  LABs, 25–45% more routing nodes, 2–3× less slack (`docs/flow.md` §2).
- **BS, merged:** the netlist decoded from Quartus's fdtd2d bitstream matches
  the NumPy model bit for bit at pin level, including the live scenarios over
  JTAG. No decoder error in M10K, DSP, MLAB, PLL or JTAG (`docs/bitsim.md`).
- **B1–B5, H1+H2, G1b, merged:** every block decodes and encodes; the shell is
  a file recorded from an existing fit; all ten commits synthesize inside the
  device.
- **K3b, merged:** full-design wirelength 1.26–1.29× Quartus's (was 3×); the
  packer no longer glues unrelated engines together (`--local on`, default in
  `build`).
- **F2a, merged:** commit 8703173 builds from RTL to a bitstream: routed, drc
  passing, and the decoded bitstream matches the NumPy model at pin level
  (rerun by the orchestrator). Build 801 s, 700 s of it routing. Timing fails:
  −35.6 ns on the pixel clock.
- **F2b, merged:** one `QCV_M10K` cell; dual-clock and true dual port encode,
  backed by two more Quartus fits (`fpga-cpu-oss` checkout).
- **D1, merged:** hierarchical synthesis (`QCV_HIER=1`): the 32 engines are one
  module with one hash, +0.6% area, no logic shared across engines
  (`docs/modules.md`).
- **BRD, merged (`docs/board.md`):** first loads on the board. Confirmed on
  silicon: the loader, the rewritten JTAG hub, the PLL, LAB logic, every M10K
  configuration the flow emits, DSP modes, open-drain pads. Failed: the
  full-size 8703173 bitstream loads but its hub does not enumerate (JTAG clock
  domain is not timed; hold not analysed).
- **M1, merged (`docs/m1.md`):** merging helps only under area pressure;
  relaxed carry-chain rules matter more (26–35% fewer LABs); splitting under
  congestion works (routing feedback from a 40-input placement); a global
  36-input limit is as good where it fits.
- **T1 (1 Dec, docs/board.md 7, timing.md 7):** 8703173 runs on the board:
  hub enumerates, init_ok 1, 0 NACKs, step count 60/s (71k/s turbo); cause
  of the earlier hub failure: a LUT-decoded TLR async clear in the rewritten
  hub (glitch), now registered. Builds reproducible (placer race fixed).
  Timing met on 1 of 3 seeds (+0.054 ns; others -2.5 / -4.9 ns from the
  congested-centre end game).
- **Running:** Q1 (timing closure on 8703173, now including the JTAG clock and
  hold), F2c (MLAB memory and HPS through the flow; d204602 end to end in
  simulation).
- **Then:** board rerun of 8703173 after Q1; T2 (the other six pre-HPS
  commits); design D tiles (D2–D5) after F2c; first HPS bitstream on the
  board only after its stricter drc has been reviewed.
- **Limits met:** the desktop's memory (8 GB and 4 jobs per agent), its disk
  (filled once; 10 GB of scratch per agent, worktree builds cleared on merge)
  and the Opus rate limit (about three agents at a time).

### Phase 2: block types (parallel)

Each adds prepack, placement sites, encoding, decoding and bitsim support.

| ID | Block | Reference for the encoding |
|---|---|---|
| B1 | M10K | Mistral tables; the 344 blocks in the existing bitstream |
| B2 | MLAB memory (fallback: map to M10K) | the 224 MLAB LABs in the existing bitstream |
| B3 | DSP 18×18 pairs and 27×27 | the 112 blocks in the existing bitstream |
| B4 | PLL: solver and bits for 50 MHz to 74.25 MHz, two outputs | the PLL in the existing bitstream |
| B5 | JTAG hub, virtual JTAG and source/probe from the vendor source | `quartus_stp` enumerates the hub on the board |

Accept for each: bitsim on a small design using the block, then a board check.

### Phase 3: tier 1 commits

| ID | Task | Accept |
|---|---|---|
| T1 | 8703173 flat through the kernel | section 1 checks pass |
| T2 | The other six tier 1 commits | section 1 checks pass on each |
| M1 | Merge and split experiments (section 6) | results table; defaults chosen |

### Phase 4: design D

| ID | Task | Depends | Accept |
|---|---|---|---|
| D1 | Per-module synthesis and module hashing | G4 | 32 engines share one netlist hash, or the reason they cannot is documented |
| D2 | Floorplanner: tile classes from G2, regions, boundary pins | G2 | plan for 32 engines plus glue that fits the device |
| D3 | Region-constrained fit of one tile | K3, K4 | one engine placed and routed inside its region |
| D4 | Stamp and repair; module cache | D3 | 32 engines stamped; bitsim of the engines passes |
| D5 | Glue fit against fixed tiles | D4 | whole design routed |

### Phase 5: HPS and tier 2

| ID | Task | Accept |
|---|---|---|
| H1 | Shell project and extraction of the HPS/DDR image (the one Quartus fit) | image reproduces the periphery bits of the existing bitstream |
| H2 | `soc_system` port mapping to HPS block ports, from the generated HDL | every port of the stub maps to a routing node |
| H3 | Tier 2 commits end to end | section 1 checks pass; DDR up, core stepping |
| H4 | Loader that needs no Quartus `.sof` | board loads a qcvFitter `.rbf` |
| H5 | `make build` uses Yosys and qcvFitter; speed tuning | speed targets in section 1 |

## 6. Merge and split experiments (M1)

Run on one engine tile and on commit ba384c5, same seed set for each:

| Run | Setup |
|---|---|
| E1 | LABs formed first and frozen; placer moves whole LABs |
| E2 | ALM moves allowed between LABs (merge and split emerge) |
| E3 | E2 plus routing feedback: overused wires raise the cost of nearby LABs, local re-place, reroute |
| E4 | E2 plus carry chains starting mid-LAB and unrelated ALMs filling a chain's spare slots |

Report for each: LABs used, wirelength, router iterations, overused wires,
worst slack, run time. The result decides the kernel's defaults.

## 7. Risks and fallbacks

| Risk | Fallback |
|---|---|
| G1 cannot bring the netlist under the device size | add a shared-arithmetic pass in prepack; if still too large, tier 2 is blocked and reported |
| Tiles do not translate cleanly (G2) | stamp placement only and route each copy; still saves placement and synthesis |
| HPS bits depend on the fabric design (G3) | record the shell from the real top level's `.qsys` wiring; if that fails, tier 2 is blocked and reported |
| DSP, MLAB or PLL encoding cannot be learned from existing data | MLAB to M10K; otherwise stop and ask before running any new Quartus fit |
| Vendor JTAG VHDL does not synthesize with the open tools | rewrite the hub in SystemVerilog to the same protocol |
| Timing model is wrong | at-speed board test is the final check; the live-view compare shows errors |
| Router does not converge near dense logic | E3 feedback loop; lower tile fill |

## 8. How subagents are run

- One work package per agent. The brief is this file's row, the files to
  read, and the accept command.
- The orchestrator reruns every accept command and reads the diff. An agent's
  report is not evidence.
- Parallel agents get separate git worktrees on a `qcvfitter` branch.
- Agents do not run Quartus fits (H1 excepted) and do not touch the board
  except through `scripts/board-test.sh`.
- A blocked package is reported with what was tried. Rules are not relaxed
  to get past a block.

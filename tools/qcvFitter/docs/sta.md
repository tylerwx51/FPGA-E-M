# K5: static timing analysis (`qcvfitter sta`)

```
qcvfitter sta <netlist.json> <in.pack> <in.place> [<in.route>] --sdc f -o <out.sta>
      [--report f] [--paths N] [--conn] [--bits f] [--timing k=v,...] [--threads N]
      [--delay-cache f | --no-delay-cache] [--check-incremental N] [--estimate-check] [--quiet]
```

Code: `src/sta/` (`delay.*` delay model, `graph.cc` timing graph, `clocks.cc`
clocks/exceptions, `analyse.cc` propagation and output, `route_delay.h` the
router's interface), `src/cmd/sta.cc`. Tests: `tests/test_sta.cc`,
`tests/k5.cmake`, `tests/k5/compare.py`.

## 1. Results against Quartus (29 Nov)

Quartus's reports for these fits give the worst slack per clock (all four
corners) and fmax; **no fabric path is listed in detail** (the detailed panels
of fdtd2d's `.sta.rpt` are all DDR/PHY paths of the HPS shell; the calibration
reports have summaries only). So the comparison is per clock: Quartus worst
setup slack, Slow 1100mV 100C model, turned into a worst-path delay
(relationship − slack), against ours on the same placement and routing
(`unfit` of the same bitstream). `tests/k5/compare.py` (ctest
`k5_vs_quartus`, fails above 10 %).

Two coefficients were fitted on the three calibration designs only
(`compare.py --fit`): the routing scale (setup) and the register hold time
(hold). fdtd2d (two distinct fits) is held out.

| Design | role | clock | Quartus slack | ours | Quartus path | ours | error | error, modelled logic only | Quartus hold | ours |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| calib1 | fit | clk | 9.450 | 9.519 | 10.550 | 10.481 | −0.7 % | −0.7 % | 0.343 | 0.323 |
| calib_logic | fit | clk | 14.682 | 14.676 | 5.318 | 5.324 | +0.1 % | +0.1 % | 0.337 | 0.323 |
| calib_arith | fit | clk | 7.376 | 7.168 | 12.624 | 12.832 | +1.6 % | +1.6 % | 0.290 | 0.323 |
| fdtd2d (`base.rbf`) | test | pixel | 1.446 | 1.153 | 12.022 | 12.315 | +2.4 % | +2.4 % | 0.256 | 0.283 |
| fdtd2d | test | clk50 | 13.463 | 13.948 | 6.537 | 6.052 | −7.4 % | −7.4 % | 0.368 | 0.323 |
| fdtd2d_b (e2e `base.rbf`) | test | pixel | 1.048 | −0.095 | 12.420 | 13.563 | +9.2 % | +3.1 % | 0.134 | 0.283 |
| fdtd2d_b | test | clk50 | 9.841 | 9.828 | 10.159 | 10.172 | +0.1 % | +0.1 % | 0.429 | 0.323 |

- **Fit set:** mean |error| 0.8 %, max 1.6 %. **Held out:** mean 4.8 %, max
  9.2 % (+3.1 % when the path is restricted to modelled logic: that worst path
  ends at a DSP input, whose setup time is a placeholder).
- **Uncalibrated** (Mistral's routing delays as they are, nextpnr-mistral's
  cell delays): every design came out 9–21 % fast (calib1 −18 %, calib_logic
  −15 %, calib_arith −16 %, fdtd2d pixel −9 %, clk50 −21 %). The calibration
  worst paths are 70–76 % routing, and the needed routing scale was the same
  on all three (1.25–1.29), so routing is where the shortfall is; the fitted
  value is **route_scale = 1.28**. What Mistral's model misses is not known
  (input slews, the LAB input stage, a corner difference); cell delays
  could not be separated from routing with per-clock data only.
- **Hold:** the worst hold path of every design is a register feeding back
  through its own LUT (tCO + LUT F − tH); nextpnr's tH = 270 ps gave +0.54 ns
  against Quartus's 0.29–0.34; fitted **ff_th = 485 ps**. Held out: 0.283
  vs 0.256 and 0.134, 0.323 vs 0.368 and 0.429 (within 0.15 ns).
- Pixel-clock period: Quartus derives 13.464 ns (VCO period truncated to
  2.244 ns, × 6); the `altera_pll` cell says 74.25 MHz (13.468 ns). The
  comparison uses our period for both, the 4 ps do not matter.
- `fdtd2d_b` is the fit whose report is `/tmp/fitlab/base/output_files`
  (sof f3cdad…) and whose uncompressed bitstream is
  `/tmp/fitlab/e2e/hw/fdtd2d/build/qfit-base/base.rbf` (53a845…). `unfit`
  decodes it with 4 LAB self-check differences (exit 3, K6's to look at);
  the files are complete.
- The JTAG clock (`altera_reserved_tck`) is not compared: Quartus's numbers
  for it are dominated by JTAG port timing we do not model.

**Placement only** (no `.route`, every connection estimated): calib1 9.93
(routed 9.52), calib_logic 15.57 (14.68), calib_arith 8.80 (7.17), fdtd2d pixel
1.23 (0.96), clk50 13.88 (13.95) ns slack. The estimate against the routed
delay of each connection (`--estimate-check`): correlation 0.88 / 0.73 / 0.88
on the calibration designs (where its linear correction was fitted), 0.93 on
fdtd2d (held out, 281,622 connections, mean |error| 362 ps).

## 2. Speed and memory

fdtd2d (1,021,509 timing nodes, 947,801 edges, 193,676 checks, 640,000
routing links, 4 threads):

| | wall | peak RSS |
|---|---:|---:|
| cold (no delay cache): 274,214 distinct circuits simulated | 14.7 s | 775 MiB |
| warm (delay cache) | 3.7 s | 775 MiB |
| of which: read 0.5, device 1.4, routing delays 0.9, graph 0.4, analysis 0.15 s | | |
| incremental update after unrouting 20 or 200 nets | 0.05 s | |

Calibration designs: 2.5 s each, mostly loading the device. The cold run
scales with threads (simulation is embarrassingly parallel); the default is
all cores, `--threads` caps it.

The delay cache (`~/.cache/qcvfitter/rnode-delays-<model>.bin`, or
`QCV_DELAY_CACHE`, or `--delay-cache`) maps circuit signatures to delays,
so it is valid for any design on the same device model and grows as new
circuits appear (fdtd2d: 300,985 entries, 4.8 MB).

## 3. Delay model

### Routing: Mistral's analog model

Mistral (rev ebfc0dd) describes every routing node as a circuit:

- the **driver**: one of 76 driver models (`data/driver-types.txt`), shapes
  such as pass gate + buffer (`ppd`, `pdb`, `td`, `bb`), with transistor
  tables per speed grade and temperature (`dnode_table2/3`, indexed by
  `index_sg[speed grade][temperature][max|min]`; also per "speed info"
  SS/TT/FF);
- the **wire**: R at 85 C with temperature coefficients, C per unit length,
  length, driver position (`rnode_line_information`);
- the **loads**: every target mux along the wire with its position and its
  input capacitance when that mux selects this node (`con`) or not (`coff`);
  fixed loads are plain capacitances;
- **input waveforms** for LAB outputs (register or LUT, to general or local
  routing), I/O buffers and global/regional clocks, and correction factors
  per driver.

`rnode_timing_build_circuit` builds the RC/transistor network for the
current mux settings and `AnalogSim` integrates it; the delay is 50 % → 50 %
(×timing scale). GCLK/RCLK are point-to-point with no data (zero), WM has no
delay. One simulation costs about 89 µs.

nextpnr-mistral uses exactly this for routed arcs (`getArcDelayOverride`,
T_100, DELAY_MAX, slow edges, input wave propagated along the path), a
per-wire-type table for unrouted pips (`getPipDelay`), `75·dx + 200·dy` for
placement estimates, and hand-written cell delays "based on 1.1 V 100 C of
sx120f" (the die of the 5CSEBA6). qfit's router uses that same type table.

What `sta` does with it:

- **Configures** the device's routing muxes from the `.route` (as `asm`
  does), so on/off loads are right; the root of each net gets Mistral's
  LAB-output waveform, register or LUT according to the netlist driver;
  other nodes get a 100 ps ramp (input slew is not propagated; a 100 ps
  change in input slew moves most node delays by 3 ps, GIN and LD by 18 ps).
- Per link, rise and fall input; max of the two (max scale) for setup, min
  of the two (min scale of the same simulation) for hold.
- **Memo by circuit signature** (driver, line, target positions, load types,
  on/off state, output, input wave, temperature): 640,000 links of fdtd2d are
  274,214 distinct circuits; simulated in parallel, then cached on disk.
- **Corner:** slow, 1100 mV, 100 C (the corner where Quartus reports the
  worst setup slack for this part), speed grade 7 from the model name
  (I7). Times the fitted `route_scale` 1.28.

### Cells

Mistral has no cell timing. Defaults (`CellTiming`, `--timing k=v` overrides
any of them; `describe()` lists them):

| Item | ps | Source |
|---|---|---|
| LUT, physical input A B C D E F → output | 605 583 510 512 400 97 (min 567 560 429 432 263 83) | nextpnr-mistral (LUT input to register input, sx120f 1.1 V 100 C) |
| adder A B C D0 D1 CI → CO | 1082 1062 813 866 1198 36 | nextpnr-mistral |
| adder A B C D0 D1 CI → SO | 1342 1323 927 887 785 368 | nextpnr-mistral |
| register tCO / tSU / tH | 731 / −196 / **485** | nextpnr-mistral; tH fitted (section 1) |
| LAB-to-LAB carry, LAB clock pin → register | 0 / 0 | not separable from the data |
| input / output buffer | 700 / 2000 | placeholder (I/O paths are all false paths here) |
| placeholder block tCO / tSU / tH | 1000 / 200 / 50 | placeholder |
| multiplier (MUL*), any input → output | 3000 | placeholder |
| clock uncertainty, pin clock / PLL clock | 20 / 60 | guess for derive_clock_uncertainty |

The physical input of each LUT input comes from the `.route` pin line in that
ALM (the slowest when a net reaches several pins); unrouted inputs use
nextpnr's packing (logical input i of an n-input LUT on physical input
6−n+i). An input the LUT mask does not depend on gets no arc (unfit wires
unused adder inputs to whatever sits on the pin; without this the full
design had a 13 ns false carry ripple).

### Queries for place and route

- `DelayModel::link(src, dst)` — exact, configuration-dependent, memoised.
- `DelayModel::node_typical(rn)` — O(1), configuration-free: mean simulated
  delay of nodes of the same type and line length seen so far, else a
  built-in table (fdtd2d means: GIN 78, GOUT 124, TD 140, LD 85, H3 166,
  H6 243, H14 274, V2 168, V4 236, V12 287 ps), times `route_scale`.
- `DelayModel::estimate(x0, y0, x1, y1)` — table over (|dx|, |dy|): fastest
  mix of H3/H6/H14 and V2/V4/V12 plus GIN+TD+GOUT, then a linear correction
  fitted on the calibration designs' routed connections (−353 + 1.85×),
  unscaled (callers multiply by `route_scale`).
- `sta::RouteDelay` (`src/sta/route_delay.h`) implements K4's
  `route::DelayModel` with `node_typical`, so the router can take its
  per-node delays from here instead of `route::default_delay_model()`
  (K4's code is unchanged; switching is K4's call).

## 4. Timing graph and analysis

- Nodes: every netlist pin plus every top-level port bit. Edges: net
  connections (driver → sink, routing delay along its tree to the block
  input, or ALM-/block-internal 0, or the estimate) and cell arcs (LUT,
  adder incl. carry, pads, NOT on LAB control lines 0, MLAB read
  address → data, multipliers as placeholders). Carry CO → CI is 0 within a
  LAB, `carry_lab` across.
- Combinational loops are cut (counted; fdtd2d: 6 edges).
- Arrival and required times are kept **per launch clock** (K ≤ 64), so
  multi-clock relationships are exact. Setup relationship: smallest positive
  capture − launch edge distance over the common period (≤ 20,000 launch
  edges); hold: the capture edge one period before the setup edge, moved by
  multicycles as in SDC.
- **Clock network:** clock nets are traced from their definition through
  input buffers, clock buffers and inverters; the arrival at each register is
  the delay along its routed clock tree (GCLK → SCLK → … → TCLK → LAB
  CLKIN), so **skew is in every check**. Launch and capture use the same
  delay type (max for setup, min for hold), which is common clock pessimism
  removal for a deterministic model. Inverted clock uses become a `~fall`
  clock. Source latency is 0 at the clock buffer for pin clocks plus the
  input buffer, 0 for PLL outputs (the PLL compensates); pin↔PLL cross-clock
  paths are therefore approximate.
- Endpoints: register DATAIN/ENA/SCLR/SLOAD/SDATA, output ports with an
  output delay, inputs of placeholder blocks. ACLR (recovery/removal) is not
  analysed.
- Criticality = clamp(1 − slack / largest setup relationship, 0, 1).

### Constraints

`create_clock` (ports; `altera_reserved_tck` maps to the JTAG block's TCK
output), `create_generated_clock` (source/master, divide, multiply, phase,
duty, invert), `derive_pll_clocks` (`altera_pll` cells: `output_clock_frequency<k>`,
`phase_shift<k>`; or, for an opaque FPLL, its counters from the unfit side
file), `set_clock_groups` (one group: unrelated to all; several: unrelated
to each other), `set_false_path` and `set_multicycle_path` between clocks,
`set_false_path -from` or `-to` ports/cells, `set_input_delay` /
`set_output_delay`. Reported and ignored: `-through`, false paths with
objects on both ends, multicycles on objects, `set_max_delay`/`set_min_delay`,
`set_clock_uncertainty`, and whatever the `.sdc` reader did not understand.

### Not modelled (placeholders, clearly marked)

- M10K, MLAB memory, HPS, JTAG, PLL internals, I/O registers: registered
  boundaries with the placeholder times above, clocked by the clock found on
  their inputs. DSP multipliers: combinational 3 ns arcs with the in-block
  registers as ordinary registers. Paths through any of these are flagged:
  the summary gives the worst slack **over modelled logic only** next to the
  total (`meta modelled` lines, the "modelled logic only" columns).
- Hold failures on fdtd2d (56 endpoints, −0.35 ns) are all at placeholder
  blocks (their clock pin arrival is not modelled); modelled logic: +0.28 ns.
- I/O timing, recovery/removal, the fast corners and −40 C.

## 5. Incremental update

`Sta::update_nets(model, route, nets)`: rip up the old trees of those nets in
the device's muxes and set the new ones; every mux that changes selection
changes the load on its old and new source node, so the nets owning those
nodes are recomputed too; their sink delays (and LUT arcs whose physical
input changed) are updated; arrivals are re-propagated forward in
topological-level order from the changed sinks until they stop changing,
required times backward likewise; checks and summaries are recounted
(O(endpoints)). A change to a clock net redoes the clock part and the full
analysis. `--check-incremental N` unroutes N random nets, updates, and
compares every node's slack with a full analysis of the same routing (ctest
`k5_incremental_calib1`; fdtd2d with 20 and 200 nets: 0 differences,
0.05 s). Moving ALMs would update the affected cells' sites and their nets
the same way; that entry point is not written yet.

## 6. Output

The `.sta` of formats.md section 6: `clock`, `summary` (setup per capture
clock), `net` (worst slack over its sinks, criticality), `conn` with
`--conn`, `path`/`pt` for the N worst endpoints; plus `meta hold <clock>
<WHS> <THS> <endpoints> <failing>`, `meta modelled <clock> <WNS> <WHS>` and
`meta corner`. `--report f` writes the clocks, summary, notes and the worst
setup and hold paths point by point (total, increment, CELL / IC / CARRY /
BLOCK, location, pin).

## 7. Files and how to reproduce

```
nix develop -c tools/qcvFitter/build.sh --no-test
python3 tools/qcvFitter/tests/k5/compare.py tools/qcvFitter/build/qcvfitter /tmp/k5   # table above
python3 tools/qcvFitter/tests/k5/compare.py ... --fit                                  # the fit
```

The reference data: `/tmp/fitlab/calib*/output_files` (rbf, pin,
sta.summary), the main checkout's `hw/fdtd2d/build/qfit-base/base.rbf` with
`hw/fdtd2d/output_files/fdtd2d.sta.summary` (the `.sof` hash in
`qfit-base/sof.sha256` matches the `.sof` beside the report, written one
minute before it), and the second fit above.

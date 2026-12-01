# Q1: timing closure on 8703173

Work package Q1: make the first full-size commit, 8703173 (64 lanes, pixel
clock 74.25 MHz = 13.468 ns), meet timing in `qcvfitter sta`, make the
router reproducible, and cut its run time. This file holds the diagnosis,
each measure and its effect, and what is left.

## 1. Diagnosis

### 1.1 Method

`qcvfitter sta ... --diag f` (new) writes one `C` line per routed data
connection between two placed sites (net, fanout, driver and sink tile,
routed delay, K5's placement estimate for that tile distance, sink slack)
and one `P` line per failing setup endpoint and for the 2,000 worst ones
(the worst path split into routing, cells, carry, blocks, tCO, clock skew;
cell arcs; the longest single routing hop and its net).
`/tmp/q1/scripts/an.py` and `nets.py` summarise the dumps (the scripts are
not part of the tool; the numbers below are their output).

Ours: the F2a build of 8703173 (docs/flow.md 8.1; same netlist, pack,
place and route). Quartus: its fit of ba384c5 (64 lanes plus the live view,
nearly the same RTL), `unfit /tmp/f2b/rbf/live.rbf --pin fdtd2d.pin`,
analysed by the same `sta`. That fit's pixel clock leaves the PLL through a
clock mux unfit keeps opaque, so its `.sdc` gets `create_clock -period
13.468 [get_nets CMUXHG_0_35.CLKOUT.b0]` in place of `derive_pll_clocks`
(the clock uncertainty is then the pin clock's 20 ps instead of 60 ps).

| | ours (8703173, F2a) | Quartus (ba384c5) |
|---|---:|---:|
| pixel clock WNS, our sta | **−35.615 ns** | **+1.506 ns** (Quartus's own: +2.826) |
| failing / endpoints | 13,293 / 95,198 | 0 / 116,769 |
| ALM-to-ALM connections | 178,953 | 206,054 |
| sum of routed delay / sum of estimates | 331 / 202 µs (**×1.64**) | 276 / 257 µs (×1.07) |
| routed/estimate, quantiles 50 / 90 / 99 / 99.9 % | 1.18 / 2.21 / 4.82 / 7.27 | 1.00 / 1.47 / 2.27 / 5.04 |
| sta `--estimate-check`: fit routed = a + b·estimate | −1649 + **3.105**·est (r 0.84) | 43 + **1.038**·est (r 0.95) |

### 1.2 Routed delay against the best for the placement, by fanout

Mean per connection (ps); "est" is K5's placement estimate for the same
tile distance (fitted on Quartus-routed calibration connections, so it is
what a good router gets, not a lower bound).

| fanout | ours: conns | dist | routed | est | ratio | max routed | Quartus: conns | dist | routed | est | ratio | max routed |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 57,493 | 3.9 | 1,064 | 898 | 1.18 | 13,820 | 52,405 | 2.3 | 707 | 703 | 1.01 | 7,569 |
| 2–4 | 54,778 | 5.0 | 1,272 | 1,015 | 1.25 | 11,887 | 40,519 | 3.8 | 904 | 874 | 1.03 | 7,264 |
| 5–16 | 18,939 | 6.4 | 1,538 | 1,147 | 1.34 | 9,899 | 21,230 | 6.7 | 1,163 | 1,029 | 1.13 | 6,112 |
| 17–64 | 36,616 | 6.0 | 1,647 | 1,079 | 1.53 | 20,907 | 61,276 | 7.1 | 1,203 | 1,092 | 1.10 | 7,618 |
| 65–256 | 1,246 | 21.8 | 3,306 | 2,011 | 1.64 | 19,212 | 2,301 | 21.7 | 2,373 | 1,959 | 1.21 | 7,265 |
| >256 | 9,881 | 44.5 | **10,820** | 3,106 | **3.48** | **35,409** | 28,323 | 47.9 | 3,481 | 3,243 | 1.07 | 7,726 |

Connections with negative slack: 40,665, mean routed 4,427 ps against an
estimate of 1,716 (×2.58).

### 1.3 Failing paths by cause (ours)

13,271 failing endpoints traced (TNS −76,291 ns). Per worst path, mean:
routing 16.2 ns, cells 2.3 ns, tCO 0.73, clock skew 0.03 ns; the longest
single routing hop 11.1 ns.

| cause | endpoints |
|---|---:|
| one routing hop is more than 40 % of the path | 10,149 |
| routing more than 60 % of the path | 2,146 |
| deep logic (8 or more cell arcs) | 976 |

Nets carrying the longest hop (endpoints): `u_core.clearing` (fanout 4,553)
2,081; `e9_c[54]…_C[3]` (3,111) 1,168; `m_w[0]…[1]` (1,280) 1,104;
`u_core.k[2]` (136) 828; `m_w[0][87]` (28) 456; `sw_s1[3]` (916) 332;
`src_f[*]` (64) 520; the `u_hy` M10K address nets (256–283) ~1,100.
Clock skew is negligible everywhere (max 0.1 ns).

### 1.4 High-fanout nets

| | ours | Quartus |
|---|---|---|
| nets with fanout ≥ 200 | 27 | 46 |
| worst of them: fanout, box, driver | `e9_c[54]…C[3]` 3,111, 77×76, (42,34); max routed **28.7 ns**, max estimate 4.9 | 4,020-fanout net, 85×78, driver (43,29); max routed **4.8 ns** |
| `sw_s1[3]` / `clearing` driver | (64,10) / (65,24): far from the centre | broadcast drivers at (39–43, 29–37) |
| duplication | none | three copies of an 835-fanout net (a39_31_5, a40_32_4.t, a40_32_4.b), two of 833/704 from the same LAB |

### 1.5 With ideal routing for the same placement

`sta` without the `.route` (every connection at its estimate, i.e.
Quartus-like routing): **−4.356 ns, 376 failing endpoints**, all starting
at `u_core.m_w[0]` (the pipeline's word-address register). The worst path
(`m_w` → `esub == 0` → the curl of lane 9 → `e9_c[9]`) has 11 cell arcs,
8 of them 97 ps F-input hops: Yosys built `n_curl = (hy8 − hy_l) − (hx8 −
hx_d)` as a **LUT ripple adder**, not a carry chain (section 3.2).

### 1.6 Ranking

1. **The router** (about 31 of the 35.6 ns): not timing-driven; the
   high-fanout trees are wirelength trees whose far sinks hang off long
   chains (×3.5 on fanout > 256, up to 35 ns for one connection), and all
   other classes are 18–64 % slower than their placement allows.
2. **Multi-operand adders as LUT ripples** (synthesis): what is left with
   ideal routing (−4.4 ns) is these cones.
3. **Placement of high-fanout drivers** (off-centre drivers cost ~2–3 ns
   on the far sinks even with ideal routing) and no **duplication**
   (Quartus splits the broadcast registers).
4. Not a cause: clock skew, M10K/DSP placeholder arcs (no failing path ends
   at a block after the router fix), cell delays.

## 2. Timing-driven router (`route --timing --sdc f`)

- **Timing analysis in the loop** (`src/flow/route_timing.{h,cc}`,
  `route::TimingHook`): before iteration 1 the K5 analysis of the placement
  (every connection at its estimate); after iteration 1 a full analysis of
  the routed trees (sinks not yet routed count as zero); then
  `Sta::update_nets` on the nets the router changed. Every iteration up to
  `--timing-dense` (8), then every `--timing-every` (build: 4) and whenever
  the routing is legal. **The analysis is a full one at every call**
  (`--timing-full-every 1`, about 2-3 s with the delay cache warm). The
  incremental update (`Sta::update_nets`) agreed with a full analysis to
  14 ps over the first 8 iterations (`QCV_HOOK_CHECK=1`), but drifts while
  nodes are overused (two nets on one routing node: resetting one net's
  muxes changes the other's configuration without marking it): on 8703173
  it reported −6.83 ns where a full analysis of the same routing gave
  −13.16 ns, 8 updates later, and the router had steered by it for 400
  iterations (final routed WNS −12.37 against −6.34 believed). Fixing
  `update_nets` for overused routings is open; until then the hook does not
  use it.
- **Criticality per connection** (route sink): the worst slack over the
  netlist sink pins behind the route pin (`Sta::pin_slacks`, the matching of
  `sink_delay`, by ALM for exchangeable inputs), `c = (1 - (s - w)/(R - w))^2`
  with w = min(0, WNS), R the largest setup relationship; capped at 0.99,
  and at `--crit-max-tail` (build: 0.9) after the dense phase.
- **Cost**: `(1 - c) * congestion + c * delay / 200 ps`, node delays K5's
  typical delay per type times the routing scale (`sta::TypeTableDelay`,
  fixed, so the result does not depend on what was simulated before).
- **Lookahead**: a second map lookahead over those delays (cached as
  `lookahead-<model>-delay.bin`), interleaved with the congestion one in one
  table so a query is one cache line: `h = 1.2 ((1 - c) h_cong + c h_delay / 200)`.
- **Trees**: within a net, critical connections first; a search starts from
  every tree node at cost `c * delay from the root`, so a critical sink
  branches off early instead of hanging off the end of a long branch;
  trees over 1000 nodes seed the nodes near the sink plus, for c >= 0.5, the
  tree nodes inside the connection's box.
- **Rip-up for timing**: after a timing update in the dense phase,
  connections with c >= 0.8 whose routed delay exceeds 1.1 x the delay
  lookahead + 100 ps are rerouted. Not later: at high present-congestion
  cost a ripped critical connection comes back on a detour (three such
  rounds after convergence took 8703173 from -8.3 to -15.2 ns).
- **Hot tiles** (`--hot-after -1`): the rip-up of everything near overused
  nodes starts when the overuse falls by less than 20 % in an iteration,
  instead of at iteration 4 (it then rerouted all 200k connections for
  several iterations while the overuse was still falling 45 % per iteration).

## 3. Synthesis: multi-operand sums (`synth/flow.sh`)

`alumacc` turns `n_curl = (hy8 - hy_l) - (hx8 - hx_d)` (64 lanes, 22 bits)
into one `$macc` cell per lane. `synth_intel_alm` maps `$alu` to carry
chains only in its coarse step; a `$macc` was lowered later by the generic
`techmap`, i.e. to a `$lcu` ripple in LUTs: one LUT level per bit (the 97 ps
F-input hops of section 1.5). Three mappings were tried (fdtd2d 8703173,
the same placement flow; placement-only sta with every connection at its
estimate; "proxy": placement HPWL and overused nodes after router iterations 1 and 2):

| mapping | ALUT halves | carry bits | HPWL | overuse it 1 / 2 | placement-only WNS |
|---|---:|---:|---:|---:|---:|
| as before (LUT ripple) | 56,313 | 28,131 | 607k | 81.6k / 48.1k | −4.356 ns |
| `maccmap`: carry-save layer + one carry chain | 56,108 | 29,539 | 939k (build) | 112k / 89k | |
| `maccmap -unmap`: three carry chains | 55,226 | 32,419 | 759k | 95.3k / 66.5k | −1.126 ns |
| **`maccmap` + Sklansky prefix adder in LUTs** (kept) | 56,509 | 28,131 | 617k | 84.2k / 51.1k | −2.678 ns |

The carry-chain versions are faster on paper but the placer packs them badly
(the 64 extra rigid chains per variant pull the lanes apart; HPWL +27 to
+55 %) and the design then does not route (overuse stalled at 14k nodes).
The prefix adder keeps the old structure's placeability with log depth.
`QCV_NO_MACCMAP=1` restores the old mapping.

## 4. JTAG clock domain and hold

- `sta` did not see `altera_reserved_tck`: the `cyclonev_jtag` cell of
  synthesis calls its TCK output `tckutap`, the lookup knew only `TCKUTAP`
  (unfit) and `tck`. Now the 155 hub registers on the TCK global and the
  TDO register on the inverted TCK global (`altera_reserved_tck~fall`) are
  analysed, setup and hold.
- The hard JTAG block was a generic placeholder launching at the rising
  edge: its TMS/TDI outputs are the pins, which the JTAG controller changes on
  TCK's falling edge, and the TAP takes TDO on the falling edge (IEEE
  1149.1). It is now timed by the falling edge (`clocks.cc`); delays are
  still the placeholder ones (tCO 1.0 ns, tSU 0.2, tH 0.05). Before the
  change, the F2a fit showed TCK hold −1.628 ns (9 endpoints, all TMS/TDI
  into the hub, whose clock arrives 5.4 ns after the TAP's through the
  routed TCK and the global buffer) and setup −4.583 ns (TDO); after it,
  setup +12.651 and hold +0.557 ns on TCK, +12.083 / +13.997 on the falling
  domain. Hold on every clock of that fit: clk50 +0.588, TCK +0.557, pixel
  +0.383 ns, 0 failing.
- **drc D11 now checks hold** (`meta hold` lines of the `.sta`) as well as
  setup, waived only by `--allow-timing-fail`.
- **The board result** (hub does not enumerate on the F2a bitstream, even at
  1 MHz): our model of that fit has no hold or setup failure left in the JTAG
  domain, and at 1 MHz every TCK-domain transfer except same-edge races has
  hundreds of ns of margin. The only same-edge transfers are inside the TCK
  global (skew < 0.1 ns, worst hold +0.557 ns) and TDO into the TAP (launched
  on the falling edge 5–10 ns late at the hub, captured on the falling edge
  at the TAP: hold-safe). So timing as modelled does not explain it. Other
  candidates, not verified: the TCK insertion path is general routing from
  CTRL(0,2) to a clock mux plus a second global buffer for the inverted TCK
  (Quartus uses the LAB clock inversion, docs/flow.md 8.6), and min-delay
  accuracy of the model at 100 C slow corner only (no fast-corner hold).

## 5. Determinism and run time

### 5.1 Determinism

- **The router was already deterministic for a given thread count** (rounds
  of nets with disjoint boxes, fixed orders; calib1 routed twice with 4
  threads, timing-driven and not: identical `.route` files). The
  nondeterminism of docs/flow.md 8.1 came from **placement**: with 4 threads
  two placements of the same pack differed completely (HPWL 452k / 457k).
  Cause: `propose_chain_swap` picked a candidate chain anywhere on the die
  and read its position and shape while the worker owning it moved it; the
  number of random draws then depended on thread timing. Candidates owned by
  another worker are now skipped before anything of theirs is read. The new
  star cost (section 6) reads the driver through the phase snapshot, as
  `bb_full` does. Repeated 4-thread placements of 8703173 are now
  byte-identical in 5 standalone runs on two packs and in builds G11 and
  G13, **but builds G10 and G12 placed differently** (HPWL 610,347 and
  610,280 against 610,335; about 6 % of the ALMs elsewhere): a race is left
  in the parallel annealer that shows under some thread timings.
  Not found; candidates are reads of other strips' LAB slots in
  `propose_span`/`propose_chain_slots` before the ownership check.
- The timing hook is deterministic: the delay memo gives the same delays
  whatever was cached, and the router's own node delays are a fixed table.

### 5.2 Where the route time goes (8703173, 4 threads, `perf`)

Five timing-driven iterations: 60 % in the connection search (`route_conn`
45 %, heap 15 %), about 20 % in the timing updates (Mistral node lookups and
mux state for the delay signatures), the rest in setup and bookkeeping.
Per iteration the work is (a) rounds of nets with disjoint boxes, 2,000 to
30,000 rounds of 1 to 16 nets, which is where 4 threads give 1.5 to 3x, and
(b) the end game: once the overuse is a few hundred nodes in the congested
middle of the die (x 16-42, y 35-46: H3, H6, V2, V4, TD), each iteration
rips up 30-100k connections around them (hot tiles) and each search floods
its box (occupied nodes cost up to 10^6 times the lookahead's estimate), at
0.5-2 ms per connection. Measured on one placement, 15-40 iterations each:

| variant | iterations 1-15 | overuse at 15 | at 40 | note |
|---|---:|---:|---:|---|
| margin 10, hot from stall (`--hot-after -1`) | 282 s | 1,588 | | |
| + `--astar 1.8` | 220 s | 2,691 | | worse timing (−8.8 against −6.4 ns) |
| `--hot 0` | 253 s | 1,537 | | |
| `--crit-max-tail 0.9` | 229 s | 1,498 | | |
| + margin 6 (build default) | 179 s | 1,888 | 570 (D) | |
| + `--hot-frac 0.3` | | | 1,023 | slower convergence; off |
| margin 3 | | | | stalled at ~720 by iteration 63 |

The end game is set by congestion in the placement, not by the timing
term (with criticality capped at 0.5 in the tail the overuse curve is the
same). What would cut it: a placement with less demand in the middle of the
die (the congestion term of the placer is relative and weak, docs/placer.md
4), and a router that resolves the last few hundred nodes without re-routing
the whole neighbourhood (e.g. rip up only nets using an overused node, with
growing history, once the overuse is below ~500).

## 6. Results on 8703173

### 6.1 Final build (`qcvfitter build`, defaults, seed 1, 4 threads)

Netlist: the F2a one (`synth/run.sh` before section 3; see 6.3 for why).
`/tmp/q1/G12`: route converged in 143 iterations, `route --check` OK, drc
14 of 14 rules (D11 only by `--allow-timing-fail`), `asm(unfit(x)) = x`
byte for byte, and the pin-level simulation (`tests/f2a/bs_8703173.sh fit`)
passes: Ez, Hx, Hy after 64 steps match the NumPy model bit for bit, the
frame matches the model render, the hub enumerates (0x08086E04, one node),
the probe reads `init_ok 1, step_count 64`.

| clock | | before (F2a) | after (G12) |
|---|---|---:|---:|
| u_pll\|outclk[0] (13.468 ns) | WNS | −35.615 ns | **−11.020 ns** |
| | TNS | −76,308 ns | **−7,732 ns** |
| | failing / endpoints | 13,293 / 95,198 | **4,115** / 95,198 |
| | WHS (failing) | +0.383 (0) | +0.383 (0) |
| clk50 | WNS / WHS | +8.085 / +0.588 | +9.276 / +0.601 |
| altera_reserved_tck | WNS / WHS | not analysed | +12.741 / +0.470 |
| altera_reserved_tck~fall | WNS / WHS | not analysed | +10.565 / +13.737 |

A second build of the same configuration whose placement came out
differently (G10, the placer race of 5.1) ended at −9.167 ns, TNS −8,304,
4,334 failing; G13 (placement equal to G11 and the standalone runs) routed
legally as well. Routed connections against their estimate (section 1.2
terms): ×1.26 overall (was ×1.64); fanout > 256: mean 4.2 ns against 3.3
(was 10.8 against 3.1); longest single connection 16 ns (was 35). Failing
endpoints by cause: routing-dominated 2,007, one long hop 1,342, deep logic
734; 380 end at an M10K (placeholder timing, docs/sta.md 4). The worst
path is the one of section 1.5: `m_w` → `esub == 0` → the curl's LUT ripple
(16 cell arcs, 12.2 ns of routing).

Per stage (s, 4 threads, shared desktop):

| | prepack | place | clocks | route | sta | asm | drc | build |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| before (F2a) | 2.6 | 64.3 | 1.9 | 700.8 | 9.7 | 4.6 | 16.9 | 800.9 |
| after (G12) | 2.6 | 64.7 | 1.9 | **1,476.6** | 4.4 | 4.4 | 17.0 | 1,571.7 |

The route is 2.1x slower: 143 iterations instead of 166, but a full timing
analysis every 2nd iteration (about 2 s each, ~140 s in all) and
timing-driven searches that cost 2-4x more per connection in the congested
end game (section 5.2).

**Determinism**: G12 and G13 (same seed, 4 threads) give different
bitstreams: their placements differ (section 5.1, the race left in the
annealer). The router given the same placement is deterministic.

### 6.2 What each measure did

| measure | effect (pixel clock, our sta) | kept |
|---|---|---|
| timing-driven router, first routed iteration, F2a placement | −35.6 → −8.8 ns | yes |
| ... after the end game | −6 to −8 ns in iterations 1-8 → −11.0 ns final (G12; −9.2 on G10's placement); earlier variants ended −12 to −19 (detours forced by congestion) | yes |
| criticality relative to WNS (default) vs absolute (`--crit-abs`) | absolute: TNS halved in the end game, convergence slower (did not finish in budget) | relative |
| capped present cost for critical connections (`--pres-crit 0.9`) | end-game WNS −10 instead of −16 to −20, but the overuse climbed back (3,219 at iteration 59) | opt-in |
| hot-tile rip-up spares critical connections (`--hot-crit 0.5`) | no gain measured | opt-in |
| multi-operand sums as carry-save + Sklansky (section 3) | placement-only −4.36 → −2.68 ns; routed −6.2 ns over iterations 1-8 (G3); seed-1 placement leaves 2 TD nodes in LAB(22,72) unroutable (300 iterations at 2), seed 2 stalls at ~5,000 | in `synth/flow.sh`, not in the final build |
| placer star cost (`--star-weight 1`, build default) | placement-only −2.68 → −2.33 ns (within seed noise) | yes |
| duplication (`build --dup`, 22 nets, 66 copies) | the duplicated netlist's placement did not route (overuse stalled at 5,900); WNS no better at iteration 20 | opt-in |
| timing-driven hold: JTAG model, D11 hold | TCK hold −1.628 → +0.557 ns (model correction, section 4) | yes |

### 6.4 Calibration designs (docs/flow.md 2 table, `tests/int/quality.py`)

Before: the base commit b9c8fe4's binary on the same e2e runs (builds only;
its bitsim step needs `QCV_SRC` from that tree). After: the ctest runs of
this branch (all pass, bitsim and round trip included).

Before:

| Design | Fit | ALMs | LABs | Routing nodes | Worst setup slack, our sta (ns) | Quartus's own (ns) |
|---|---|---:|---:|---:|---:|---:|
| calib1 | ours, seed 1 | 2093 | 282 | 41120 | 5.448 | – |
| calib1 | ours, seed 2 | 2093 | 284 | 40960 | 4.895 | – |
| calib1 | ours, seed 3 | 2093 | 280 | 40810 | 3.126 | – |
| calib1 | Quartus (report / bits) | 1944 / 2190 | 308 / 308 | 33536 | 9.519 | 9.450 |
| calib_logic | ours, seed 1 | 275 | 52 | 6801 | 13.036 | – |
| calib_logic | ours, seed 2 | 275 | 48 | 6871 | 13.373 | – |
| calib_logic | ours, seed 3 | 275 | 49 | 6843 | 13.839 | – |
| calib_logic | Quartus (report / bits) | 295 / 370 | 55 / 55 | 6159 | 14.676 | 14.682 |
| calib_arith | ours, seed 1 | 2712 | 339 | 45753 | 7.113 | – |
| calib_arith | ours, seed 2 | 2712 | 345 | 46046 | 7.012 | – |
| calib_arith | ours, seed 3 | 2712 | 352 | 45912 | 6.666 | – |
| calib_arith | Quartus (report / bits) | 2114 / 2324 | 309 / 309 | 35764 | 7.168 | 7.376 |
| Design | Seed | yosys | prepack | place | clocks | route | sta | asm | drc | total (build) | router iterations |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| calib1 | 1 | 5.0 | 0.1 | 4.0 | 1.4 | 2.7 | 2.7 | 1.9 | 12.3 | 25.1 | 7 |
| calib1 | 2 | 5.0 | 0.1 | 4.0 | 1.4 | 2.7 | 2.6 | 1.9 | 12.1 | 24.8 | 6 |
| calib1 | 3 | 5.0 | 0.1 | 4.1 | 1.4 | 2.8 | 2.9 | 2.0 | 12.4 | 25.5 | 7 |
| calib_logic | 1 | 0.8 | 0.0 | 1.5 | 1.4 | 2.2 | 2.6 | 1.8 | 12.0 | 21.4 | 6 |
| calib_logic | 2 | 0.8 | 0.0 | 1.5 | 1.4 | 2.2 | 2.6 | 1.9 | 12.1 | 21.7 | 6 |
| calib_logic | 3 | 0.8 | 0.0 | 1.5 | 1.4 | 2.3 | 2.7 | 1.8 | 12.2 | 21.9 | 6 |
| calib_arith | 1 | 6.3 | 0.1 | 5.1 | 1.4 | 3.0 | 2.7 | 1.9 | 12.3 | 26.5 | 11 |
| calib_arith | 2 | 6.3 | 0.1 | 5.0 | 1.4 | 2.7 | 2.9 | 2.0 | 12.3 | 26.5 | 6 |
| calib_arith | 3 | 6.4 | 0.1 | 5.0 | 1.4 | 2.8 | 2.7 | 2.0 | 12.3 | 26.3 | 6 |

After:

| Design | Fit | ALMs | LABs | Routing nodes | Worst setup slack, our sta (ns) | Quartus's own (ns) |
|---|---|---:|---:|---:|---:|---:|
| calib1 | ours, seed 1 | 2093 | 286 | 41004 | 7.099 | – |
| calib1 | ours, seed 2 | 2093 | 284 | 40865 | 7.020 | – |
| calib1 | ours, seed 3 | 2093 | 283 | 40766 | 6.209 | – |
| calib1 | Quartus (report / bits) | 1944 / 2190 | 308 / 308 | 33536 | 9.519 | 9.450 |
| calib_logic | ours, seed 1 | 275 | 48 | 6700 | 12.923 | – |
| calib_logic | ours, seed 2 | 275 | 51 | 6807 | 12.922 | – |
| calib_logic | ours, seed 3 | 275 | 46 | 6715 | 14.293 | – |
| calib_logic | Quartus (report / bits) | 295 / 370 | 55 / 55 | 6159 | 14.676 | 14.682 |
| calib_arith | ours, seed 1 | 2712 | 342 | 46243 | 8.008 | – |
| calib_arith | ours, seed 2 | 2712 | 343 | 46135 | 7.057 | – |
| calib_arith | ours, seed 3 | 2712 | 344 | 45881 | 7.525 | – |
| calib_arith | Quartus (report / bits) | 2114 / 2324 | 309 / 309 | 35764 | 7.168 | 7.376 |
| Design | Seed | yosys | prepack | place | clocks | route | sta | asm | drc | total (build) | router iterations |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| calib1 | 1 | 5.0 | 0.1 | 4.0 | 1.4 | 5.2 | 2.4 | 1.8 | 12.2 | 27.1 | 7 |
| calib1 | 2 | 5.0 | 0.1 | 4.0 | 1.4 | 5.7 | 2.5 | 1.8 | 12.1 | 27.5 | 10 |
| calib1 | 3 | 5.0 | 0.1 | 4.1 | 1.4 | 5.4 | 2.5 | 1.8 | 12.0 | 27.4 | 9 |
| calib_logic | 1 | 0.8 | 0.0 | 1.5 | 1.4 | 4.1 | 2.5 | 1.7 | 12.0 | 23.2 | 7 |
| calib_logic | 2 | 0.8 | 0.0 | 1.5 | 1.4 | 4.2 | 2.5 | 1.7 | 12.0 | 23.3 | 8 |
| calib_logic | 3 | 0.8 | 0.0 | 1.5 | 1.4 | 4.0 | 2.4 | 1.7 | 12.0 | 23.1 | 6 |
| calib_arith | 1 | 6.2 | 0.1 | 5.1 | 1.4 | 5.6 | 2.5 | 1.8 | 12.0 | 28.5 | 9 |
| calib_arith | 2 | 6.2 | 0.1 | 5.0 | 1.4 | 5.2 | 2.5 | 1.8 | 12.2 | 28.2 | 7 |
| calib_arith | 3 | 6.3 | 0.1 | 5.3 | 1.4 | 5.4 | 2.5 | 1.8 | 12.2 | 28.8 | 10 |

Worst setup slack, mean of three seeds: calib1 +4.49 → **+6.78 ns**,
calib_logic +13.42 → +13.38 ns (seed 2 −0.45, seed 3 +0.45), calib_arith
+6.93 → **+7.53 ns** (Quartus +7.17 under our sta). ALMs equal, LABs and
routing nodes within ±1 %. The route stage costs 2.7 → 5.2 s (the timing
analysis in the loop: ~0.2 s per update on these designs).

### 6.3 What is left, and what it needs

1. **The congestion end game.** Every configuration reaches −6 to −8 ns by
   iteration 8 and then loses 1-13 ns while the last few hundred overused
   nodes in the middle of the die are resolved. Needed: a placement with
   less demand there (the placer's congestion term is relative, and the
   broadcast nets and M10K address nets all cross the middle), and a router
   end game that resolves the last nodes by moving non-critical nets only
   (tried: capped present cost; it keeps timing but does not converge).
2. **The curl cone** (synthesis): the Sklansky mapping removes most of the
   remaining depth, but needs a placement whose LABs the input crossbar can
   serve. The placer's LAB input count (36, strict) accepted LAB(22,72),
   whose inputs the TD lines cannot all reach: needed a legality check that
   models the LAB input crossbar, or route-to-place feedback for the LABs
   where the router stalls.
3. **Duplication** works as a netlist transformation (`qcvfitter dup`, the
   function preserved by construction: copies of the driver cell with the
   same parameters and inputs) but the re-placed design congested; it needs
   the copies placed incrementally (keep the first placement, drop the
   copies near their clusters) rather than a full re-placement.
4. **Run time**: 30 min for the route of 8703173 against the 3 min target.
5. **`Sta::update_nets` with overused routings** (section 2).

## 7. T1: 8703173 after the area passes (1 Dec)

Starting point (the merged tree, commit 76f7f17): 146 s build, pixel clock
−0.733 ns, 11 failing endpoints; a second build with the same seed gave
−1.075 ns (placement not reproducible).

### 7.1 What the last endpoints were

`sta --diag` of that build: three groups, all on the pixel clock.

| group | endpoints | cause |
|---|---:|---|
| `m_w[0]` → decode LUTs → the 1,344-fanout broadcast (`…_ALUT5_E_Q[1]`) → the 22-bit curl sum of a far lane | 4 (−0.733 worst) | driver at (64,30)-(65,33) on the east edge, sinks over the whole die (centroid (36,35)): a 4.6 ns hop; plus an adjacent-column chain-to-chain hop routed at 2.07 ns (estimate 0.75) and a 1.0-1.3 ns hop from the sum's last adder to its register in another LAB |
| `h6_b[1][504]` → `h7_b` | 6 (−0.044) | a fanout-1 connection inside one LAB routed through 17 wires, 5.18 ns (estimate 0.34) |
| `e9_c[6]` → `e10_a[0]` | 1 (−0.240) | same: 2.99 ns inside one LAB |

### 7.2 Placer race (determinism)

In a row-band phase, `propose_span`'s target run (rows ty−k..ty) and its
chain closure could reach LAB tiles of the next band. The closure read their
slots (and decided from what it read whether the rng was drawn next), and
an empty LAB there carried no atom, so `try_move`'s ownership check passed
and `swap_labs` rewrote another worker's LAB state while that worker moved
atoms into it. Both proposal functions now stop at the strip edge before
reading. Result: seed 1 of 8703173 built twice (4 threads, full build) gives
byte-identical `.place`, `.route` and `.rbf` (sha256 of the rbf identical);
`int_det_mid_twice` checks the same on a 10,770-ALM design. No fallback
(single thread) was needed; cost: none measurable (place 59-60 s as before).

### 7.3 Router polish (`--polish N`, build 12)

The two in-LAB detours above were left by the end game (every TD path into
the LAB taken while the last overuse was resolved). After the routing is
legal, polish rounds reroute critical connections (crit ≥ 0.7) whose delay
fails the lookahead test (`slack_reroute`): first on free nodes only by
delay; else through nodes of one non-critical net (net crit ≤ 0.5) whose
connections through them are rerouted on free nodes and may each lose at
most 3000·(1 − √crit) ps. Kept only if the connection gains ≥ 50 ps and
every displaced connection found a path; else every net is restored. A
timing update between rounds. Serial (deterministic).

| placement | no polish | polish (mode 1 only) | polish (displacement, 0.5) |
|---|---:|---:|---:|
| merged-tree seed 1 (−0.733 before) | −0.733 | −0.729 | −0.743 (5 failing instead of 11; the in-LAB groups gone) |
| a seed-1 placement after 7.4 | **−5.476** | | −1.725 (4 rounds) / −1.412 (12 rounds) |

Allowing more critical victims (0.8) without a loss bound gave −4.1 ns
(victims became the worst paths); with the bound, no better than 0.5.
Cost: 18-224 s of route time per build (stops when a round gains nothing).

### 7.4 Registers into over-limit chain windows (prepack)

The curl sum's last two registers of every lane (128) sat outside their
adder's ALM: the 22-bit sums have 39-41 external inputs per 10-ALM window
from their adders alone (two variable operands per bit) against build's 36,
and `window_ok` refused any register there, even one fed by its own adder,
which adds no input. Now a register may join when the window with it is
legal under the limit raised to the window's count without it. 8703173:
33,195 → 33,289 ALMs on the hub-fixed netlist (33,323 before on the old
one), 22,552 registers with their adder (was 21,400).

Star weight (driver of a high-fanout critical net pulled to its sinks'
box): `--star-weight 4` moved the broadcast driver from (65,33) to (45,38)
and that placement from −0.672 to −0.290 ns, but over seeds 1-3 (with 7.4)
it gave −1.460, −1.948, +0.139 ns: not better than seed noise, so the
default stays 1. Placement with the routed `.sta` as criticalities
(`--place-opt "--sta f"`): −0.954 against −0.672 for the same seed.

### 7.5 Hold margin instead of a fast corner

sta models slow 1100 mV 100 C. Mistral has fast-corner routing tables, but
there are no fast cell delays (nextpnr's are the slow ones), so a fast
corner would rest on a guessed cell scale. Instead D11 requires 300 ps of
hold slack at the slow corner: Quartus's own fit of fdtd2d (qfit-base
`sta.rpt`) loses 0.139-0.274 ns of worst hold slack per clock from slow
100 C to fast −40 C (u_pll 0.256 → 0.117, clk50 0.368 → 0.168, TCK
0.440 → 0.166). Our builds: 383-385 ps (pixel), 541-554 (TCK), 569-581
(clk50).

### 7.6 Final: hub-fixed netlist, build defaults, seeds 1-3

`synth/run.sh` of 8703173 with the hub of docs/board.md 7.3 (`/tmp/t1/syn2`),
`qcvfitter build … --threads 4 --seed S` (defaults: star 1, polish 12).
Slack in ns (setup WNS / hold WHS), our sta.

| seed | u_pll\|outclk[0] (13.468) | failing | clk50 | altera_reserved_tck | tck~fall | router iterations | route s | build s | drc |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 1 | −2.456 / 0.383 | 21 | 9.494 / 0.574 | 14.846 / 0.541 | 15.093 / 14.330 | 28 | 127 | 215 | D11 fails (setup) |
| 2 | **+0.054 / 0.383** | 0 | 9.922 / 0.581 | 14.320 / 0.547 | 14.806 / 13.346 | 26 | 198 | 286 | **17/17, no waiver** |
| 3 | −4.913 / 0.385 | 168 | 9.612 / 0.569 | 15.193 / 0.554 | 15.094 / 12.076 | 52 | 344 | 433 | D11 fails (setup) |
| 1 again | identical to seed 1 (byte for byte) | | | | | | | | |

**Accept not met:** timing closes on 1 seed of 3. clk50 and TCK meet setup
and hold with large margins on all seeds; hold ≥ 383 ps everywhere.

**What the failing seeds fail on** (`sta --diag`): not the broadcast cone
of 7.1 any more, but single connections the congestion end game left on
long detours through the middle of the die (x 47-49, y 34-52), which polish
cannot shorten because every node near them belongs to a critical net:

- seed 1 (−2.456, 21 endpoints): `e9_c[29][18]`, (47,35) → (47,52), routed
  6.98 ns against an estimate of 1.72 ns; 17 of the 21 endpoints.
- seed 3 (−4.913, 168 endpoints): `disp_q[44]`, M10K (49,34) → (48,42),
  11.93 ns against 1.43; then `src_f[*]` (fanout 64, 8.1 ns hops) and
  `h6_a`/`h3_hx` connections near the same spot.

This is item 1 of 6.3 (the end game in the congested centre), not
modelling: the placeholder block arcs are not on these paths beyond the
M10K's tCO (1.0 ns placeholder) on seed 3's worst one.

### 7.7 Open

1. The congested-centre end game (above): needs placement with less demand
   in the middle (the broadcast and M10K address nets cross it) or a router
   end game that keeps critical connections off detours while the last
   overuse is resolved. The accept (3 seeds) is not met.
2. Polish costs 18-224 s of route time; a candidate filter by real slack
   (not crit, which is relative) would cut it.
3. The LAB clock inversion for the falling-edge TCK domain (board.md 7.4).
4. A fast-corner sta (needs fast cell delays); D11's 300 ps margin stands in.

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

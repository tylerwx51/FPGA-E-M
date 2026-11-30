# qcvFitter router (K4)

`qcvfitter route` is a negotiated-congestion router (PathFinder, in the
RWRoute style) over Mistral's routing graph. Code: `src/route/`, command
`src/cmd/route.cc`, tests `tests/test_route.cc` and `tests/k4.cmake`.

## Commands

```
qcvfitter route --from-route <in.route> [--reroute] [--permute-alm] [--lock-clocks] -o <out.route> [--check]
qcvfitter route <netlist.json> <in.pack> <in.place> [--fixed in.route] [--sta f] -o <out.route>
qcvfitter route check <in.route> <out.route> [--permute-alm]
qcvfitter route endpoints <in.route> -o <out.route> [--lock-frac F] [--seed S] [--region x0 y0 x1 y1] [--keep-clocks]
options: --threads N --max-iters N --timing --sta f --pres F --pres-mult F --pres-max F --hist F
         --astar F --margin N --margin-max N --hot R --hot-after N --quiet
```

- `--from-route` (front end a): each net's sources are the root lines of its
  tree, its sinks its `pin` lines plus `bpin ... out` nodes; `bpin ... in`
  adds a source. `--reroute` discards unlocked trees down to the roots; leaves
  of a discarded tree that no pin accounts for become node sinks. Without
  `--reroute`, unlocked trees are kept as a starting route (legal parts only).
- `route endpoints` makes test inputs from a full routing (e.g. `rbf2route`
  of a Quartus bitstream): roots and pins only, leaves without a pin as
  `bpin out`, a `meta reference_nodes N` line (the route command then prints
  the node count against it). `--lock-frac` keeps a random fraction of nets
  whole and locked; `--region` makes nets lying entirely inside the rectangle
  routable in region `R` and locks the rest; `--keep-clocks` keeps clock trees.
- `route check` is the independent checker (below). `--check` runs it on the
  router's output.

## Algorithm

- **Graph** (`graph.cc`): 1,798,346 nodes, 25.5 M edges, dense ids through
  an open-addressing table, fanout CSR with leaves (GOUT, TCLK, ...) at the
  end of each list and a fanin CSR. Built in 0.4 to 0.8 s.
- **Connections.** A net has source nodes and sinks; a sink is a set of
  equivalent nodes. Each net keeps a tree (node -> parent, reference count =
  connections through the node). Node occupancy counts nets, not
  connections, so a net shares its own wires for free.
- **Search.** A* from every node of the net's current tree (so trees come
  out Steiner-like) to any free candidate of the sink set, confined to the
  connection's bounding box (roots + candidates + margin, default 10 tiles,
  grown by one tile each time the connection is rerouted for congestion, up
  to 12) and to the net's region. Leaf fanouts are only looked at from nodes
  that feed a target. Trees over 1000 nodes (clock nets, the 4,011-sink data
  net) start from the tree nodes nearest the sink plus the roots, and any
  other tree node the search reaches becomes a start.
- **Cost** of entering node v: `b(v) (1 + hist(v)) (1 + pres * occ(v))`,
  `b = 1` per node (the target metric is node count). `pres` starts at 0.5
  and grows by 1.6x per iteration to 1e6; `hist += 0.5 * overuse` after each
  iteration. Timing-driven mode (`--timing`, criticalities from `.sta`
  `net` lines): `(1-c) * congestion + c * delay(v) / 200 ps`.
- **Lookahead** (`lookahead.cc`): VPR-style map lookahead. Per node type and
  tile offset, the cheapest cost to any GOUT, by Dijkstra from 264 sample
  nodes near the die centre (4.6 s on 16 threads, cached in
  `~/.cache/qcvfitter/lookahead-<model>.bin`, keyed by graph shape and cost
  table). A* uses 1.2x this. It is a lower estimate on the samples, not a
  proven bound. Targets other than GOUT (TCLK, node sinks) use 0.1 per tile
  of Manhattan distance.
- **Rip-up.** Each iteration reroutes only connections whose path uses an
  overused node, or, from iteration 4, a node on a tile that had an overused
  node in the previous iteration (`--hot R`, radius R tiles, default 0 = the
  tile itself). Within a net, all its selected connections are ripped before
  any is rerouted (otherwise a shared trunk through an overused node never
  moves). The hot-tile rule was the step that made the full design converge:
  with only the overused nodes ripped, the overuse stalled at 400 to 2,800
  nodes (it moved around every iteration; rerouting one conflict displaced
  another net in the saturated engine area). Ripping all connections first,
  VPR-style, was much worse (stalled at ~3,500).
- **Equivalent sinks.** A sink is a set of nodes; the search takes any
  candidate not already in the net's own tree. Two nets on one candidate is
  ordinary overuse, two connections of one net on one candidate is excluded,
  so the result is a one-to-one assignment within each set.
- **Locked nets** block their nodes for everyone. **Regions** confine every
  node of the net (by the node's x, y). **Boundary pins:** `in` = an extra
  source, `out` = a node the net must reach.
- **Threads.** Nets whose box lies in one of 16 fixed tiles (4 x 4 at
  net-centre quantiles) route as 16 tasks; the others go in rounds of nets
  with disjoint boxes (4 x 4-tile claim grid; the list is sorted by box size
  class, then by bit-reversed Morton order of the box centre). A search never
  leaves its net's box, so nets of one round touch disjoint nodes and the
  result does not depend on thread timing. **It does not help yet** (see
  results): the work is in the congested area, where boxes overlap, so the
  rounds hold 1 to 3 nets in the late iterations.
- **Delay model** (`delay.h`): an interface returning ps per routing node;
  the default is nextpnr-mistral's per-type table that qfit uses. K5 can
  replace it without touching the router.

## Clock networks

Clock nets (any node of type GCLK, RCLK, PCLK, SCLK*, HCLK*, BCLK*, XCLKB*,
TCLK, PMUX, GCLKFB, RCLKFB) are **routed through the global network** by the
same search: from the GCLK root (the clock-mux output; the endpoints file
keeps it as the root) to the TCLK nodes behind the LAB/M10K `CLKIN` pins.
The full design's 5 clock nets (4 GCLK, 1 GCLKFB; 4,456 sinks on the main
one) route this way; the main clock costs 1 s in the first iteration.
`--lock-clocks` instead keeps each clock net's input tree locked and routes
everything else around it (test `route_calib1_lock_clocks`).

## Checker (`check.cc`)

Independent of the router: it reads Mistral's mux source lists itself
(sorted arrays, no shared code with `graph.cc`) and checks, per output net:
every node exists; every non-root node's parent is one of its real sources;
every root is an input root or `bpin in`; every input pin is listed and its
`pnode_to_rnode` is in the tree (with `--permute-alm` the pins of an ALM's
eight data inputs may permute, so it compares the count per ALM); every
`bpin out` node is in the tree; no node is in two nets, including nodes
driven through fixed links by a used node; locked nets are unchanged
(node/parent sets); region nets stay inside; the output has exactly the
input's nets. `test_route` shows it catches each of these when the result is
corrupted on purpose.

## Results (5CSEBA6, 16-core host shared with other jobs, load 9 to 30)

Routing Quartus's endpoints from scratch (`route endpoints` of `rbf2route`
output, then `route --reroute --check`); every result passed the checker.

| Design | Nets | Connections | Iterations | Nodes | Quartus | Diff | Route time |
|---|---|---|---|---|---|---|---|
| calib1 | 3,932 | 9,925 | 6 | 33,840 | 33,536 | +0.9% | 0.4 s |
| calib_logic | 561 | 2,019 | 9 | 6,332 | 6,159 | +2.8% | 0.3 s |
| calib_arith | 4,505 | 10,059 | 6 | 36,244 | 35,764 | +1.3% | 0.5 s |
| calib1, `--permute-alm` | | | 7 | 32,799 | 33,536 | -2.2% | 0.4 s |
| calib_logic, `--permute-alm` | | | 7 | 5,983 | 6,159 | -2.9% | 0.2 s |
| calib_arith, `--permute-alm` | | | 7 | 35,136 | 35,764 | -1.8% | 0.5 s |
| **fdtd2d `base.rbf`** | 114,620 | 210,523 | 101 | 767,434 | 766,439 | +0.13% | 208 s |
| fdtd2d, `--permute-alm` | | | 70 | 744,353 | 766,439 | -2.9% | 73 s |

Full design, defaults (`--reroute --check`): 210 s wall including 2 s of
graph load, peak 1,325 MiB, check 1.1 s. CPU time equals wall time (102%):
the 16 threads give no speed-up yet. Single-thread runs of variants
(`--threads 1`): hot radius 0: 164 s CPU, 83 iterations, 767,717 nodes;
radius 1: 235 s, 69 iterations, 766,077 nodes; radius 1 with pres capped at
1000: 228 s, 56 iterations, 766,129 nodes. Iteration counts vary a little
with thread count (the round composition changes the order).

Overuse curve, full design (iteration: overused nodes, nodes in use):
1: 48,310, 659k; 2: 24,807; 3: 11,491; 4: 4,536; 5: 1,504; 6: 566;
10: 139, 766.7k; 20: 61; 30: 32; 40: 18; 50: 11; 60: 6; 80: 8; 90: 2;
100: 1; 101: 0, 767.4k. The tail (iterations 40 to 100, single-digit
overuse) takes about a third of the time.

Incremental (`route endpoints --lock-frac 0.9 --seed 3`): 103,115 nets
locked, 11,505 rerouted (20,451 connections) in 9 iterations, 1.4 s; 766,322
nodes; check OK.

Region (`--region 35 45 40 50`): the 340 nets lying entirely in the 6 x 6
tile rectangle routed confined to it, 114,280 locked; 3 iterations, 0.2 s;
check OK (no node outside the region).

`test_route` also covers: 90% locked and region on calib_logic, boundary pins
(a net entering through a `bpin in` with its root removed, then also leaving
through a `bpin out`), timing-driven mode, and input errors (a source shared
by two nets is reported, not routed).

## Where the time goes, and next steps

- Late iterations reroute a few thousand connections in the congested engine
  area, each a near-Dijkstra search over its box (high `pres` and `hist` make
  the lookahead small next to real costs): ~50 ms each, serial because the
  boxes overlap. Options: scale the lookahead by local history; fine-grained
  locking or optimistic parallel search instead of disjoint boxes; route the
  hot area's nets as one sub-problem.
- With ALM input permutation (the netlist front end will have it) the
  calibration designs need 2 to 3% fewer nodes than Quartus, and the full
  design converges in 73 s (70 iterations, 744,353 nodes, check OK). That
  run treats all eight data inputs of each ALM as interchangeable, which is
  more freedom than the real LUT modes give (legality not checked), so it is
  an optimistic bound, not a result.

## Netlist front end (`frontend_netlist.cc`): untested

Written against `docs/formats.md` before prepack and the placer produce
files; nothing has exercised it. Assumptions K6 must confirm:

- ALM outputs: combinational outputs and `ff0` leave on `FFT0`/`FFB0`; `ff1`
  on `FFT1`/`FFB1` and its local copy `FFT1L`/`FFB1L` (both as sources).
- LUT and adder inputs of a half form one permutable set: top
  {A, B, C, D, E0, F0}, bottom {A, B, C, D, E1, F1}; one connection per net
  per half. Whether a given mask/mode really allows every permutation is
  **not checked** (nor in `--permute-alm`, which treats all eight data inputs
  of an ALM as one set to exercise the mechanism).
- FF `CLK` -> LAB `CLKIN.0/1`, `ACLR` -> `ACLR.0/1`, `ENA` -> `DATAIN.0..3`,
  each as a set over the LAB-wide lines, one connection per net per LAB.
- Not handled (warnings): M10K, MLAB write ports, DSP, GPIO, PLL, HPS ports,
  FF `SCLR`/`SLOAD`/`SDATA`, FF data from outside the ALM, top-level ports.
- `--fixed` route: its locked nets keep their trees, its regions and bpins
  apply, unlocked trees are starting routes.

## Shared-file changes

- `src/formats/route.{h,cc}`: `net NAME [L] [region=R]` (new optional
  `region=`; `RoutedNet::region`), documented in `docs/formats.md` section 5.

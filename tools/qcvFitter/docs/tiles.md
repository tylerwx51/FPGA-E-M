# Design D tiles (D2-D4): floorplan, tile fit, stamping, cache

A kept module with N instances (docs/modules.md) is fitted once per
translation class inside a region, stored relative to the region, and
stamped at every instance of the class. Code: `src/tile/`, `src/cmd/tile.cc`.
Tests: `tests/test_tile.cc`, `tests/d2.cmake`, `tests/d2/`.

## 1. Budget (written before any code, 30 Nov)

Scripts: `tests/d2/budget.py` (device column model from G2, which matches
Mistral's 4,191 LAB tiles), `tests/d2/qref.py` (Quartus's placement, from
`unfit` of `hw/fdtd2d/build/qfit-base/base.rbf`).

### 1.1 What one engine needs, and what the device offers around a DSP column

One `fdtd_engine` (D1, d204602): 3 DSP blocks (6 rows of one DSP column),
9 M10K, 6 memory LABs (MLAB tiles), and 1,004 ALMs (`prepack --local on`) or
923 (dense; inside a module dense packing cannot glue engines together).
The area package's target is 880.

The binding facts:

- **DSP supply.** 32 x 3 = 96 of the 112 DSP blocks, plus 3 for the core.
  The short columns (x = 54, 86, below the HPS) hold 34 blocks but only 15
  in rows 2..31 per column, i.e. 5 engines per column at most. So **at least
  22 engines sit on the tall columns x = 20 and x = 32**, which are 12
  columns apart.
- **Translation (G2).** Shifts only along a DSP column, by multiples of 4
  rows, inside one span (rows 2..31 or 33..76); not across row 32, not into
  rows 77+, not with x <= 10 in rows 15..31, not right of x = 34 in rows
  33..37. Every tile therefore has the DSP column of its engine inside it and
  a height that is a multiple of 2 rows.
- **Width per tile.** A 6-row tile cannot be wider than the gap between DSP
  columns allows. In a 6-row band, x 11..50 must hold the two tall-column
  engines and x 51..88 the two short-column ones. Splitting the band at
  equal LAB counts:

| Tile (DSP column) | x range | LAB columns (MLAB) | LABs, 6 rows | M10K, 6 rows |
|---|---|---:|---:|---:|
| x = 20 | 11..29 | 16 (4) | 96 | 12 |
| x = 32 | 30..50 | 16 (3) | 96 | 18 |
| x = 54 | 51..70 | 17 (3) | 102 | 12 |
| x = 86 | 71..88 | 16 (5) | 96 | 6 |

Narrower bands (x 11..26 / 27..43, Quartus's neighbourhoods) give 78-84
LABs and do not hold one engine at any size measured.

### 1.2 Fill at each engine size (plan P5: 12 + 11 + 5 + 4 = 32 tiles, 6 rows each)

| ALMs per engine | Fill of the tiles' LAB slots | LABs outside tiles for the glue (5,944 ALMs) |
|---:|---|---|
| 1,004 (local pack) | 98-105% | 1,089 LABs: 55% |
| 923 (dense pack, today) | **90-96%** | 55% |
| 880 (area target) | **86-92%** | 55% |
| 800 | 78-83% | 55% |

Outside the tiles: 1,089 LAB tiles (x 1..10, rows 32 and 75..80 on the
left, x 51..88 rows 26..36 on the right and the unused right slot), 127
M10K (the glue needs 73) and 16 DSP blocks (it needs 3). The glue fits
comfortably; the tiles do not.

**Quartus** puts the engines where this plan does: the LAB tiles each DSP
block talks to span x 12..22 on column 20, 30..41 on column 32, 52..63 on
54 and 78..87 on 86 (medians), about 10 columns by 4 rows. It fills the
engine area (x 11..50, rows 2..76) to **97%** of its ALM slots (2,394 of
2,395 LABs in use, 9.7 ALMs per LAB), with an engine of about 840 ALMs.

### 1.3 Translation classes per shape

| Shape | Classes | Instances |
|---|---|---|
| 6 rows, one engine (P5) | 2 per span and column (start row mod 4): x20 lower 2, upper 2; x32 lower 2, upper 2; x54 2; x86 2 = **12** | 32 (12, 11, 5, 4) |
| 12 rows, two engines | 1 per span and column: 6 (x54/x86 lower spans hold 2 pairs + 1 single each) | 16 pairs, plus singles |
| 8 rows, one engine | 1 per span and column | 22 at most (wastes a DSP block per tile: 96 cannot be reached) |

A 12-row two-engine tile is the same area per engine as two 6-row tiles,
needs a two-instance unit, and still leaves odd instances; the 6-row tile is
the unit here (12 fits at most, in parallel).

### 1.4 Chain and broadcast nets

Engines are chained (148 nets from engine k to k+1). In P5 consecutive
engines are stacked on one DSP column (rows 6 apart), so a chain net goes
from one tile to the tile directly above or below: boundary pins on the top
and bottom edges of a tile, about 6-12 rows of wire. The four column stacks
are joined at their ends (four long hops: x20 top -> x32, x32 bottom ->
x54, x54 -> x86). The 118 broadcast nets from the core reach 32 tiles in
four columns; with the core outside the tiles (x 1..10 and x 51..88 rows
26..36), the longest broadcast wires cross half the die. Registering them
per column (RTL, docs/modules.md 9) would help timing; it does not change
the budget.

### 1.5 Verdict

- **At today's area (923 ALMs dense, 1,004 local) the 32-tile floorplan
  needs 90-96% LAB fill inside every tile** (98-105% with the local pack).
  Quartus works at 97% in the same area; our kernel has not routed above
  about 90% (docs/m1.md: 90% needs E3 from 40 inputs; flat d204602 at 90%
  overall does not route, docs/flow.md 9.6a). So the budget does **not
  close with margin** at today's area.
- **At 880 ALMs it is 86-92%**, borderline; **it closes at about 800 ALMs
  per engine (78-83%)**, or 8,000 ALM slots of slack in the tiles.
- What is built anyway: the floorplan P5 (all 32 regions and their classes),
  the tile fit attempted on the real regions at today's area, and, where a
  tile does not route at 96%, the largest subset: the tiles that route are
  stamped and the rest of the design is fitted around them (section 6).

Correction found while building the floorplanner (section 2): the x = 86
band (x 71..88) holds one M10K column, 6 blocks per 6 rows, and the engine
needs 9. Those tiles must be 10 rows tall (3 of 5 DSP blocks used), which
gives column 86 three tiles instead of five; the plan that results is 12 + 13
on the tall columns (two of them one-member classes at the top edge), 5 on
x = 54 and 2-3 on x = 86. The verdict does not change.

## 2. Floorplanner (D2): `qcvfitter tile floorplan`

```
qcvfitter tile floorplan <netlist.json> -o <f.floorplan> [--svg f.svg] [--fill F] [--only M] [--max-tiles N]
                         [--min-instances N] [--min-rows N] [--lab-inputs N] [--module-local on|off]
qcvfitter tile check <x0> <y0> <x1> <y1> <dx> <dy> [--timing]        one region and shift (G2's check)
```

Input: a hierarchical netlist (docs/modules.md) and the module packs
`pack_design` makes (the glue and each kept module packed as `build` packs
them). Nothing is specific to fdtd2d; the unit is "a kept module with N root
instances" (at least `--min-instances`, default 2; modules holding blocks
other than M10K and DSP are left to the glue).

- **Region check** (`src/tile/region_check.*`): G2's `region_cmp` as a
  library, unchanged rules: same block types and bels per tile, every data
  node owned in the box at the same (type, z) in the shifted box with the same
  port, inverter and sources among nodes owned in the box, no extra nodes;
  clock taps (TCLK, XCLKB*) the same structure. Built in 0.07 s. Test `tile`
  reproduces G2's table (15 cases: the valid shifts and each kind of break).
- **Anchor**: the scarcest hard block the module uses (DSP, else M10K, else
  none). A tile holds k anchor blocks of one column (k = the module's count,
  at least `--min-rows`, default 4 = the graph's vertical period, and at
  least the longest carry chain in rows).
- **Spans and bands**: per anchor column, runs of evenly spaced blocks.
  Spans whose rows overlap share the x axis: their outer edges are trimmed
  from the device edge inward while slot pairs (row difference a multiple of
  4) do not translate (keeping the outermost x where all pairs but one pass,
  so one edge slot does not cost the whole span a column), then the trimmed
  range is split between the columns at equal LAB-tile shares.
- **Width**: the narrowest x range around the anchor column, inside its
  band, that holds the module at the fill target (`--fill`, default 0.9) in
  every slot of the span; the whole band (and a note) when none does. Where
  the band cannot hold the module's M10K or MLAB memories in k blocks' rows,
  the span uses taller tiles (more anchor blocks, unused ones wasted).
  LAB-only modules: tiles of 4 rows (or the chain length), at least square
  and at least `port bits / (2 x rows)` wide (measured: 48 port bits do not
  route in 4 x 4 LABs, do in 4 x 6 at every seed).
- **Classes**: slots of one column, span and shape are compared with each
  class's first slot (`compare(rep, 0, dy)`), union by stampable. After
  selection every member is checked again against the representative (the
  lowest member) with the timing comparison too (delay data differs, as G2
  found; it is reported per class, not used).
- **Selection**: slots in snake order (left to right, up one column, down
  the next; LAB-only: strips with the largest classes first), one-member
  classes dropped first, then slots from the end; instances in instance-path
  order with numbers compared as numbers, so instance k and k+1 are
  neighbours (the fdtd2d engine chain). Instances beyond the slots are glue.
- **Glue**: the device minus the tiles, as rectangles (row runs merged).
- **File** (`.floorplan`): `module`, `class` (representative region,
  members, clock, timing difference), `inst` (path, module, class, region,
  shift), `glue`, `note` lines; `bind_floorplan` finds the instances again
  by path and checks the module hashes. `--svg`: the device's block columns
  with the tiles coloured by class.

## 3. Tile fit (D3): `qcvfitter tile fit`

`fit_tile` (`src/tile/tilefit.cc`) fits a module's definition netlist with
its module pack in the representative's region:

1. **Place** with the placer's command defaults (E4 chains, timing weight 4)
   and `Inputs::region` = the region; the independent placement check.
2. **Physical endpoints** (`flow::physical_endpoints` on the definition):
   input port nets have no source in a module (no pad); physmap now passes
   them on without a root, and keeps output port nets that no logic inside
   reads (shared change, below). A port net used both as a clock and as data
   is refused (not stampable).
3. **Clock ports** are not routed in the tile: their pins (LAB `CLKIN`
   lines, block clock inputs) are kept as a net with pins only. The global
   network (GCLK -> SCLK -> HCLK -> TCLK) differs per clock sector (G2 step
   4), so it is the glue's; the taps are the same in every member.
4. **Boundary pins** (one per port net): a general wire (H3, H6, H14, V2, V4,
   V12) owned in the region,
   - on the tile's side: an input pin must reach every (sampled) sink of its
     net, an output pin must be reachable from the net's drivers, by a search
     over the region's nodes that does not pass through other nets' sources
     or pins already given (after all are chosen, every net is checked again
     and broken ones are reassigned, up to 4 rounds);
   - on the glue's side, at every member's position: a search from the pin
     through nodes outside every tile (backwards for inputs, forwards for
     outputs), within 8 tiles, must reach 8 general wires 3 or more tiles away
     (a neighbour outside the tile is not enough: H14.13.17.0 next to a pe
     tile is fed only by one LAB's own outputs);
   - nearest the net's tile-side ends, spread (a cost per pin already in the
     same tile).
5. **Route** inside the region (`route::Problem` region for every net,
   boundary pins as sources and node sinks, exchangeable ALM pins as in the
   netlist front end), then the independent route check.
6. **Timing inside the tile** (`sta`): the clock ports at `--period`, and
   `--budget` (0.3) of it given to the outside at every boundary
   (`set_input_delay`/`set_output_delay` on the module's ports).
7. **Stored relative** to the region's corner with module-local names:
   `tile.place`, `tile.route` (with the `bpin` lines and the clock nets'
   pins), `tile.info` (module and hash, cache key, class, region, numbers).

## 4. Stamping, cache, glue routing (D4)

- **Stamp** (`stamp_tile`): placement and routing translated by the class
  shift; objects `<instance>.<object>`, internal nets `<instance>.<net>`,
  port nets through the instance's net map (docs/modules.md 9). Every
  translated node must exist, every edge must be a real mux edge (the
  parent is in the child's fanin), every pin must map to the translated
  routing node, every site must exist. A failure is a bug of the class
  definition; it is reported and the net's stamp is not used (repair).
- **Cache**: one directory per class, `<cache>/<module>-<key>`; the key
  hashes the kernel version, the module hash, the representative region,
  the members' shifts, the floorplan's layout (boundary pins avoid the other
  tiles) and the options that change the result (seed, LAB input limit,
  router iterations). An entry is complete when `tile.info` exists and has
  the key. Classes not in the cache are fitted in subprocesses
  (`qcvfitter tile fit`, `--tile-jobs`, default 4, one thread each).
- **Glue placement**: the stamped objects locked (`--fixed`, region
  `tiles`), everything else in the default region `glue`.
- **Glue routing** (`route_glue`): physmap of the whole design; pins inside
  tiles come from the stamps (the tile's LAB line choices are the ones asm
  must encode), glue pins and roots from physmap. Per net: a port net enters
  a tile at its boundary node (a node sink of the glue's part) or leaves it
  there (a source); clock nets are routed from the clock buffer to the glue
  pins and every stamped clock pin; internal tile nets, and the tile part of
  port nets without the boundary node, are locked trees. A boundary node goes
  to the glue only when the net has a glue part (else the tile keeps it).
  The glue router may use free nodes inside tiles (the tiles of d204602 abut
  on every side, so there is no other way between them). Results are merged
  per net at the boundary nodes and checked by the independent route
  checker against the stamps' and physmap's roots and pins.
- **Repair**: a net the glue cannot complete through its boundary pins loses
  its stamped boundary parts and is routed whole by the glue (2 more passes
  at most). With the boundary-pin rules above the D2 design needs none.
- **Router change**: a single-candidate node sink that is not a block input
  and that the net's own tree already passes through counts as reached
  (before, it was "taken by another sink of this net" and never routed).

`qcvfitter build --tiles` runs these instead of prepack and route:
`--tile-cache dir` (default `<out>/tiles`), `--tile-fill`, `--tile-max`,
`--tile-only M`, `--tile-min-rows`, `--tile-jobs`, `--tile-period ns`,
`--tile-seed`, `--tile-iters`, `--tile-lab-inputs`, `--tile-module-local`.
Outputs besides build's: `<name>.floorplan`, `.floorplan.svg`, `.tiles`
(class -> cache entry), `.tiles.txt` (per class: hit or fit, numbers),
`.fixed.place`, `.pack.modules/`. `qcvfitter tile route <json> <prefix>`
reruns the routing step alone.

## 5. Stamped copies are identical: `qcvfitter tile compare`

```
qcvfitter tile compare <dec.json> <dec.pack> <dec.place> <dec.route> --a x0,y0,x1,y1 --b x0,y0,x1,y1 [--tile <cache entry>]
```

On the files `unfit` decodes from the assembled bitstream (bitsim writes
them): every object placed in box A against the object at the translated
site in B (ALM slot contents with cell types and parameters, LUT masks,
extension keys except asm's hints of free muxes; blocks with their roles'
cells), and, with `--tile`, the tile's own routing: for each node of the
tile's nets, the parent the bitstream selects at A and at B (an input
boundary pin's parent is the glue's), and each tile pin present. The
global clock routing is the glue's and is not compared.

## 6. The synthetic test design (accept: machinery correct and general)

`tests/designs/d2_tiles/d2_tiles.sv`: `pe` x4, chained (a 256 x 16 delay
line in M10K and a signed 18 x 18 multiply-accumulate in a DSP block, one
broadcast coefficient), `mix` x3 (LAB-only scrambler); hierarchical
synthesis `QCV_HIER=1 QCV_HIER_MIN=64 synth/generic.sh`, committed as
`tests/d2/d2_tiles.json`. ctest `d2_e2e` (`tests/d2/e2e.sh`, 85 s) and the
unit test `tile`:

| Step | Result |
|---|---|
| floorplan | pe: DSP anchor, 4-row tiles x 14..20, 4 members in **one class** (rows 2, 6, 10, 14); mix: 4 x 7 LAB tiles x 22..28, 3 members in one class; every member verified against its representative |
| tile fits | pe: 40 ALMs, routed inside its region in 14 iterations, 83 boundary pins, slack +8.8 ns at 20 ns with 30% budgets; mix: 21 ALMs, 5 iterations, 48 boundary pins, +12.2 ns; 1.8 s each (subprocesses) |
| stamping | 7 instances; 6,757 nodes, 5,680 edges, 1,104 pins, 231 sites verified at their targets, 0 errors |
| glue | 358 glue nets, 908 locked tile trees, 436 boundary nodes; converged in 4 iterations, 0 repaired; independent route check OK |
| sta, asm, drc | clk50 +9.34 ns (flat build of the same netlist: +11.87); drc 17/17 rules |
| bitsim | 2,000 cycles against the RTL: 0 differing, 1,985 output changes |
| copies identical | decoded from the bitstream: every pe member against the representative: 1,561 routing entries and 42 objects identical up to translation; mix: 563 and 21 |
| cache | second build: "2 classes, 2 from the cache, 0 to fit" (tiles step 6.3 -> 2.6 s); one LUT bit flipped in mix (`tests/d1/variants.py`): "1 from the cache, 1 to fit", the mix class |

Build times (4 threads, shared desktop): tiled 28.1 s (tiles 6.3, place
1.4, clocks 1.4, route 2.5, sta 2.5, asm 1.8, drc 12.3), from the cache
24.4 s; flat 22.0 s. Routing nodes: tiled 9,428, flat 5,950 (each tile's
unread outputs are routed to their boundary pins, and every port net goes
through a boundary node: a cost of the method on a design this small).

## 7. d204602 (30 Nov; shared desktop, `ulimit -v 8000000`, 4 threads)

Netlist: `QCV_HIER=1 synth/run.sh` of d204602's `hw/fdtd2d` (20 s).

### 7.1 Floorplan (`tile floorplan --only fdtd_engine`, 2.3 s; picture `docs/tiles-d204602.svg`)

At the default fill target the floorplanner finds the plan of section 1:
32 of 32 engines in 6-row tiles (10-row on column 86), **13 classes**, every
member verified against its representative (clock taps the same; delay data
differs in 5-26% of the nodes, as G2 found), tile LABs 96..110, fill up to
96% (the note says the bands are too narrow).

| Column, span | Tile x | Classes (start rows) |
|---|---|---|
| 20, rows 2..31 | 11..30 | {2, 14, 26}, {8, 20} |
| 20, rows 33..80 | 11..29 | {33, 45, 57, 69}, {39, 51, 63}, {75} (top edge) |
| 32, rows 2..31 | 31..51 | {2, 14, 26}, {8, 20} |
| 32, rows 33..80 | 30..50 | {39, 51, 63}, {45, 57, 69}, {75} |
| 54, rows 2..31 | 52..70 | {2, 14, 26}, {8, 20} |
| 86, rows 2..31 | 76..88, 10 rows | {2, 22} |

### 7.2 Engine tile size (class 0 of column 20, `tile fit`)

| Tile | ALMs (pack) | Region LABs | Result |
|---|---:|---:|---|
| 6 rows, 46 inputs, dense pack | 944 | 102 | placed; 3,418 overused at iteration 1, 2,534 after 300 |
| 6 rows, 36 inputs, local pack (build's rules) | 1,089 | 102 | does not place (1,020 ALM slots) |
| 8 rows, x 11..30 | 1,089 | 136 (80% of the slots) | 2,580 overused at iteration 1, 684 after 200 |
| **12 rows, x 11..29** | 1,089 | 192 (57%) | **routed in 7 iterations, 0.75 s; fit 12.8 s** |
| 12 rows, x 11..30 | 1,089 | 204 (53%) | routed in 10 iterations |

So with this kernel an engine tile routes at about 55-60% of its region's ALM
slots, not 90%: at today's size an engine needs about 190 LAB tiles, twice
the 96-110 the device can give 32 of them. The confined region costs more
than density alone: wires owned outside the region cannot be used however
close they pass, and every port net takes a boundary wire.

### 7.3 Build with 12-row tiles (`build --tiles --tile-only fdtd_engine --tile-min-rows 12 --tile-fill 0.6`)

16 slots (12-row tiles hold 6 DSP blocks, 3 used), 9 classes.

| Class (region) | Members | Result | Fit time |
|---|---:|---|---:|
| 0 (x 11..29, rows 2..13) | 2 | routed, 10 iterations, 25,882 nodes | 11.8 s |
| 1 (x 11..29, rows 33..44) | 3 | routed, 8 iterations | 11.8 s |
| 2 (x 11..29, rows 69..80) | 1 | routed, 13 iterations | 11.5 s |
| 6 (x 31..51, rows 2..13) | 2 | routed, 21 iterations | 13.9 s |
| 8 (x 71..88, rows 2..13) | 2 | routed, 23 iterations | 11.1 s |
| 3, 4, 5, 7 (column 32 upper, column 54) | 6 | 5-11 overused nodes after 300 iterations (TD, H6) | 30-40 s |

- **Stamped: 10 instances** of 5 classes, **268,537 nodes, 217,917 edges,
  61,972 pins and 11,010 sites verified** at their targets, 0 errors, 0.46 s.
  Tiles step 64 s (9 fits, 4 at a time).
- Placement per tile: HPWL 10,561-12,272 (K3b's one engine in an 84%
  region: 12,005), 141-153 LABs used.
- Timing inside a tile (`sta`, pixel clock 13.468 ns, 30% of the period
  given to the outside at every port): WNS -7.0 to -13.4 ns, 300-350 of
  5,446 endpoints failing. The figure includes the port budgets (4.0 ns on
  each side); paths between registers inside the tile were not separated.
- **Where it stops: the glue placement.** The engines without a tile and
  the core must go into the glue region: in a first run (before the
  boundary-pin rule of section 3 was relaxed, 3 classes and 6 engines
  tiled) 26 engines and the core, about 34,000 ALMs, in about 3,000 LAB
  tiles: `place: no legal slot for ALM u_core.g_eng[19]... in region glue`
  after 200 s; in the run above (10 tiled) 22 engines and the core, about
  29,700 ALMs, in about 2,300 LAB tiles: refused after 5 s on an engine
  carry chain whose LAB needs 40 inputs under build's 36.
  Nothing after placement ran, so there is no route, sta, asm, drc or pin
  simulation of d204602, no cross-boundary slack and no whole-design node
  count. The flat build does not route either (docs/flow.md 9.6a).

### 7.4 Rebuilds (same flags, cache kept between runs; each build stops at the glue placement)

| Change | Synthesis | Tiles step | Classes fitted |
|---|---:|---:|---|
| none (first build) | 20.1 s | 64.7 s | 9 of 9 |
| a constant inside the engine (`OP_MAX_W` - 2, scratch tree) | 19.5 s | 72.6 s | 9 of 9 (new module hash) |
| a constant outside (`video.sv`) | 17.9 s | **4.1 s** | 0 (9 from the cache) |

A change inside the engine costs every class of the engine (9 fits, 4 at a
time, about 70 s here; one class, not one per instance). Routing nodes:
an engine tile uses 25.9-28.5k nodes, of which 430 are boundary pins;
Quartus's whole fit uses 766k (about 20k per engine if the engines take
their 85% share).

## 8. Shared files changed

| File | Why |
|---|---|
| `src/flow/physmap.cc` | a net driven by a top-level port without a pad (only in a kept module's definition) is passed on without a root; nets on output ports that nothing inside reads keep their roots (the tile fit gives both a boundary pin) |
| `src/route/router.cc` | a single-candidate node sink (not a block input) that the net's own tree already passes through counts as reached; before, a boundary pin on the path to the net's other sinks could never be routed |
| `src/cmd/build.cc` | `--tiles` and `--tile-*`: the tile steps instead of prepack and route, `--fixed` for the placer |
| `src/cmd/commands.h`, `src/main.cc` | the `tile` command |
| `synth/hier.py` | auto-numbered names ranked per name family: identical instances (`$procmux$21` against `$procmux$19`) were split into variants |

## 9. Open

- **Engine area.** Tiles route at about 55-60% of a region's ALM slots; 32
  engines need about 800 ALMs at 85% or a better in-region router. Measured
  next steps: the router inside a region (TD and H6 overuse in the last 5-11
  nodes), and boundary pins on the router's choice (an output pin as a set of
  candidates, as for LUT inputs).
- **Abutting tiles** (column 32 upper, column 54) have little glue room
  around them; the glue reaches their pins through other tiles' free nodes.
- **Unused DSP blocks inside taller tiles** are lost to the glue (12-row
  tiles waste 3 of 6); regions that leave them out (L-shaped) would need the
  region check on unions of rectangles.
- **Tile timing**: separate register-to-register slack from the port
  budgets; take the period from the design's clocks instead of
  `--tile-period`.
- **Classes that fail** are given to the glue as a whole; a refit with
  another seed or a taller tile would be the next fallback.
- Module outputs nothing reads are still routed to their boundary pins in
  every copy (a few nodes each).

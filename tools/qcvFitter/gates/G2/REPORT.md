# G2: tile translation on Mistral's Cyclone V routing graph

Device 5CSEBA6U23I7 (Mistral die `sx120f`, 90 × 82 tiles, 1,798,346 routing
nodes), Mistral rev ebfc0dd.

## Answer

- **Translation along a DSP column holds, with period 4 rows.** Shifts by 2
  rows fail even though DSP blocks are 2 rows tall: vertical wires (V2/V4)
  enter the horizontal muxes with a 4-row stagger. Any shift by a multiple of
  4 rows inside one DSP span maps an engine-sized region onto an identical
  one, apart from the edge rows listed below.
- **No shift moves a region from one DSP column to another**, for any of the
  six column pairs and any dy in −8..8. The block-type columns next to each
  DSP column differ within 2 columns, and the routing differs even between
  LAB-only strips whose column types repeat. Ignoring track numbers does not
  rescue it, so it is structural and not a labelling artifact.
- **Row 32 splits the tall columns.** DSP blocks sit on even rows below it
  and odd rows above it, and nothing maps across it.
- So the tile classes are not four: they are **two per DSP span**, twelve
  for the 32 engines at a 6-row pitch (table below).
- Under every valid shift the **clock taps** (TCLK, XCLKB1, XCLKB2A/B) are
  the same, with their sources at the same relative positions. The **delay
  data is not the same**: 0.6–28% of nodes in a region differ, mostly the length
  of vertical wires that cross wider row gaps.
- Random-route check: **all 15 claimed-valid shifts pass 3000/3000**
  (45,000 routes, 419,050 hops). Nine of the ten claimed-invalid shifts fail
  routes; the tenth differs in one mux that the sampling never hit.

## Method

`g2tiles.cc` loads Mistral's graph and works on it three ways.

1. **Tile signature** (`out/sigmap.csv`). For every tile, hashes of: block
   type and bels; every data routing node the tile owns, with its *set* of mux
   sources as tile-relative references `(type, dx, dy, z)`, inversion and
   driver polarity; block port to routing mapping (`rnode_to_pnode`, the
   port table and port-to-port links); clock taps with sources as
   `(type, z)` (structure) and as relative references (exact); per-node
   timing data; mux encoding (pattern, slot order, bit offset). The mux
   pattern and slot order are kept out of the routing hash because they only
   decide the configuration bits, which Mistral encodes per node. `stamp_sig`
   combines block, routing, ports and clock structure.
2. **Region check** (`region_cmp`, used by `window`, `grow`, `regions`,
   `why`, `xshift`). Tile signatures include references to wires owned far
   away (an H14 sourced 13 columns off, edge-truncated V12s), so equal
   signatures are sufficient but too strict. The region check is the real
   criterion for a box A and shift d: same block type in every tile; every
   data node owned in A exists at the same `(type, z)` in A+d with the same
   port; its sources *among nodes owned in the region* are the same relative
   references; A+d has no extra nodes. A stamped module may only use nodes
   owned inside its region, which is also what keeps two stamped copies from
   sharing a node.
3. **Verification** (`verify`), which does not use signatures or the region
   check. It picks a block output (GIN/LD with a port) in the box, takes a
   randomized BFS path through a random intermediate node to a block input
   (GOUT/TCLK with a port), all nodes owned in the box, no loops. Then it
   translates every node by d and checks that the node exists, that each hop
   is a real mux edge (the predecessor is in the successor's source list),
   and that both end nodes map to the translated block ports. Routes average
   about 9 hops, and both ends cover LAB, MLAB, M10K and DSP ports.

## Device grid, confirmed from Mistral

| What | Mistral |
|---|---|
| Totals | 3206 LAB + 985 MLAB = 4191 LABs, 553 M10K, 112 DSP (same as the fit report) |
| LAB grid | x 1..88, y 1..80 (x 44 empty; x 1..9 only at y 1..14, 32..55, 73..80; x 45..50 skip y 37; x ≥ 51 stop at y 36: HPS) |
| DSP x=20, 32 | 39 blocks, 2 rows each: bottoms y = 2,4,…,30 (15) and 33,35,…,79 (24). Tile at y=32 is empty |
| DSP x=54, 86 | 17 blocks: bottoms 2,4,…,30 (15) and 33, 35 (2) |
| M10K | 1 row per block; columns x = 5, 14, 26, 38, 41, 49, 58, 69, 76 |
| MLAB columns | x = 3, 6, 8, 15, 21, 25, 28, 34, 39, 47, 52, 59, 65, 72, 78, 82, 84, 87 |
| HPS | above row 36 for x ≥ 51 (and the y=37 hole at x 45..50) |

These match the hints from the Quartus fit report.

## Valid shifts per DSP column

Region: 6 rows (3 DSP blocks), starting on a DSP block bottom. Windows used
for `out/regions.csv`: x=20 → x 11..25, x=32 → x 26..43, x=54 → x 45..66,
x=86 → x 67..88. "Class" = start rows that map onto each other; a valid shift
is the difference of two start rows in the same class.

| DSP column | Span | Class | Start rows y0 | Valid dy |
|---|---|---|---|---|
| x=20 | lower (y 2..31) | A0 | 2, 6, 10, 14, 18, 22, 26 | multiples of 4 |
| | | A1 | 4, 8, 12, 16, 20, 24 | multiples of 4 |
| | upper (y 33..79) | A2 | 33, 37, …, 69 | multiples of 4 |
| | | A3 | 35, 39, …, 71 | multiples of 4 |
| | | A4, A5 | 73; 75 (region reaches the top edge) | none |
| x=32 | lower | B0 | 2, 6, …, 26 | multiples of 4 |
| | | B1 | 4, 8, …, 24 | multiples of 4 |
| | upper | B5 | 39, 43, …, 71 | multiples of 4 |
| | | B6 | 41, 45, …, 69 | multiples of 4 |
| | | B2, B3, B4, B7, B8 | 33; 35; 37; 73; 75 | none |
| x=54 | lower | C0 | 2, 6, …, 26 | multiples of 4 |
| | | C1 | 4, 8, …, 24 | multiples of 4 |
| | upper | — | 33, 35 (only 2 blocks below the HPS) | no 3-block region |
| x=86 | lower | D0 | 2, 6, …, 26 | multiples of 4 |
| | | D1 | 4, 8, …, 24 | multiples of 4 |

The **period in y is 4**. A shift of 2 fails (V2/V4 stagger) and so does any
shift across row 32. Inside each span the classes are exactly y0 mod 4.

How wide the windows may be (from `grow`, all period-4 shifts inside the span
must hold):

| Span | Window over which period 4 holds | What stops it |
|---|---|---|
| lower, rows 2..31 | x 11..88, every DSP column at once | x=10: its H3 muxes see the gap in the I/O column x ≤ 9 at rows 15..31 |
| upper, regions within rows 33..76 | x 11..34 | right of x=34, rows 33..37: H6 muxes reach toward the empty column 44 and the y=37 hole at x 45..50 |
| upper, regions within rows 38..76 | x 11..50 | x=51 sits next to the HPS (port of GIN.051.039 differs) |

**Engine packing at a 6-row pitch.** Because 6 is not a multiple of 4,
consecutive engines in a span alternate between the two classes. That gives
twelve fitted variants for 32 engines:

| Column | Engines | Classes used |
|---|---|---|
| x=20 | 5 lower (y0 2, 8, 14, 20, 26) + 7 upper (33, 39, …, 69) = 12 | A0, A1, A2, A3 |
| x=32 | 5 lower + 6 upper (39, 45, …, 69) = 11 | B0, B1, B5, B6 (B2 at y0=33 would add a 12th) |
| x=54 | 5 lower | C0, C1 |
| x=86 | 5 lower | D0, D1 |

That is 33 slots (34 with B2) for 32 engines. An 8-row pitch would need one
class per span, but it fits only 26 engines. A 12-row double-engine tile
also has one class per span; that choice is D2's to make.

## What breaks the pattern

Each line comes from `out/breaks.txt` (first difference found by `why`).

| Break | Region, shift | First difference |
|---|---|---|
| period is 4, not 2 | x 11..25 y 36..41, dy +2 | H3.011.036.0012 sources: −V2(+2,0).5, +V2(+2,0).2, +V4(+2,0).0 |
| row 32 (DSP parity flips) | DSP column x=20, y 26..31, dy +7 | V2.020.026.0013 sources: V4(0,+1).9 vs .8 |
| lower span onto upper span | x 11..25 y 2..7, dy +31 | H3.011.002.0012 sources (V2/V4 mix differs) |
| top edge: region reaching row 77+ | x 11..25 y 69..74, dy +4 | V4.011.073.0005 loses source V12(0,−4).0 at row 77 |
| bottom edge: rows 0..1 | x 11..25 y 0..5, dy +4 | row 0 is periphery (EMPTY), not LAB |
| left edge x ≤ 10 | x 10..25 y 7..12, dy +8 | H3.010.007.0010: GIN z 37/39 vs 17/19 (equal when track labels are ignored: here a relabelling might exist) |
| upper rows 33..37 right of x=34 | x 26..43 y 33..38, dy +8 | H6.029.033.0026 loses source H14(+6,0).1 |
| HPS boundary | x 11..51 y 39..44, dy +4 | port of GIN.051.039.0000 (HPS interface) differs |

Also, regions in x=67..88 above row 36 are "equal" only because they are
empty (HPS).

Reading the strict tile signatures column by column (`out/columns.txt`)
shows breaks almost everywhere. That is expected: each tile's signature
includes references to wires owned far outside any sensible region (H14s 13
columns away, edge-truncated V12/V4 at rows 0..1 and 77..81, x ≤ 10). Use
the region check, not `stamp_sig` equality, to decide stampability.

## Shifts between DSP columns

`out/xshift.txt`: for x=20↔32, 54→86, 20→54, 32→86, 20→86 and 32→54, the DSP
column alone does not map for any dy in −8..8. Column types around the DSP
columns differ within 2 columns, for example:

```
x:   14   15 16 17 18 19 [20] 21 22 23 24 25 26
     M10K ML L  L  L  L   DSP ML L  L  L  ML M10K
x:   26   27 28 29 30 31 [32] 33 34 35 36 37 38
     M10K L  ML L  L  L   DSP L  ML L  L  L  M10K
```

Even LAB-only strips whose column types repeat do not translate in x
(x 16..18 → +6, x 11..19 → +44, x 63..70 → +7, x 22..24 → +2). The cause is
that horizontal wires have a fixed physical length while column widths vary,
so the tile offset at which an H3 mux taps an H14 or H6 changes with x
(H3.016.040 takes H14 at dx −11, H3.022.040 at dx −5, H3.024.008 at −14).
Each of these also fails the label-free comparison (per-tile multisets of
source type and offset, z ignored), so no track renumbering would make them
equal. Placement could still be reused where the block types match, but
routing has to be redone.

## Verification (step 3)

3000 random routes per line; `out/verify.txt`.

| Claim | Box (x; y) | Shift | Routes pass | Hops checked |
|---|---|---|---|---|
| valid | 11..25; 2..7 | (0,+4) | 3000/3000 | 26,705 |
| valid | 11..25; 2..7 | (0,+24) | 3000/3000 | 26,501 |
| valid | 11..25; 4..9 | (0,+20) | 3000/3000 | 26,483 |
| valid | 11..25; 33..38 | (0,+4) | 3000/3000 | 26,450 |
| valid | 11..25; 33..38 | (0,+36) | 3000/3000 | 26,460 |
| valid | 11..25; 35..40 | (0,+36) | 3000/3000 | 26,625 |
| valid | 26..43; 2..7 | (0,+24) | 3000/3000 | 26,413 |
| valid | 26..43; 39..44 | (0,+32) | 3000/3000 | 26,401 |
| valid | 26..43; 41..46 | (0,+28) | 3000/3000 | 26,409 |
| valid | 45..66; 2..7 | (0,+24) | 3000/3000 | 26,961 |
| valid | 45..66; 4..9 | (0,+20) | 3000/3000 | 27,195 |
| valid | 67..88; 2..7 | (0,+24) | 3000/3000 | 26,939 |
| valid | 67..88; 4..9 | (0,+20) | 3000/3000 | 27,069 |
| valid | 11..50; 39..44 | (0,+32) | 3000/3000 | 32,339 |
| valid | 11..88; 2..7 | (0,+24) | 3000/3000 | 40,100 |
| invalid | 11..25; 36..41 | (0,+2) | 693/3000 | |
| invalid | 11..25; 26..31 | (0,+7) across row 32 | 704/3000 | |
| invalid | 11..25; 2..7 | (0,+31) lower→upper | 661/3000 | |
| invalid | 11..25; 69..74 | (0,+4) top edge | 2976/3000 | |
| invalid | 26..43; 33..38 | (0,+8) | **3000/3000** | |
| invalid | 10..25; 7..12 | (0,+8) left edge | 2952/3000 | |
| invalid | 18..22; 8..13 | (+12,0) x=20→32 | 848/3000 | |
| invalid | 52..56; 8..13 | (+32,0) x=54→86 | 109/3000 | |
| invalid | 16..18; 40..45 | (+6,0) LAB strip | 2356/3000 | |
| invalid | 11..19; 8..13 | (+44,0) same column types | 265/3000 | |

Every claimed-valid shift passes 100% (45,000 routes, 419,050 hops, 0
missing nodes, edges or ports). The edge-case invalid shifts fail only a few
routes because the difference is a handful of muxes. Random sampling missed
the one differing mux of x 26..43 y 33..38 dy +8 (H6.029.033.0026), which is
why the exhaustive region check, not sampling, decides the table. Route ends
cover LAB, MLAB, M10K and DSP inputs and outputs (counts in `out/verify.txt`).

## Clock distribution (step 4)

- **Taps:** in every class above, all TCLK, XCLKB1, XCLKB2A and XCLKB2B
  nodes of the region exist in every member, with the same source structure
  and with sources at the same relative position ("clock structure same,
  clock sources same position yes" in `out/windows.txt`). A stamped tile
  gets its clock through the same tap muxes. LAB clock and clear inputs
  are TCLK z 0..3, DSP clocks TCLK 0..2, M10K TCLK 0..5.
- **Spines (not part of a stamp):** HCLK runs per row with column spans
  x 0..15, 16..24, 25..33, 34..43 (34..51 above row 36), 45..55, 56..66,
  67..77, 78..89, and carries 6 clocks (z 0..5). SCLK sectors are columns
  0..24 / 25..43(51) / 45..66 / 67..89 by rows 0..18 / 19..36 / 37..58 /
  59..81 (`out/clocks.txt`). Copies at different y fall in different SCLK
  sectors, and some straddle the boundaries at rows 18|19, 36|37 and 58|59.
  The windows also straddle HCLK spans (x 11..25 covers three). The tap
  structure is the same, but the global clock routing (GCLK/RCLK → SCLK →
  HCLK) has to enable each sector a copy touches. That belongs to the glue
  or clock router, not the stamp.
- Clock-type nodes owned by tiles but belonging to the spine (HCLK, SCLKB*,
  PMUX at (15,36) …) are listed but not compared. A stamped module never
  configures them.

## Delay data (step 5)

Mistral exposes per-node timing: line RC and length (`rnode_line_information`),
driver model ids, load capacitances, and the distance of each load along the
wire, which feed `rnode_timing_build_circuit`. Under the valid y shifts:

- **Driver types and load capacitances never differ.** This was checked over
  all 77 class pairs in `out/regions.csv` (`out/timing.txt`). The exception
  is load count: in the 8 pairs whose target region is rows 26..31, a few V4
  wires that reach toward row 32 have 1–3 fewer loads.
- **Vertical wire length differs by row.** Wires that cross certain row
  boundaries are longer, so the rows are not evenly pitched. V4 is 334
  units normally and 375 across 10|11, 32|33, 43|44, 51|52, 73|74; across
  37|38 it is 543. V2 is 167 normally, 208 across those boundaries, and 376
  across 37|38. V12 differs likewise. These show up as `V2/V4/V12:line-length`
  and `target-distance` in `out/windows.txt`.
- **Load lists reference differently numbered nodes** (`target-node`).
  In the cases inspected these are wires owned outside the region, for
  example edge-truncated V2/V4 below row 2. The loads themselves are the
  same.
- In total 0.6–28% of a region's nodes differ in timing between members of a
  class (77 pairs). Stamped copies are routing-identical but not delay-identical:
  timing must be analysed per copy, or bounded by the slowest copy.

Between DSP columns (already invalid for routing), horizontal wire lengths,
driver types and load counts also differ.

## Files

| File | What |
|---|---|
| `g2tiles.cc`, `CMakeLists.txt`, `build.sh` | the tool (links Mistral like `tools/qfit`) |
| `run.sh` | reproduces everything below |
| `out/sigmap.csv` | per tile: x, y, tile type, bels, node count, stamp signature id, full signature id, and ids per component (routing, ports, clock structure, clock exact, timing, encoding) |
| `out/regions.csv` | per DSP column window and DSP-aligned 6-row start: class and valid dy list (for D2) |
| `out/windows.txt` | classes for any start row, with clock and timing agreement |
| `out/grow.txt` | widest windows per DSP column and span |
| `out/breaks.txt` | one region check per pattern break |
| `out/xshift.txt` | DSP column to DSP column and LAB-strip x shifts |
| `out/verify.txt` | random-route verification |
| `out/timing.txt` | full region check (clocks, timing causes) for every class pair in `regions.csv` |
| `out/columns.txt`, `out/clocks.txt` | strict per-column breaks; clock spine groups |

## Reproduce

```
nix develop -c tools/qcvFitter/gates/G2/run.sh      # builds, then about 20 min
# single questions:
tools/qcvFitter/gates/G2/build/g2tiles why 11 2 25 7 0 24
tools/qcvFitter/gates/G2/build/g2tiles verify 11 2 25 7 0 24 3000 1
tools/qcvFitter/gates/G2/build/g2tiles window 11 25 6
```

`build.sh` takes cmake and the xz headers from the flake's nixpkgs (the dev
shell has neither). Run the binary directly with `LD_LIBRARY_PATH` set to the
xz lib, as `run.sh` does.

## Limits and what is not verified

- Only the graph as Mistral models it is checked. Nothing here has run on a
  board or been compared against Quartus routing of a shifted copy.
- Per-node configuration bits are not compared for stamping. They are
  re-encoded by Mistral per node, and the encoding signature records where
  pattern or bit offsets differ.
- The region check uses the identity map on `(type, z)`. The label-free
  comparison is a necessary condition only. It rules out relabellings for
  the failing x shifts, but nothing here constructs a relabelling map.
- Random-route verification samples edges. It cannot prove a shift valid on
  its own, and it can miss a rare differing mux: x 26..43, rows 33..38,
  dy +8 is rejected by the region check (one H6 mux) but passed 3000/3000
  routes.
- Regions with non-DSP-aligned starts or other heights are supported by
  `window`/`why` but are tabulated only for height 6.

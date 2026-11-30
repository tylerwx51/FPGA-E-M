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

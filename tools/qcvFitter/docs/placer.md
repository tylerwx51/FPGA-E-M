# qcvFitter placer (K3)

`qcvfitter place` places a `.pack` (prepack's ALMs, carry chains, MLAB
groups and blocks) on the 5CSEBA6 and writes a `.place`. The placement unit
is the ALM; a LAB is ten slots whose contents must pass `alm::LabState`
(docs/alm.md). Code: `src/place/` (`placer.cc` annealer, `model.cc` atoms
and nets, `timing.cc` built-in timing estimate, `check.cc` independent
checker), `src/cmd/place.cc`. Tests: `tests/test_place.cc`, `tests/k3.cmake`,
benchmark `tests/place_bench.sh`.

```
qcvfitter place <netlist.json> <in.pack> -o <out.place> [options]
qcvfitter place --check <x.place> <netlist.json> <in.pack> [--fixed f] [--region ...] [--only P]
                [--chain-head 0,5] [--chain-spare fill] [--skip-type T] [--exclude P] [--partial]
qcvfitter place --measure <x.place> <netlist.json> <in.pack>    wirelength of any placement under this cost
```

Every placement run ends with the independent check and exits 3 if it fails.

## 1. Experiment knobs (PLAN section 6)

| Knob | Option | Default |
|---|---|---|
| E1: LABs clustered first, frozen; only whole LAB contents and blocks move | `--mode e1` | off |
| E2: ALM moves between LABs | `--mode e2` | on |
| E3: router feedback raises the cost around congested tiles | `--cong <file>` (section 4) | none |
| E4a: chains may start at ALM 5 as well as ALM 0 (alm.md 3.4) | `--chain-head 0,5` | `0` |
| E4b: other ALMs may fill a chain's spare LAB slots | `--chain-spare fill` | `empty` |

`--chain-spare fill` is required for the full design: with empty spares the
chains' LABs are 61% full and it needs about 4,740 LABs of 4,191.

Other options: `--seed N`, `--threads N`, `--qsf f` (pin locations, I/O
standards), `--pins quartus.pin` (pin locations from a Quartus `.pin`),
`--io-banks 3B,4A` (banks for pads without a location), `--fixed f.place`,
`--origin X,Y` (for a relative `--fixed`), `--refine`, `--region
X0,Y0,X1,Y1` (repeat for a union), `--only PREFIX` (subset by cell name or
instance path), `--skip-type T,..` and `--exclude PREFIX` (leave objects
unplaced), `--sta f`, `--cong f`, `--unfit-pack`, `--out-origin X,Y`,
`--report f` (summary and per-temperature table), schedule and cost
parameters `--inner --t0 --t0-acc --rlim --timing-weight --crit-exp
--cong-weight --cong-target --lab-swap --qp-rounds --qp-growth --qp-hier
--e1-fill --quench-only`.

## 2. Model

- **Atoms**: every `.pack` ALM and block. An ALM sits in a LAB tile slot
  (`LAB.x.y.z`, or `MLAB.x.y.z` on MLAB tiles); a block sits on a site of its
  Mistral type (`Device::sites`).
- **LAB state**: one `alm::LabState` per tile, all built MLAB-capable; the
  placer itself checks "MLAB memory only on MLAB tiles", and, with
  `--chain-spare empty`, "no non-chain ALM in a LAB holding chain ALMs".
- **Chains**: ALM i of a chain with head (x, y, z0) is at slot (z0+i) mod 10
  of LAB (x, y - (z0+i)/10); z0 = 0, or 0/5 with `--chain-head 0,5`.
- **Groups** (`lab [mlab]`): all members in one LAB, MLAB groups on MLAB tiles.
- **Nets**: netlist nets resolved through absorbed inverters (`NetCtx`),
  connecting at least two atoms. Clock nets (a clock-network signal with a
  `CLK*` sink) are left out.
- **Pads**: `.qsf` or `--pins` locations are fixed. A pad without one gets a
  bonded GPIO pad (HPS pins excluded) in a bank whose fixed pads use the same
  I/O standard or no fixed pads (or `--io-banks`).

## 3. Moves

A move is a list of (atom, new site); it is applied to the LAB states,
rejected if any touched LAB becomes illegal, costed incrementally, then
accepted (Metropolis) or reverted.

| Move | When |
|---|---|
| ALM move or swap: a free ALM to a random LAB in range; first slot (from a random one) that is empty or holds a swappable free ALM | E2 |
| Span swap: a LAB (closed under the chains crossing it, so possibly several rows) trades its whole contents with the same rows elsewhere; the LAB states move with the contents, so only the MLAB-tile rule is rechecked | E1 (all ALM moves), E2 (10%, `--lab-swap`), chain and group moves |
| Chain slot move: a chain to new slots; free ALMs found there take the slots it frees | E4 modes |
| Chain swap: two chains of equal length with the same head slot trade slots | E2 |
| Block move or swap: a site of the same type in range (pads: compatible banks) | always |

Chains and groups are picked once per object, free ALMs and blocks once each.
Locked atoms never move; a region confines every atom a move touches.

## 4. Cost

Per net: `q(n) * HPWL * (1 + w_t * crit^e) * (1 + w_c * mean penalty over the net's box)`.

- **Wirelength**: half-perimeter in tiles with VPR's crossing-count
  correction q(n); incremental bounding boxes with edge counts.
- **Timing**: `--sta f` gives net criticalities. Without it, `timing.cc`
  levelises the netlist's combinational cells, with delays per cell (LUT 350
  ps, carry 40 ps, multiplier 1.8 ns) and 100 ps + 40 ps per tile of HPWL per
  net, and gives each net 1 - slack/longest path; recomputed every
  temperature. The exponent e ramps from 1 to `--crit-exp` (8) as the range
  shrinks. Default weight `--timing-weight 1`.
- **Congestion**: per tile, H and V wire capacity is counted from Mistral's
  routing graph (H3/H6/H14 and V2/V4/V12 nodes spread over their length,
  floored at a quarter of the LAB-tile median). Demand: each net spreads
  q*width H-wire tiles and q*height V-wire tiles evenly over its box (2-D
  difference arrays, every temperature). Utilisation = max(H, V)
  demand/capacity. The penalty is utilisation **relative to the mean over
  occupied LABs** above `--cong-target` (1.5), because the absolute scale is
  not calibrated (section 7: our full-design placement shows mean 1.6, the
  scale where Quartus's placement would be about 0.5). Penalties go into a
  prefix-sum grid, so a net's mean penalty costs O(1).
- **Router feedback** (`--cong f`, experiment E3): lines `tile X Y V` add V
  to that tile's penalty; `node NAME [V]` (a routing node, e.g. an overused
  one) adds V (default 1) to its tile and V/2 to the eight around it. The
  penalty is added to the estimate, so the LABs near reported congestion get
  more expensive.

## 5. Schedule and start

- **Start**: units (MLAB groups, chains with their spare-slot fillers under
  `fill`, and LAB clusters of free ALMs from a VPR-style greedy attraction
  clustering) get targets from an analytic step: a star-model quadratic
  system over the units, the unplaced blocks and one centre per net of 3+
  pins, solved by conjugate gradients, spread by recursive bisection over the
  free LAB capacity, then re-solved with anchors to the spread positions
  (`--qp-rounds` 30, anchor growth 1.3); blocks snap to free sites of their
  type each round. Units go to the nearest legal tile, chains and groups
  first. A unit that fits nowhere whole is placed ALM by ALM; a chain or
  group that still fits nowhere evicts free ALMs, and a single ALM may eject
  another, which is then re-homed (dense regions and partial placements need
  this). E1 requires every cluster to fit whole.
- **Annealing** (VPR): T0 is the temperature at which uphill trial moves
  would be accepted at rate `--t0-acc` (0.05; the start is already
  constructive); `inner * N^(4/3)` moves per temperature; acceptance rate
  over legal, costed moves only; alpha 0.5/0.9/0.95/0.8 by acceptance; range
  limit times (0.56 + acceptance); exit when T < 0.005 * cost / nets; a final
  greedy pass at T = 0.
- **Threads** (`--threads N`): each temperature runs two phases, column
  strips then row bands, boundaries shifted every other temperature. A
  worker moves only atoms that start the phase in its strip, to places in its
  strip; it reads other atoms at their phase-start positions and keeps its
  own net-box cache; a chain or group split over two strips is frozen for
  that phase; a move touching anything else is refused. Every box and cost is
  recomputed after each phase. The result depends only on the seed and the
  thread count. Small designs (strips under 8 columns, 6 rows or 1,500
  movable atoms) use the serial loop, so `--threads` does not change them.
  Quality cost on the full design: HPWL 1.55M serial (450 s) against
  1.70M with 4 threads (102 s) and about 1.9M with 16.

## 6. Constraints

- `L` objects of `--fixed` stay. Placed objects without `L` stay too, unless
  `--refine`, which makes them starting positions. Absent or `-` objects are
  placed. A chain or group must be placed whole or not at all.
- Regions come from `--fixed` (`region`, `region=`, `default-region`) and
  from `--region` (written as region `place`). `--region` binds ALMs, M10K
  and DSP blocks; a `default-region` binds only object kinds that have sites
  inside it (pads keep their pins). The output repeats the regions and
  writes `region=` on each confined object, so the file can be checked alone.
- A relative `--fixed` needs `--origin X,Y`; `--out-origin X,Y` writes the
  result relative to that origin.

## 7. Independent checker (`check.cc`)

It shares no state with the annealer. From the `.place`, `.pack` and netlist:
every kept object placed (`--partial` skips this); each on an existing site
of its type, ALM site type matching the tile (LAB/MLAB); no site used twice;
every LAB passes a fresh `LabState`; chains in carry order from an allowed
head; groups in one LAB, MLAB groups on MLAB tiles; optionally no mixing in
chain LABs; fixed objects of the constraint file at their sites; `region=`,
`default-region` and `--region` met. Every test and benchmark run uses it;
`test_place` also checks that it rejects broken placements (site used twice,
chain out of order or at ALM 5 without `0,5`, fixed object moved, object
outside its region, ALM on an M10K site, missing object).

## 8. Results (29 Nov; shared 16-core desktop, so times vary with load)

### Calibration designs, 5 seeds each (`tests/place_bench.sh`, 1 thread, pads from Quartus's `calib.pin`)

All 45 runs legal. Mean LABs used and HPWL (tiles); E4 = `--chain-spare fill --chain-head 0,5`.

| Design | ALMs (ours) | E2 LABs | E2 HPWL | E4 LABs | E4 HPWL | E1 LABs | E1 HPWL | Quartus LABs | Quartus HPWL (its netlist) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| calib1 | 2019 | 341.8 | 25,544 | 241.6 | 21,373 | 295.0 | 28,226 | 308 | 25,808 |
| calib_logic | 270 | 35.2 | 3,288 | 35.2 | 3,288 | 28.0 | 2,942 | 54 | 2,992 |
| calib_arith | 2565 | 478.6 | 32,683 | 299.6 | 25,208 | 405.0 | 37,009 | 308 | 28,172 |

Mean placement time (init + anneal, 1 thread; plus about 1.4 s to load the
device): calib1 2.1 / 2.7 / 6.0 s (E2 / E4 / E1), calib_logic 0.15 / 0.15 /
0.42 s, calib_arith 2.8 / 3.9 / 6.6 s.

- Quartus's HPWL is its own placement of its own netlist (read back by
  `unfit`) under this cost function (`--measure`); the netlists differ (ours
  has 2,019 ALMs where Quartus uses 2,190 for calib1).
- E2 with empty chain spares spreads (many part-filled LABs: a 2-ALM chain
  owns its LAB). E4's fill is what makes E2 dense; E1 is densest for logic
  but has the worst wirelength on the arithmetic designs.

### Re-placing Quartus's own netlists (`unfit`, same ALMs, our locations)

Blocks and pads fixed at Quartus's sites, `--unfit-pack --chain-spare fill
--chain-head 0,5 --skip-type CMUXVG,CMUXHG`, seed 1:

| Design | Quartus HPWL | ours | LABs Quartus / ours | ALMs placed without LAB constraints |
|---|---:|---:|---:|---:|
| calib1 | 25,808 | 20,529 (-20%) | 308 / 260 | 37 of 2,190 |
| calib_logic | 2,992 | 3,082 (+3%) | 54 / 49 | 20 of 370 |
| calib_arith | 28,172 | 21,138 (-25%) | 308 / 282 | 43 of 2,324 |

Caveats: unfit writes no `chain` lines, so chains are derived from the
netlist's CO -> CI nets; ALMs whose unfit encoding the legality model
rejects ("register fed from an empty half", "three outputs") are placed
without LAB constraints, and the checker reports them; Quartus optimises
timing, not HPWL. The full design does not re-place this way (section 9).

### Dense: calib1 in shrinking regions (E2, `--chain-spare fill`, seed 1)

| Region | LAB tiles | ALM fill | LABs used | HPWL |
|---|---:|---:|---:|---:|
| whole device | 4191 | 4.8% | 260 | 21,724 |
| 10,30-30,45 | 288 | 70.1% | 237 | 22,242 |
| 10,30-29,44 | 255 | 79.2% | 231 | 22,390 |
| 10,30-28,43 | 224 | 90.1% | 224 | 23,332 |
| 10,30-27,43 | 210 | 96.1% | 210 | 24,275 |

All legal; at 99% the start finds no legal slot for some ALM. (The pads are
fixed at the periphery, which is why the whole device is not much better.)
ctest `place_dense_calib1` places the 90% case and then re-places it with
half the objects fixed (`test_place <json> <pack> <place>`; 994 of 2,037
fixed, legal).

### One engine (`--only 'u_core.g_eng[0].'` of the full design)

1,491 ALMs (65 chains, 6 MLAB groups), 9 M10K, 3 DSP. A 15 x 6 region
holds only about 70 LAB tiles, too few, since 6 rows is just the engine's
three DSP blocks. Around the DSP column x=20, 15 columns wide:

| Region | LAB tiles | fill | HPWL | anneal |
|---|---:|---:|---:|---:|
| 13,2-27,16 | 180 | 82.8% | 14,326 | 1.4 s |
| 13,2-27,15 | 168 | 88.8% | 14,022 | 1.2 s |
| 13,2-27,14 | | | no legal start | |

Plus 2.5 s to read the 208 MB netlist, pack and device.

### Full design (`/tmp/qcv/ref/fdtd2d-d204602.json`, 87-90% of the device)

Pack: 37,927 ALMs (prepack with the window fix in section 10), 1,122
chains, 221 MLAB groups, 598 blocks. Left unplaced: `--skip-type
BNONE,JTAG,CMUXHG` (2 tristate buffers without a site type, 3 JTAG blocks
on 1 site, 4 clock buffers on 2 CMUXHG sites) and `--exclude HPS_` (DDR
pins are HPS-dedicated); `soc_system` (HPS_CLOCKS_RESETS) and the PLL are
placed on their sites.

| Mode | threads | LABs | HPWL | congestion peak / mean | anneal | total | peak RSS |
|---|---:|---:|---:|---|---:|---:|---:|
| E2 + fill | 4 | 4,171 | 1,700,016 | 3.31 / 1.57 | 101.7 s | 102 s | 701 MiB |
| E2 + fill | 16 | 4,180 | 1,912,791 | 3.48 / 1.63 | 53.9 s | 54 s | |
| E2 + fill | 1 | 4,191 | 1,552,456 | | 450 s | 451 s | |
| E1 + fill | 4 | 3,887 | 1,985,542 | 4.34 / 2.11 | 165.9 s | 166 s | 696 MiB |

Moves per second: 0.3 M serial, 1.3 M with 4 threads, 2.5 M with 16
(about 22% of proposed moves are legal and costed on this design: 33% find
no target, 44% make a LAB illegal). The 60 s target is met with 16 threads
on a busy machine, not with 4.

**Quality gap.** Quartus's placement of its own fdtd2d netlist measures HPWL
548,074 (108,015 nets, `hw/fdtd2d/build/qfit-base/base.rbf`), against our
1.55-1.9M: about 3x worse, where the calibration designs are on par. The
engines come out smeared over the device (per-engine standard deviation 10
to 16 tiles; one engine alone fits 15 x 14 tiles at 3.3 HPWL per net, the
whole design averages 12). Diagnosis so far: the 32 identical engines solve
to the same spot in the quadratic step and spreading interleaves them, and
the annealer cannot untangle them at the temperatures that keep a good start.
`--qp-hier` (instance labels from the netlist hierarchy, propagated over
nets to generated cells such as `u_core.c_e_*`, keeping each instance in one
area during spreading) gives compact targets but places engines away from
the DSP and M10K columns they need, and ends worse (2.09M against 1.88M with
16 threads), so it is off by default. Resource-aware spreading (engines
assigned to DSP columns, as design D's tile classes do) or a min-cut start
are the next steps.

## 9. Not run

- **Routing our placements** (`qcvfitter route <json> <pack> <place>`): the
  router's netlist front end runs but is not ready for real placer output,
  so no placement was routed. It assigns ALM outputs by slot, so a LUT used
  outside its ALM and `ff0` both claim `FFx0` ("source used by another
  net"); the correct choice of FFx0/FFx1/FFx1L is alm.md 2.5. It skips nets
  through absorbed inverters (it reads cell pins, not the `.pack`'s
  `t.in`/`x.tout`). It does not route registers fed by the E/F pin path,
  GPIO pads, or the clock from its pad through the clock buffer. That is
  more than a minimal change, so `src/route/` is unchanged.
- **Re-placing the full Quartus design** from its unfit pack: Quartus's
  carry chains use the carry bypass (ALMs 5-9 of a chain's LAB hold other
  logic), which alm.md's chain model lacks, so a derived 11-ALM
  shared-arithmetic chain placed contiguously needs 82 LAB inputs. unfit
  also writes opaque GPIO blocks on the same site as the pad block (excluded
  with `--exclude GPIO_`) and clock muxes as `CMUXVG.x.y.1`, a slot the
  device model does not list.

## 10. Shared code changed

- `src/prepack/prepack.cc`: registers attached to a carry chain's ALMs (sum
  registers, and lone registers with `--chain-spare fill`) must keep the
  chain's LAB window legal (ALMs 10k..10k+9, head at ALM 0), not only the
  ALM. Before, calib1 had a chain with two sync clears in one window, which
  cannot be placed. Cost: fdtd2d 37,927 ALMs instead of 36,468 (registers
  move to register ALMs); calibration designs unchanged in ALM count.

## 11. Open questions

1. Chain windows are checked for head ALM 0. With `--chain-head 0,5` a chain
   whose ALM-5 window is illegal can only use head 0.
2. The congestion scale: calibrate demand/capacity on Quartus's placements
   (they can now be measured), or replace the estimate with router feedback.
3. Clock-buffer and JTAG sites, and unfit's CMUXVG slot numbering (K4/K6, B5).
4. The full-design quality gap (section 8).

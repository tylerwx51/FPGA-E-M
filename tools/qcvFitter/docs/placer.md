# qcvFitter placer (K3, K3b)

`qcvfitter place` places a `.pack` (prepack's ALMs, carry chains, MLAB
groups and blocks) on the 5CSEBA6 and writes a `.place`. The placement unit
is the ALM; a LAB is ten slots whose contents must pass `alm::LabState`
(docs/alm.md). Code: `src/place/` (`placer.cc` legaliser and annealer,
`global.cc` min-cut global placement, `model.cc` atoms, nets and chains,
`timing.cc` built-in timing estimate, `check.cc` independent checker),
`src/cmd/place.cc`. Tests: `tests/test_place.cc`, `tests/k3.cmake`,
`tests/k3b.cmake`; benchmarks `tests/place_bench.sh` (stand-alone, the
experiment modes) and `tests/place_flow_bench.sh` (inside `qcvfitter build`,
with routing and timing).

```
qcvfitter place <netlist.json> <in.pack> -o <out.place> [options]
qcvfitter place --check <x.place> <netlist.json> <in.pack> [--fixed f] [--region ...] [--only P]
                [--chain-head 0|0,5|any] [--chain-spare empty|fill] [--chain-bypass on|off]
                [--unfit-pack] [--lab-inputs N --strict-inputs] [--skip-type T] [--exclude P] [--partial]
qcvfitter place --measure <x.place> <netlist.json> <in.pack>    wirelength of any placement under this cost
```

Every placement run ends with the independent check and exits 3 if it fails.
The check takes the same chain options as the run (they are part of what is
legal).

## 1. Options and defaults

The command's defaults changed in K3b (the library's `place::Options` keep
the K3 baseline, E2, for the unit tests):

| Option | Meaning | Command default |
|---|---|---|
| `--mode e1\|e2` | E1: LABs clustered first and frozen; E2: ALM moves between LABs | e2 |
| `--chain-spare empty\|fill` | E4b: other ALMs may share a chain's LABs | **fill** (was empty) |
| `--chain-head 0\|0,5\|any` | E4a: chain heads at ALM 0; also 5; also carry-initialiser heads anywhere (section 2) | **0,5** (was 0) |
| `--chain-bypass on\|off` | LAB/MLAB carry bypass (section 2) | **on** (new) |
| `--global best\|mincut\|qp` | start: both, the better (section 5); min-cut; quadratic | **best** (was qp) |
| `--timing-weight F` | net cost factor 1 + F * crit^e | **4** (was 1) |
| `--lab-inputs N --strict-inputs` | LAB input limit and count as `qcvfitter build` (docs/flow.md 3.2) | 46, all outputs local |
| `--cong f` | E3: router feedback (section 4) | none |

Others: `--seed N`, `--threads N`, `--qsf f`, `--pins quartus.pin`,
`--io-banks 3B,4A`, `--fixed f.place`, `--origin X,Y`, `--refine`,
`--region X0,Y0,X1,Y1` (repeatable), `--only PREFIX`, `--skip-type T,..`,
`--exclude PREFIX`, `--sta f`, `--unfit-pack`, `--out-origin X,Y`, `--report
f`, schedule and cost parameters `--inner --t0 --t0-acc --rlim --crit-exp
--cong-weight --cong-target --lab-swap --qp-rounds --qp-growth --qp-hier
--e1-fill --quench-only`, min-cut parameters `--gp-leaf --gp-slack --gp-fill
--gp-min-fill`.

`--measure` debug probes (environment): `QCV_CUTS=c,..` nets crossing
x = c + 0.5; `QCV_HIST=1` length histogram of 2-3 pin nets with and without
a block; `QCV_LONG=N` the N longest 2-3 pin nets between ALMs.

`tests/place_bench.sh` spells out the K3 modes (E2, E4 = fill + heads 0,5,
E1; all timing weight 1, no bypass) next to the new defaults.

## 2. Model

- **Atoms**: every `.pack` ALM and block. An ALM sits in a LAB tile slot
  (`LAB.x.y.z`, or `MLAB.x.y.z` on MLAB tiles); a block on a site of its type.
- **LAB state**: one `alm::LabState` per tile, all built MLAB-capable; the
  placer itself checks "MLAB memory only on MLAB tiles", the carry rules
  below, and, with `--chain-spare empty`, "no non-chain ALM in a chain's LAB".
- **Chains** (K3b). The carry runs ALM 0 -> 9 in a LAB, then to the LAB
  below (y - 1). Measured on Quartus's fdtd2d (`unfit`, 1,231 chains):
  heads at ALM 5 (770), 0 (365) and 4 (96, a top half whose carry out ignores
  its carry in); LAB to LAB from ALM 9 to 0 (1,005), from ALM 4 of an MLAB
  to ALM 0 (62, MLAB bypass) and from ALM 9 to ALM 5 of a LAB tile (37, LAB
  bypass, docs/asm.md 3). A chain placement is (column, head row, head slot
  z0, shape):
  - shape 0: consecutive slots;
  - shape 1 (LAB bypass): the first LAB from z0 to 9, then ALMs 5-9 of each
    LAB below, which must be LAB tiles; ALMs 0-4 there hold other logic;
  - shape 2 (MLAB bypass, z0 < 5): the first LAB from z0 to 4, then ALMs 0-4
    of each LAB below, the carry leaving from ALM 4 of MLAB tiles, the last
    LAB contiguous.
  Heads: ALM 0; ALM 5 with `--chain-head 0,5`; any ALM with `--chain-head
  any` when the head is a **carry initialiser** (`alm::arith_carry_initialiser`:
  the first adder half has LUT0 = !LUT1 for every input, so its carry out
  does not depend on its carry in, and its sum is unused). Yosys's
  subtract-style chains start with such a half; Quartus puts them at ALM 4.
  `any` is not the default: asm's decode-and-compare self-check links such a
  head to the preceding ALM's carry and rejects it (seen in `build` with
  heads at ALMs 2 and 6), so it is for Quartus's packs only until asm
  follows.
- **Carry legality per LAB** (`carry_ok`, from slot contents): a chain ALM
  at slot 5 whose predecessor is not at slot 4 entered by the bypass, so the
  tile must be a LAB; one at slot 4 whose successor is not at slot 5 leaves
  from ALM 4, so the tile must be an MLAB, and then no chain may also leave
  from ALM 9 (one carry out per LAB).
- **Groups** (`lab [mlab]`): all members in one LAB, MLAB groups on MLAB tiles.
- **Nets**: netlist nets resolved through absorbed inverters, connecting at
  least two atoms; clock nets left out.
- **Pads**: `.qsf` or `--pins` locations are fixed; others get a bonded pad
  in a compatible bank.
- **Unfit packs** (`--unfit-pack`): chains derived from the netlist's CO ->
  CI (`pack_chains`, shared with the checker); a register's D source
  inferred when the pack has no `x.reg` (pin path when D is not its half's
  output); shared-arithmetic share nets are ALM-internal and constant inputs
  take no pin (both in `alm::make_req`); decoded ALMs the model cannot
  describe (two 6-input LUTs sharing inputs: 1,240 in fdtd2d) get
  `alm::trusted_summary`: controls as `check_alm` finds them with LUT inputs
  ignored, every net they read counted as a LAB input (an upper bound). The
  checker reports how many; their LAB rules are still checked.

## 3. Moves

A move is a list of (atom, new site); it is applied to the LAB states,
rejected if a touched LAB becomes illegal, costed incrementally, then
accepted (Metropolis) or reverted.

| Move | When |
|---|---|
| ALM move or swap to a random LAB in range | E2 |
| Span swap: a LAB (closed under the chains crossing it) trades its whole contents with the same rows elsewhere | E1, E2 (10%), chains, groups |
| Chain slot move: a chain to a new (head, shape); free ALMs found there take the slots it frees | chains |
| Chain swap: two chains of equal length, head slot and shape trade slots | chains |
| Block move or swap | always |

## 4. Cost

Per net: `q(n) * HPWL * (1 + w_t * crit^e) * (1 + w_c * mean penalty over
the net's box)`, plus in repair mode 20 per LAB input over the limit
(section 6).

- **Wirelength**: half-perimeter in tiles with VPR's crossing-count
  correction q(n).
- **Timing** (K3b): `--sta f` gives fixed net criticalities; without it
  `timing.cc` levelises the netlist and gives each **connection** (driver
  atom -> sink atom) K5's placement estimate `sta::DelayModel::estimate` for
  its tile distance times the fitted `route_scale` (docs/sta.md 3), cells
  K5's default delays (`sta::CellTiming`: mean LUT input 451 ps, adder 1,212,
  carry 36, register tCO 731 / tSU −196, blocks 1,000 / 200, multipliers
  3,000), and a net's criticality is the largest of its connections'
  1 - slack / longest path. Recomputed every temperature; the exponent ramps
  from 1 to 8. One clock (the longest path); `qcvfitter sta` gives the real
  per-clock figures. On fdtd2d the internal estimate did better than K5's
  criticalities fed in once (`--sta`, worst slack −9.4 against −6.1 ns with
  weight 4): fixed criticalities go stale as the placement changes.
- **Congestion**: per tile H/V wire demand from net boxes against Mistral's
  wire counts; the penalty is utilisation relative to the mean over occupied
  LABs above `--cong-target` (the absolute scale is not calibrated).
  `--cong f` adds router feedback.

## 5. Start and schedule

- **Min-cut global placement** (K3b, `global.cc`). Nodes: free ALMs, chains
  (their length in ALM slots), lab groups (10 slots and one empty MLAB tile),
  DSP and M10K blocks; resources per tile: ALM slots, empty MLAB tiles, DSP
  sites, M10K sites. Each region is cut where its ALM capacity halves (large
  regions also try lines at 34-66% and the other direction: 78 of the 112 DSP
  sites are in the left half); the nodes are bisected by a multilevel FM
  partitioner (heavy-edge matching over nets of at most 40 pins, eight greedy
  starts on the coarsest graph, FM at every level) so that each half's
  demand fits: ALMs up to max(region fill + 2%, 1.1 x region fill, 60%)
  capped at 95%, blocks up to their sites. Nets reaching outside the region
  pin their side (terminal propagation, ignoring pins within 10% of the
  line). Regions of a level run in parallel (`--threads`), deterministically.
  Leaves (at most 4 tiles) give each node a target; free ALMs are clustered
  into LABs within their leaf.
- **Legaliser**: MLAB groups first (they need empty MLAB tiles, which chains
  may take), then chains by length, then clusters, each at the nearest legal
  tile to its target; what does not fit as a unit goes ALM by ALM to the
  tiles nearest the target (it used to go to the first free slot in the
  device's snake order, far away).
- **`--global best`**: both starts are legalised and the one with the lower
  HPWL is kept, except E1 and sparse designs (ALM fill under 30%), which
  start quadratic: there the min-cut start had the lower start HPWL but
  ended worse (calib1 E1, 8 seeds: 28,685 against 28,232).
- **Annealing** (VPR schedule): T0 where uphill trial moves are accepted at
  5%; `inner * N^(4/3)` moves per temperature; range limit from the device
  size. Starting colder or with a short range from the min-cut start ended
  worse on fdtd2d (931k at range 6, 770k at 20, 761k at the full range).
- **Threads**: two phases per temperature, column strips then row bands; a
  worker moves only atoms that start the phase in its strip.

## 6. Constraints and partial placements

- `L` objects of `--fixed` stay; placed objects without `L` stay too, unless
  `--refine`. Regions from `--fixed` and `--region`.
- **Repair mode** (K3b). Under the strict input count of `qcvfitter build`
  (docs/flow.md 3.2: only FFx1 outputs feed their own LAB without a TD) a
  kept part of a legal LAB can exceed the limit when its drivers are left
  out. `place_kept` first removes the LAB's `--refine` atoms (whole chains
  and groups); if the fixed rest exceeds only the input count, the LAB gets
  that count as a ceiling that only falls, ALMs may join it only without
  raising it, and each input over the limit costs 20, so the annealer brings
  drivers back. The report says how many such LABs there were and how many
  are still over the limit; the checker judges the final LABs as usual.
  Test `place_k3b_strict_partial`.

## 7. Independent checker (`check.cc`)

It shares no state with the annealer: every kept object placed; each on a
site of its type; no site used twice; every LAB passes a fresh `LabState`;
chains in carry order (consecutive, or LAB to LAB from ALM 9 or from ALM 4
of an MLAB tile, into ALM 0 or ALM 5 of a LAB tile, the bypass forms only
with `--chain-bypass on`), heads at an allowed slot, at most one chain
leaving each LAB downward; groups in one LAB, MLAB groups on MLAB tiles;
optionally no mixing in chain LABs; fixed objects and regions.

## 8. Results (30 Nov; shared 16-core desktop, all at 4 threads unless said)

### 8.1 Full design, fdtd2d d204602

Netlist regenerated with `synth/run.sh` (d204602's `hw/fdtd2d`), `prepack
--local on` (section 9): 37,770 ALMs (90% of the device), 1,126 chains, 195
MLAB groups, 99 DSP, 377 M10K. Placed with the command defaults, `--skip-type
BNONE,CMUXHG --exclude HPS_ --threads 4`. Quartus: its placement of its own
netlist (`unfit` of `hw/fdtd2d/build/qfit-base/base.rbf`, 37,073 ALMs) under
the same cost function, congestion estimate and K5 timing estimate. Slack:
`qcvfitter sta` without routing (every connection estimated), pixel clock
(13.468 ns), with the design's `.sdc`.

| | HPWL | / Quartus | LABs | congestion peak / mean | worst slack, pixel (modelled logic) | failing endpoints | place time (init + anneal) |
|---|---:|---:|---:|---|---|---:|---:|
| seed 1 | 692,980 | 1.26 | 4,167 | 1.55 / 0.67 | −7.01 (−4.42) ns | 6,470 | 92 s (8.9 + 83.6) |
| seed 2 | 701,773 | 1.28 | 4,166 | 1.62 / 0.68 | −6.14 (−5.83) ns | 10,142 | 91 s (9.3 + 81.9) |
| seed 3 | 709,532 | 1.29 | 4,158 | 1.80 / 0.68 | −7.26 (−5.62) ns | 10,544 | 91 s (8.2 + 82.6) |
| Quartus | 548,640 | 1 | 3,877 | 1.31 / 0.46 | +1.23 ns | 0 | |
| seed 1, default pack (dense) | 1,392,806 | 2.54 | 4,038 | 3.45 / 1.44 | −9.11 (−7.33) ns | 33,048 | 87 s |
| K3 (before), dense pack, older netlist | 1,700,016 | 3.10 | 4,171 | 3.31 / 1.57 | | | 102 s |

Peak RSS 742 MiB. Timing weight 8 instead of 4 (older netlist, seed 1):
HPWL +5% (728k), worst slack −3.9 ns. The worst paths go from a shared
write-address register through address logic to an adder whose output feeds
the M10K address inputs of many engines across the device (Yosys shares the
logic among the engines): about 7 ns of wire to the farthest M10K wherever
the adder sits. Duplicating such logic per engine would be synthesis's or
prepack's job.

**Not routed.** `qcvfitter route`'s netlist front end refuses M10K, DSP,
MLAB memory, PLL, JTAG and HPS cells (docs/flow.md 3.1), so the full design
cannot be routed yet; judged by wirelength, the congestion estimate and K5's
placement-only timing.

### 8.2 Re-placing Quartus's packed design (same ALMs, our locations)

`unfit` of `base.rbf`; blocks and pads fixed at Quartus's sites; `--unfit-pack
--chain-head any --skip-type CMUXVG,CMUXHG --exclude GPIO_`, command
defaults otherwise. All legal (1,240 decoded ALMs with trusted summaries).

| | HPWL | / Quartus | LABs | congestion peak / mean | worst slack (our sta, placement only) | time |
|---|---:|---:|---:|---|---|---:|
| seed 1 | 558,881 | 1.02 | 3,933 | 1.59 / 0.51 | −1.50 ns | 74 s |
| seed 2 | 560,448 | 1.02 | 3,935 | 1.41 / 0.51 | −1.88 ns | 79 s |
| seed 3 | 554,999 | 1.01 | 3,928 | 1.51 / 0.51 | −1.92 ns | 75 s |
| Quartus | 548,640 | 1 | 3,877 | 1.31 / 0.46 | +1.23 ns | |

Annealing from Quartus's own placement: a T = 0 pass lowers it to 541,809;
the default schedule melts it at the first temperature (HPWL 2.9M) and ends
at 631k; a cold short-range anneal ends at 538k.

### 8.3 Calibration designs, stand-alone (`tests/place_bench.sh`, 5 seeds, 1 thread)

Mean LABs and HPWL. K3 columns are the figures this file had before K3b.

| Design | E2 K3 | E2 now | E4 K3 | E4 now | E1 K3 | E1 now | defaults now |
|---|---|---|---|---|---|---|---|
| calib1 | 341.8 / 25,544 | 338.6 / 25,258 | 241.6 / 21,373 | 242.4 / 21,578 | 295.0 / 28,226 | 295.0 / 28,217 | 240.0 / 21,526 |
| calib_logic | 35.2 / 3,288 | 35.8 / 3,218 | 35.2 / 3,288 | 35.8 / 3,218 | 28.0 / 2,942 | 28.0 / 2,960 | 34.4 / 3,158 |
| calib_arith | 478.6 / 32,683 | 474.0 / 32,679 | 299.6 / 25,208 | 296.4 / 25,314 | 405.0 / 37,009 | 405.0 / 36,844 | 295.6 / 25,928 |

E4 calib1 (+1.0%), calib_arith (+0.4%) and E1 calib_logic (+0.6%) are within
the seed-to-seed spread (calib_arith E4 seeds range over ±3.5%); the rest is
equal or better. "Defaults now" carry timing weight 4, which trades HPWL for
slack (section 8.4).

### 8.4 Calibration designs inside `qcvfitter build` (`tests/place_flow_bench.sh`, seeds 1-3)

Means of three seeds; `build` with `--lab-inputs 36` and the strict count;
routed to zero overuse in every run. Quartus from docs/flow.md 2.

| Design | placer options | LABs | routing nodes | worst slack (our sta, routed) |
|---|---|---:|---:|---:|
| calib1 | K3 defaults (as in flow.md 2) | 371 | 43,647 | 4.97 |
| calib1 | K3b defaults | 273 | 41,621 | 5.97 |
| calib1 | Quartus | 308 | 33,536 | 9.52 |
| calib_logic | K3 defaults | 45 | 6,796 | 13.54 |
| calib_logic | K3b defaults | 48 | 6,757 | 13.78 |
| calib_logic | Quartus | 55 | 6,159 | 14.68 |
| calib_arith | K3 defaults | 497 | 51,060 | 4.46 |
| calib_arith | K3b defaults | 321 | 48,440 | 6.17 |
| calib_arith | Quartus | 309 | 35,764 | 7.17 |

The router is still not timing-driven in `build`. Chain fill, heads at 0/5
and the bypass make the LABs; the timing weight the slack (same chain
options with weight 1: calib1 4.60, calib_arith 4.38 ns, with a wide seed spread).

### 8.5 One engine and dense fill

- One engine (`--only 'u_core.g_eng[0].'`, now 1,510 ALMs and 88 chains)
  in 13,2-27,16 (84% fill): 12,005 HPWL (min-cut start) against 13,199
  (quadratic) and K3's 14,326 (1,491 ALMs then). It needs heads at 0/5 and
  the bypass: with heads at ALM 0 only, 88 chains do not fit the region.
- Dense: `place_dense_calib1` (90% of a region) passes, and
  `place_k3b_strict_partial` does the same under the strict input count,
  then re-places with half the objects fixed (the case flow.md 3.2 reported).

## 9. What caused the 3x gap

1. **Prepack's dense packing glues the engines together.** Free register
   slots were filled with any register of the same control set (all 32
   engines share clock and enable) and leftover LUTs paired in netlist order
   or over broadcast inputs: 10,328 of 35,337 ALMs hold cells named after two
   different engines. Each such ALM ties two engines; no placement can keep
   an engine compact. `prepack --local on` (opt-in, default unchanged:
   prepack is not this package's) pairs LUTs only over nets of at most 16
   sinks or within the netlist neighbourhood, and puts lone registers only
   into ALMs within four nets of them: 3,670 mixed ALMs, 37,770 ALMs instead
   of 35,337 (+7%), and the HPWL halves (1.39M -> 0.69M, same placer).
   **Recommendation: make `--local on` prepack's default** (or let `build`
   pass it).
2. **A threading bug.** A worker filled its per-phase net-box cache after
   the move was applied, so the first move on each net in a phase was costed
   against a box already holding the new position. At T = 0 with 4 threads
   it tripled the HPWL of Quartus's placement; fixed, fdtd2d went from 1.52M
   to 1.35M (dense pack), and 4 threads now match 1 thread (761k against
   758k).
3. **The start.** The quadratic start interleaves identical engines; the
   min-cut start keeps them whole and takes their DSP and M10K blocks along
   (start HPWL 1.31-1.36M against 1.49M on the final netlist; final 761k
   against 832k on the earlier netlist with the local pack).
4. **Measured, not a cause:** timing and congestion terms cost about 1-2% of
   HPWL (weight 1); serial against parallel annealing is equal now; with
   Quartus's block positions fixed, our annealer matches Quartus (1.01x).

What still separates us from Quartus on fdtd2d: ALM-to-ALM 2-3 pin nets are
twice as long in total (ours 422k over 93k nets, Quartus 213k over 80k; it
keeps 35k of them inside one LAB, we 24k), our netlist has 9% more nets, and
the shared address logic above. Timing: our placement's worst slack is
−6 to −7 ns where Quartus's is +1.2 ns; on Quartus's own netlist we reach
−1.5 to −1.9 ns.

## 10. Shared code changed (K3b)

- `src/alm/alm.{h,cc}`: `arith_carry_initialiser`, `trusted_summary`.
- `src/alm/packreq.{h,cc}`: `load_pack_reqs(..., trust_decoded)` (opt-in);
  D source inferred without `x.reg` (packs from unfit only: prepack always
  writes it); `NetCtx::share_net` (absorbed share LUTs, unfit only); constant
  nets take no pin in `support_nets` (prepack never has constant inputs).
- `src/prepack/prepack.{h,cc}`, `src/cmd/prepack.cc`: `--local on|off`
  (default off; output unchanged when off).

## 11. Open

1. Make `prepack --local on` the default (section 9) after its owner's
   tests; it costs 7% more ALMs on fdtd2d.
2. asm: accept carry-initialiser heads off ALM 0/5 (then `--chain-head any`
   can be the default; Quartus uses ALM 4).
3. Route the full design once the router takes M10K/DSP/MLAB/PLL/JTAG/HPS.
4. LAB-level clustering: Quartus keeps 45% more 2-pin nets inside a LAB.
5. Timing: connection-based timing cost (the net-based weight cannot shorten
   one long connection of a high-fanout net); duplication of logic shared by
   engines.
6. The congestion scale is still relative; calibrate it with routed
   designs now that the flow routes.

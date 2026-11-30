# D1: kept modules (hierarchical synthesis, module hashes, per-module prepack)

Design D fits a repeated module once and stamps the result at every
instance. D1 delivers the netlist side: every instance of a kept module is
the same netlist, cut cleanly at its ports, with a hash that identifies it,
and prepack packs it once and replicates the packing.

```
synth/run.sh (QCV_HIER=1) ── fdtd2d.json: top + one definition per kept module
   │                          (synth/generic.sh: the same for any design)
   ├─ qcvfitter info / modules      kept modules, hashes, boundary nets
   └─ qcvfitter prepack             whole-design .pack (global names)
                                    + <out>.modules/<module>.pack (module-local names)
                                    + <out>.modules/<module>.ports (port map per instance)
```

Code: `synth/hier.py` (plan, ties, report), `synth/flow.sh` (`qcv_hier_*`),
`synth/run.sh`, `synth/generic.sh`, `synth/simcheck.sh` (`QCV_HIER=1`),
`src/netlist/yosys_json.cc` (expansion), `src/prepack/modpack.*`,
`src/cmd/modules.cc`. Tests: `tests/test_d1.cc`, `tests/d1.cmake`,
`tests/d1/` (synthetic design, its committed netlist, `synth.sh`,
`variants.py`).

## 1. Which modules are kept

`synth/hier.py plan` runs inside the Yosys script, after the design is
elaborated with `read_slang --keep-hierarchy` (one module per instance) and
`proc`. It groups the instances of each source module by content (a hash of
the elaborated body with auto-numbered names renumbered by rank and
submodules replaced by their own hash, as G4's `d1.py`), so a **variant** is
one distinct elaborated body: one parameter set, or several that elaborate
the same.

- **Automatic:** a variant is kept when it has **at least two instances**
  and its subtree is at least **`QCV_HIER_MIN` output bits** (default 1000:
  the summed output widths of the elaborated cells, submodules included; a
  memory counts its read width). The fdtd2d engine is 10,812; a two-flop
  synchroniser is 2.
- **Overrides:** `QCV_HIER_KEEP="m1 m2"` keeps every variant of those source
  modules, one instance or not; `QCV_HIER_FLAT="m"` never keeps them;
  `QCV_HIER_MIN=n` moves the threshold. A `QCV_HIER_KEEP` name that is not
  in the design, or cannot be kept, is an error.
- **Never kept:** a module whose subtree holds an I/O pad, a clock buffer,
  vendor IP or JTAG (`soc_system`, `altera_pll`, `sld_virtual_jtag`,
  `altsource_probe`, the hub's `qcv_sld_node`), or that has an inout port.
  These stay at the top, where the hub generator and the pad/clock-buffer
  insertion expect them.
- **Names:** a source module with one variant keeps its name
  (`fdtd_engine`); with several, each kept variant is `<name>$h<8 hex of its
  content hash>` (`mac$h4fc508a3`), so a name does not change when another
  variant appears or goes.
- **Nesting:** a kept module may contain instances of another kept module;
  the reader handles any depth. Prepack's unit is the outermost instance.

The plan is applied with Yosys commands (`hier_plan.ys`: `rename` one member
to the variant's name, `chtype -map` every member's instances to it,
`setattr -mod -set keep_hierarchy 1`). Every later `flatten` (the JTAG hub
step, the coarse synthesis step) stops at kept modules, and every Yosys pass
works per module, so each kept module is synthesized **once per variant with
exactly the flat flow's passes** (G1's `cmpconst`/`addlsb` maps, DSP mapping,
the G1b memory rules), and nothing crosses its ports: no constant
propagation, no logic shared or moved, no ABC across the boundary. I/O pads
(`iopadmap A:top`) and clock buffers (`clkbufmap`, which buffers in the
parent and marks the module's clock port) stay at the top.

Outputs (in the run directory): `hier_elab.json` (elaborated design),
`hier_plan.{ys,json,txt}` (the decision, with the reason per variant),
`fdtd2d.raw.json` (Yosys's netlist) and `fdtd2d.json` (after `ties`).

## 2. Constant and open ports at instances

**Rule: the port is kept and never specialised.** An instance input bit that
is a constant, x, z or unconnected gets a **driver cell** in the parent:
`MISTRAL_ALUT2` with `LUT` 1111 (one) or 0000 (zero; x, z and open read as
zero), one per instance and polarity, named `<instance>$qcv_tie0/1`, with
attribute `qcv_tie` (`hier.py ties`). Likewise a kept module whose output bit
is a constant inside it gets a driver cell inside the module (`$qcv_tie0/1`).
So every port bit of every instance is a real net on both sides, every
instance is the same netlist, and the tile fit sees the port as a pin.
An output left open at an instance stays; its logic is not removed (that
would need cross-boundary optimisation).

The cost is one LUT per instance and polarity (an ALM half) plus the
instance logic the constant would have removed. Specialising (a second
variant per constant pattern) would save that logic but split the cache;
for d204602 it costs nothing that matters: G4 found no engine input with a
constant bit, and the only ties are 3 cells at the kept `fifo_sa` variant,
whose two instances get different constants in `d` (so specialising would
make two variants of one instance each). Where it does cost: ba384c5's three
field RAMs (`ram_tdp`, 1024 x 1280) are kept and every instance ties its
port-A write (`wd_a`, `we_a`) to 0; kept, the RAM maps as true dual port
(487 `QCV_M10K` against 103 flat, the same 545 M10K blocks) and costs 3,840
registers more (section 6). `QCV_HIER_FLAT=ram_tdp` avoids it. Open: a rule
that pushes a constant shared by **all** instances of a variant into the
module (no cache split, so no reason not to).

The reader reports (in `issues`) any instance input still tied to a
constant, and prepack refuses such a netlist with a message naming the
port, rather than packing it into a different shape.

## 3. Reader (`read_yosys_json`)

Any module in the JSON that has a body and is not a black box is a module
definition; an instance of it is **expanded**: the definition is read once
as a netlist of its own (its ports become top-level ports), then copied per
instance. In the flat netlist the stages use:

- cell `<instance path>.<local cell name>`, internal net `<instance
  path>.<local net name>` (local names by the same netnames rule as the top,
  formats.md 1), port nets are the outer nets;
- `Cell::minst` / `Net::minst`: the innermost kept instance (-1 = glue);
  `Cell::inst` is the instance path, exact down to the kept instance, the
  name heuristic only below it (submodules flattened into the module);
- `Netlist::modules` (`ModuleDef`: name, hash, the definition netlist,
  instances) and `Netlist::modinsts` (`ModInstance`: path, module, parent,
  local cell index -> global cell, local net index -> global net).
- A port feed-through (an output port on the same net as an input port)
  joins the two outer nets.

**Module hash** (`Netlist::module_hash()` of the definition): FNV-1a over the
ports sorted by name (direction, local net names) and the cells sorted by
name (type, sorted parameters, pins as port/bit/local net name), as the
design hash but without the module's own name. JSON order does not change
it, renaming the module does not, a change in any cell, parameter,
connection or name does (test `d1_hash_variants`).

A flat JSON (no definitions besides the top) goes through the old path
unchanged: same names, same hash (checked on `tests/data/small.json` and the
flat d204602 netlist against the previous build).

`qcvfitter info` lists the kept modules; `qcvfitter modules` lists hashes,
boundary nets per instance (or per instance path pattern on a flat netlist,
`--groups`), and with `--check-flat` compares the expansion pin by pin with
Yosys's own `flatten` of the same JSON.

## 4. Per-module prepack

`qcvfitter prepack` on a netlist with kept modules (`--modules on`, the
default; `off` packs the expanded netlist flat):

1. each kept module that has instances in the top is packed **once**, from
   its definition netlist, with the command's options;
2. the glue (every cell outside kept instances) is extracted into a netlist
   of its own and packed;
3. the module pack is **replicated** to every instance: object and cell
   names get the instance prefix, nets map through `ModInstance::nets`.

**Boundary rule:** each side sees every port net as a top-level port. So
nothing is absorbed, folded or paired across a module port: an inverter on a
port stays a LUT on its side (it is not folded into the other side's LUT), a
register on a port stays in the module (or glue) that holds it and is packed
there, a DSP absorbs registers only from its own side, and no ALM, chain, MLAB
group or block holds cells of two instances or of an instance and the glue.

Files: the whole-design `.pack` (global names, header `netlist` = design
hash), and per kept module in `<out>.modules/` (or `--module-dir`):
`<module>.pack` (module-local names, header `netlist` = module hash, `meta
module`, `module-hash`, `design-netlist`, `instances`) and `<module>.ports`
(per instance: each port bit's local net and the global net). A stamped tile
is the module pack with `scope <instance path>` for cells and internal nets;
port nets go through the port map, because they carry the outer net's name.
Both files are byte-identical on reruns.

## 5. Results, d204602 (30 Nov, Yosys 0.71 + yosys-slang, shared desktop)

Plan: `fdtd_engine` kept, **32 instances, one variant, one hash**
(`cc4e61861dbf2cc5`); `fifo_sa` has five variants, of which one has two
instances (`u_hmf`, `u_ldf`) and is kept (`fifo_sa$h3c7c73ba`); everything
else is flattened into the top (single instances, or `lut_ram`/`dline`
below 1,000 bits). Vendor cells (`u_pll` 2-bit `outclk`, `u_soc` with all its
ports), the 3-node JTAG hub and the pads are at the top, as in the flat run.

**Synthesis totals** (`summary.py`, which expands kept instances):

| | ALUT halves | LUT | adder | MLAB cells (LABs) | FF | M10K (QCV) | DSP blocks (x18 + x27) | Yosys wall, peak RSS |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| flat | 59,060 | 28,708 | 27,844 | 2,508 (195) | 77,655 | 377 (7) | 99 (193 + 2) | 87 s, 2.3 GB |
| hierarchical | 59,429 | 29,077 | 27,844 | 2,508 (195) | 77,702 | 377 (7) | 99 (193 + 2) | 19 s, 0.54 GB |
| difference | +369 (+0.6%) | +369 | 0 | 0 | +47 | 0 | 0 | 4.6x faster |

One engine: 1,592 ALUT halves (690 LUT, 824 adder, 78 MLAB cells), 2,001
FF, 9 M10K, 6 MUL18X18 (3 DSP blocks), 433 port bits. The rest (glue and
the two FIFOs): 7,837 halves, 11,926 FF, 73 M10K, 3 DSP blocks.

**Boundary nets per engine** (`qcvfitter modules --groups
'u_core.g_eng[*].u_eng'`; on the flat netlist the groups come from the name
heuristic):

| per engine (min / mean / max over 32) | flat | hierarchical |
|---|---|---|
| cells | 2,973 / 3,327 / 3,507 | 3,793 (all) |
| nets in | 346 / 449 / 783 | 268 (all) |
| nets in driven inside another engine | 85 / 329 / 663 | 0 / 143 / 148 (the chain from the previous engine) |
| nets in shared with other engines (broadcast) | 56 / 124 / 128 | 118 |
| nets out | 430 / 442 / 550 | 154 / 158 / 158 |
| sinks of nets out, outside the engine | 624 / 864 / 3,812 | 199 / 204 / 345 |

| whole design | flat | hierarchical |
|---|---:|---:|
| nets driven in one engine with sinks in another | 7,792 | 4,588 (31 x 148: the chain) |
| of those, with sinks in two or more other engines | **93 (mean 30.4 engines)** | **0** |
| nets into two or more engines | 254 (201 from registers, 52 from LUTs) | 118 (64 registers, 53 LUTs: core control, all 32) |

The 93 nets are the shared logic of the flat netlist: logic Yosys built once
(named after one engine) and fed to ~30 engines, such as the address logic of
the delay-line M10Ks. In the hierarchical netlist every engine input is a
port, driven from the core; nothing is computed in one engine for another.
The stitched netlist equals Yosys's own `flatten` of the same JSON pin for
pin (`modules --check-flat`: 143,961 cells, 1,070,046 pins, 0 mismatches).

**Prepack** (`qcvfitter prepack`, per module, 1.3 s for the whole design):

| | ALMs | per engine | rest (glue + FIFOs) | ALMs holding cells of two engines |
|---|---:|---:|---:|---:|
| flat, `--local on` | 37,690 | 813 / 946 / 1,064 (by name) | 7,432 | 8,248 (by name) |
| hierarchical, `--local on` | 38,556 | 1,004 (each) | 5,678 + 2 x 375 | 0 |
| hierarchical, default (dense) | 35,480 | 923 (each) | 5,338 + 2 x 303 | 0 |

Per engine: 31 carry chains, 6 MLAB LABs, 12 blocks (9 M10K, 3 DSP).

**Placement** (`qcvfitter place`, command defaults plus `--skip-type
BNONE,CMUXHG --exclude HPS_ --threads 4`, as docs/placer.md 8.1; slack from
`qcvfitter sta` without routing, pixel clock 13.468 ns):

| | seed | HPWL | LABs | congestion peak / mean | worst slack | TNS | failing endpoints | place wall |
|---|---:|---:|---:|---|---:|---:|---:|---:|
| flat `--local on` | 1 | 667,416 | 4,160 | 1.81 / 0.67 | −5.86 | −19,671 | 14,434 | 143 s |
| | 2 | 655,186 | 4,163 | 1.64 / 0.66 | −6.28 | −36,230 | 35,792 | 145 s |
| | 3 | 706,321 | 4,166 | 1.43 / 0.67 | −8.00 | −13,852 | 12,676 | 144 s |
| hierarchical `--local on` | 1 | 623,253 | 4,177 | 1.78 / 0.62 | −4.87 | −19,121 | 21,393 | 207 s |
| | 2 | 622,037 | 4,174 | 1.61 / 0.61 | −5.56 | −32,007 | 38,224 | 132 s |
| | 3 | 625,971 | 4,177 | 1.70 / 0.62 | −5.05 | −3,873 | 6,470 | 137 s |
| mean | | flat 676,308, hier 623,754 (**−7.8%**) | | | flat −6.71, hier **−5.16** | | | |

(Wall times on a loaded desktop; the hierarchical runs chose the quadratic
start, the flat ones min-cut.)

**Where the timing problem goes.** Classified over the 3,000 worst setup
paths of seed 1:

- flat: worst −5.86 ns, `u_core.dl_wa` (a shared write-address register)
  through the shared address logic to `g_eng[14]`'s M10K `B1ADDR`; the worst
  path inside one engine is −5.63 ns.
- hierarchical: the shared-address paths are gone. The worst path inside an
  engine is −3.22 ns (`tag7` -> `e8_c`); engine -> glue −1.81 ns. The worst
  paths are now **glue control**: `ddr_status` -> `loader_done` -> `rd_on`
  -> FIFO handshakes (`u_fldf`, `u_mapf`) -> `mf_q`, eight LUT levels spread
  across the device (−4.87 ns), and the same stall network into every
  engine's `out_e` register (−4.71 ns; 1,973 of the 3,000 paths are
  glue -> engine). So the timing problem moves from shared engine logic to
  the core's stall/enable fan-out, which is one net set feeding all 32
  engines; D2's floorplan (glue in the middle) or a registered stall
  (RTL) addresses it, not D1.

## 6. Generality

**Synthetic design** (`tests/d1/synthetic.sv`, `QCV_HIER_MIN=64`): `mac`
(DSP multiply-accumulate, inverter on an output port, registers on input
ports) with W=16 x3 and W=12 x2 gives two variants `mac$h4fc508a3` and
`mac$hcbde340c`; `dly` (256 x 16 M10K delay line with a counter) x4, one
instance with a constant `en`, one with an open `ofs` and an open `wa_out`;
`sync2` (2 bits) is below the threshold and is flattened into `dly` and the
top. Flat 272 ALUT halves / 508 FF, hierarchical 285 / 514 (the open/constant
ports of `u_d3` and `u_d2` keep their logic, plus 4 tie cells); M10K 4, DSP 3
in both. The port inverters stay LUTs inside `mac` (not folded across), the
input registers go into the DSP (same side). Tests `d1`, `d1_hash_variants`,
`d1_synth` (resynthesis, plan, ties, `--check-flat` PASS, module packs).

**Older commits** (no engines as module instances): ba384c5's three field
RAMs `ram_tdp` (1024 x 1280, true dual port) are one variant x3 above the
threshold, so they are kept, with the cost given in section 2:

| ba384c5 | ALUT halves | FF | M10K (QCV) | DSP | MLAB LABs |
|---|---:|---:|---:|---:|---:|
| flat | 60,679 | 77,029 | 545 (103) | 98 | 192 |
| hierarchical (ram_tdp kept) | 60,755 | 80,869 | 545 (487) | 98 | 192 |
| hierarchical, `QCV_HIER_FLAT=ram_tdp` (nothing kept) | 60,788 | 77,029 | 545 (103) | 98 | 192 |

With nothing kept the mode runs without error and gives the flat flow's
blocks and registers; the 109 halves (0.2%) come from the different
elaboration path (`--keep-hierarchy` then Yosys `flatten`, against slang's
own flattening), which changes ABC's input. It is not the identical netlist:
run.sh without `QCV_HIER` is the flat flow.

## 7. Function

- **simcheck, hierarchical** (`QCV_HIER=1 synth/simcheck.sh`): every
  module under `sim_top` synthesized in hierarchical mode, the JSON qcvFitter
  reads (after `ties`) written back to Verilog by Yosys, with the commit's own
  testbench and NumPy model:
  - d204602: `make test` PASS (ez/hx/hy match, snapshot at 600 / half-res /
    mid-run 300 match, frame matches), `make test-live` PASS (snapshot
    half-res, frame).
  - 3e99f5d (the other engine commit; `fdtd_engine` x32 is one variant
    there too): `make test` PASS (ez/hx/hy, snapshots, frame), `make
    test-live` PASS.
- **Stitching:** `modules --check-flat` against Yosys's `flatten` (d204602
  and the synthetic design: 0 mismatches), so the expanded netlist the stages
  see is the simulated one.
- **equiv.sh** (formal check of qcvFitter's extra maps, per module, on RTL;
  unaffected by the mode since a kept module gets the same passes):
  `fdtd_engine` PASS (3,374 cells proven), `fifo_sa` PASS (1,558).

## 8. Shared code changed

All additive; flat netlists load with the same names and hash.

- `src/netlist/netlist.h/.cc`: `Cell::minst`, `Net::minst`, `ModuleDef`,
  `ModInstance`, `Netlist::modules/modinsts/find_module/root_modinst`,
  `module_hash()`; `compute_hash()` split into `hash_cells()` (same result).
- `src/netlist/yosys_json.cc`: instance expansion (`Loader`); the top-module
  path unchanged.
- `src/cmd/prepack.cc`: `--modules on|off`, `--module-dir`; per-module
  path when the netlist has kept modules. `src/cmd/info.cc`: kept modules
  section. `src/cmd/commands.h`, `src/main.cc`: the `modules` command.
- `synth/run.sh`, `synth/flow.sh`, `synth/simcheck.sh`, `synth/summary.py`:
  `QCV_HIER` hooks (nothing changes with it unset); summary expands kept
  instances.
- Not changed: `src/flow` (`build` calls `prepack()` directly, so it packs a
  hierarchical netlist flat, correctly but without the module rule), the
  placer, router, sta, asm.

## 9. Open, for D2-D5

- **Stamping names.** A tile's cells and internal nets are
  `<scope>.<local>`; its port nets are the outer nets, given per instance
  by `<module>.ports`. `.place`/`.route` scope handling must map port nets
  through that file (the formats' `scope` alone does not).
- **Tile shape.** One engine packs to 1,004 ALMs (`--local on`) or 923
  (dense), 31 chains (longest 32 ALMs), 6 MLAB LABs, 9 M10K, 3 DSP: about
  101 / 93 LABs + 6 MLABs per tile. 433 port bits: 268 input nets (118 of
  them broadcast from the core to all engines, 148 from the previous engine),
  154 output nets.
- **Broadcast inputs.** 118 nets feed all 32 engines (64 from registers, 53
  from LUTs). For stamped tiles they are 32-sink nets across the device; the
  LUT-driven ones (the stall/enable network) are the critical paths now.
  Registering them per tile region (RTL, or a duplication pass in the glue)
  is the obvious next step; D1 does not change RTL.
- **Constant shared by all instances:** push into the module (section 2).
- **Packing density.** `--local on` costs 81 ALMs per engine against dense
  (+9%); inside a module dense packing cannot glue engines together, so
  `--local off` may be the better default for kept modules (the placer
  results above are with `--local on` on both sides).
- **`build`** should call `prepack_modules()` when the netlist has kept
  modules (src/flow, not this package's).
- **Keep threshold** is a size in elaborated output bits; a memory counts
  only its read width (the synthetic `dly` with its 4-kbit RAM is 91 bits).
  Fine for fdtd2d; a weight for memory bits would make it fairer.


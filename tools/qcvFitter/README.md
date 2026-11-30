# qcvFitter

A from-scratch fitter for the DE10-Nano's Cyclone V (5CSEBA6U23I7): Yosys
netlist in, bitstream out. The plan is in [PLAN.md](PLAN.md) and the stage
file formats are in [docs/formats.md](docs/formats.md).

Status: K1, the foundation. The netlist, `.qsf` and `.sdc` readers, the
device model, the stage file formats and `qcvfitter info` work. K2: prepack
and the ALM/LAB legality model ([docs/alm.md](docs/alm.md)). K6: `asm`
(stage files -> `.rbf`) and `unfit` (`.rbf` -> stage files) work and
reproduce Quartus bitstreams bit for bit ([docs/asm.md](docs/asm.md)). K4: `qcvfitter
route` routes ([docs/router.md](docs/router.md)). B4: the FPLL as an
`altera_pll` cell, solver and codec ([docs/pll.md](docs/pll.md)). B2: MLAB
memory as `MISTRAL_MLAB` cells ([docs/mlab.md](docs/mlab.md)). The other
stage commands are stubs.
route` routes ([docs/router.md](docs/router.md)). K3: `qcvfitter place`,
ALM-level annealing with the LAB rules as legality check; K3b: min-cut
global placement, carry bypass, timing-driven by K5's delay estimate
([docs/placer.md](docs/placer.md)). The other stage commands are stubs.
`altera_pll` cell, solver and codec ([docs/pll.md](docs/pll.md)). K5:
`qcvfitter sta`, timing analysis with Mistral's routing delays, within 10 %
of Quartus on its own fits ([docs/sta.md](docs/sta.md)). The other stage
commands are stubs.
`altera_pll` cell, solver and codec ([docs/pll.md](docs/pll.md)). H1/H2: the
HPS/DDR shell image (`shell/soc_system.shell`) and the `soc_system` port map
([docs/hps.md](docs/hps.md)). The other stage commands are stubs.
reproduce Quartus bitstreams bit for bit ([docs/asm.md](docs/asm.md)). B5:
the JTAG debug IP (SLD hub, `sld_virtual_jtag`, `altsource_probe`, the hard
JTAG block) in the synthesis flow and the fitter ([docs/jtag.md](docs/jtag.md)).
The other stage commands are stubs.
of Quartus on its own fits ([docs/sta.md](docs/sta.md)). INT: `qcvfitter
build` runs the whole flow, `drc` is the gate before the board, `bitsim`
simulates the decoded bitstream against the RTL; LAB-only designs go from RTL
to a checked bitstream ([docs/flow.md](docs/flow.md)).

## Build and test

```
nix develop -c tools/qcvFitter/build.sh            # configure, build, run ctest
nix develop -c tools/qcvFitter/build.sh --no-test  # build only
```

- **Output:** the binary is `tools/qcvFitter/build/qcvfitter`, and `build/`
  is ignored by git.
- **Tools:** the dev shell has neither cmake nor the liblzma headers
  Mistral needs, and `flake.nix` stays unchanged, so `build.sh` takes both
  from the flake's own pinned nixpkgs (`nix shell --inputs-from .`). These
  are the same store paths `tools/qfit` was built with.
- **Mistral:** `MISTRAL_ROOT` defaults to
  `/nix/store/ysixl485l00xs6ss85rb9vprf9khrbw7-source` (rev ebfc0dd, the
  revision qfit pins).
- **Rerunning tests:** `nix shell --inputs-from . nixpkgs#cmake -c ctest
  --test-dir tools/qcvFitter/build`.

Tests (`tests/`):

| Test | What |
|---|---|
| `formats` | round trips of `.pack`, `.place`, `.route`, `.sta`, including a relative tile, a partial route, regions and boundary pins; parse errors; speed per 100k objects |
| `netlist` | `data/small.json`, a real Yosys netlist, and a synthetic one with multiple drivers, an undriven input, black boxes, hierarchy and naming corner cases |
| `constraints` | `hw/fdtd2d`'s `.qsf`/`.sdc`, the calibration designs, unknown-command reporting |
| `device` | 5CSEBA6 site counts, port and routing-node lookups, all 1.8 M routing node names, package pins |
| `info_small`, `calib_*` | the binary itself; `calib_*` synthesize qfit's three calibration designs with `tests/synth.sh` (needs yosys) |
| `alm` | ALM and LAB legality rules, accepted and rejected cases; incremental `LabState` against rebuilds, and its speed |
| `prepack`, `prepack_*` | inverter folds, `small.json` in four option sets; the calibration designs packed twice (byte-identical), validated, every cell once, every ALM legal, every LUT/adder half checked against the netlist by exhaustive evaluation (`tests/k2.cmake`) |
| `place` (K3) | `data/small.json`: E2, E1, E4 knobs, determinism, threads, regions (`--region` and from a `.place`), partial placement and `--refine`, relative files; the independent checker rejects broken placements |
| `place_k3b_*` (K3b) | chain shapes and the min-cut start on calib1/calib_arith, the strict LAB input rule of `build`, a strict-count partial re-placement, Quartus's calib1 re-placed from its unfit pack (`tests/k3b.cmake`; flow benchmark `tests/place_flow_bench.sh`) |
| `place_calib*`, `place_dense_calib1` (K3) | calibration designs in E2 (2 seeds, same seed twice byte-identical), E4 and E1, each checked; calib1 at 90% of a region's ALM sites, then re-placed with half its objects fixed (`tests/k3.cmake`; 5-seed benchmark `tests/place_bench.sh`) |
| `alm_quartus_*` | the legality model accepts every ALM and LAB of the Quartus bitstreams in `/tmp/fitlab` and `hw/fdtd2d/build/qfit-base` (skipped when absent) |
| `asm`, `asm_handmade` | K6: LAB encoder against decoder on synthetic logic, side file, DQS16 slots, design rules; a hand-written counter routed, assembled and decoded |
| `mlab`, `mlab_yosys`, `b2_*` (`tests/b2.cmake`) | B2: MLAB memory codec and legality, the open flow's memory LABs encoded and decoded, Quartus's 224 memory LABs as cells against the fit report and the RTL, a simulated design ([docs/mlab.md](docs/mlab.md)) |
| `pll`, `b4_*` (`tests/b4.cmake`) | B4: PLL solver against Quartus's reports, FPLL bits from parameters against both reference bitstreams, round trip with the PLL as a cell, stand-in simulation |
| `sta`, `k5_*` (`tests/k5.cmake`) | K5: a hand-checked circuit, exceptions, the delay model; against Quartus on the unfit reference fits (within 10 %), incremental update against a full analysis, placement-only analysis (skipped without the reference data) |
| `jtag`, `b5_*` (`tests/b5.cmake`) | B5: the hard JTAG cell; hub and nodes against the hubs decoded from `base.rbf` and `ddr_test.rbf` and against Quartus's node sources, TDO stream by TDO stream (`b5_commits` opt-in: `QCV_B5_COMMITS=1`) |
| `k6_*` (`tests/k6.cmake`) | K6 round trips of the Quartus reference bitstreams, simulation of the decoded netlists against the RTL, a LUT edit through asm, the hand-written design simulated (skipped without `/tmp/fitlab` and `base.rbf`) |
| `hps`, `h1_*` (`tests/h1.cmake`) | H1/H2: port map, shell format, both reference designs against the map, soc_system-only assembly; round trips with the shell as a file, the stitch both ways, the recorded shell, the no-HPS blank state, refusals, the simulation hook's elaboration |
| `bs_*` (`tests/bs.cmake`) | BS: the decoded Quartus bitstream simulated at the pins against the RTL and the NumPy model (`make test`/`test-live`/`status` equivalents; opt-in `QCV_BS=1` for the long ones), unfit's input pads ([docs/bitsim.md](docs/bitsim.md)) |
| `int`, `int_*` (`tests/int.cmake`) | INT: six small designs and the calibration designs (3 seeds) RTL -> Yosys -> `build` -> drc -> bitsim (2000 cycles) -> byte-exact round trip; drc negative tests; drc on Quartus's calibration files; round trips of ddr_test and the two fits unfit was reported to crash on (docs/flow.md) |
| `f2a`, `f2a_*` (`tests/f2a.cmake`) | F2a: five block designs (M10K, DSP, PLL with I/O register, open drain, JTAG hub + probe) through synthesis, `build`, drc, bitsim against the RTL and the round trip; drc negative tests for D8 and D12-D14; 8703173's RTL in the pin-level harness (opt-in `QCV_F2A_BS=1`) ([docs/flow.md](docs/flow.md) 8) |
| `f2c`, `f2c_*` (`tests/f2c.cmake`) | F2c: MLAB memory and the HPS through the flow: `f2c_mlab`, `f2c_hps` (soc_system with a deterministic HPS model), `f2c_hps_ddr` (hw/hps_ddr), `f2c_m10k_const0`, drc negative tests for D15-D17 ([docs/flow.md](docs/flow.md) 9, [docs/hps.md](docs/hps.md) 8) |
| `route`, `route_calib*` (K4) | router and independent checker: Quartus's routing of the calibration designs reduced to endpoints (`data/route/`), rerouted from scratch, with LUT input permutation, locked clocks, 90% locked, a region, boundary pins; the checker is shown to catch corrupted results |

## Commands

```
qcvfitter info <netlist.json> [--qsf f] [--sdc f] [--top T] [--depth N] [--issues N] [--no-device]
qcvfitter rbf2route <in.rbf> -o <out.route> [--check]   routing of an existing bitstream (reference data)
qcvfitter prepack <netlist.json> [--qsf f] -o <out.pack> [--density high|low] [--chain-spare fill|open]
                  [--no-route-through] [--fit-rpt f]     ALMs, carry chains, MLAB groups, blocks (docs/alm.md)
qcvfitter prepack --validate-rbf <quartus.rbf>           check every ALM/LAB of a Quartus fit with the legality model
qcvfitter unfit <in.rbf> -o <prefix> [--pin f]     bitstream -> .json .pack .place .route .bits (K6)
qcvfitter asm <json> <pack> <place> <route> [--bits f] [--qsf f] -o <out.rbf>   stage files -> .rbf (K6)
qcvfitter asm --compare <a.rbf> <b.rbf>              differing configuration bits by class
qcvfitter shell extract|check|blank|show|map ...     HPS/DDR shell image, soc_system port map (H1/H2, docs/hps.md)
qcvfitter route ...                                     negotiated-congestion router (K4, docs/router.md)
qcvfitter place <json> <pack> -o <out.place> [--qsf f] [--fixed f] [--region ..] [--mode e1|e2] ...
                                                        ALM-level placer (K3, docs/placer.md); --check, --measure
qcvfitter build <json> --qsf f --sdc f -o <dir> [--seed N] [--pins f] ...   the whole flow (docs/flow.md)
qcvfitter drc <in.rbf> --qsf f [--netlist j] [--route f] [--sta f]   the gate before the board (docs/flow.md 4)
qcvfitter bitsim <in.rbf> --rtl <dir> --sdc f [--pins f.pin]     decoded bitstream against the RTL (docs/flow.md 5)
qcvfitter sta <json> <pack> <place> [<route>] --sdc f -o <out.sta> [--report f]   timing (K5, docs/sta.md)
```

`info` prints the load time and peak memory, cell counts by type (the
`total` line uses the same format as `synth/by_module.py`), cell counts by
instance at a given depth, the load-time checks, the device's sites, and the
constraint summary.

## Netlists

- **fdtd2d:** `nix develop -c tools/qcvFitter/synth/run.sh hw/fdtd2d <out>`
  (about 100 s), then `qcvfitter info <out>/fdtd2d.json --qsf
  hw/fdtd2d/fdtd2d.qsf --sdc hw/fdtd2d/fdtd2d.sdc`. It loads in about 0.9 s.
- **Plain Verilog,** such as qfit's calibration designs, copied to
  `tests/designs/{calib1,calib_logic,calib_arith}`:
  `nix develop -c tools/qcvFitter/tests/synth.sh tools/qcvFitter/tests/designs/calib1 /tmp/calib1`
  writes `/tmp/calib1/calib.json`.

## Layout

```
src/main.cc           subcommand table
src/cmd/*.cc          one file per subcommand (stage packages edit only their own file)
src/netlist/          Netlist, Yosys JSON reader, hash, hierarchy
src/constraints/      .qsf, .sdc, shared Tcl tokenizer
src/device/           Device (over Mistral), site/node/port names
src/formats/          header, regions, boundary pins; .pack .place .route .sta
src/alm/              ALM/LAB legality model, .pack -> requirements, Quartus validation
src/prepack/          the packer
src/place/            K3/K3b: placer model, min-cut global placement, annealer, timing estimate, independent checker
src/util/             JSON pull parser, text and name helpers
src/asm/              K6: LAB model and codec, unfit, asm, bit classes, periphery, design rules
src/blocks/jtag/      B5: hard JTAG block (CTRL) <-> cyclonev_jtag cell
ip/jtag/              B5: sld_virtual_jtag, altsource_probe, SLD hub (Verilog library for the flow)
bitsim/               BS: pin-level harness (run.py, prep.py, tb.cpp, models/, commits/) for decoded bitstreams and the RTL
src/flow/             INT: physical endpoints (ports per net, for route and asm), drc rules
tests/                unit tests, synth.sh, designs/, data/
```

**qfit code reuse.** `CMakeLists.txt` compiles `tools/qfit/src/physnet.cc`,
`decode.cc` and `route.cc` in place into a `qfit_core` library, and
`qcv_core` links it. qcvFitter thus uses qfit's routing-graph access, LAB
decoder and A* router, and fixes to them reach both tools, without changing
qfit or its build. Linking qfit's binary is not possible, and copying the
files would fork them. `qfit/src/eco.cc` and `main.cc` are not used.

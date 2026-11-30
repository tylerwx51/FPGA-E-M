# qcvFitter

A from-scratch fitter for the DE10-Nano's Cyclone V (5CSEBA6U23I7): Yosys
netlist in, bitstream out. The plan is in [PLAN.md](PLAN.md) and the stage
file formats are in [docs/formats.md](docs/formats.md).

Status: K1, the foundation. The netlist, `.qsf` and `.sdc` readers, the
device model, the stage file formats and `qcvfitter info` work. K4: `qcvfitter
route` routes (docs/router.md). The other stage commands are stubs or belong
to packages in progress.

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
| `route`, `route_calib*` (K4) | router and independent checker: Quartus's routing of the calibration designs reduced to endpoints (`data/route/`), rerouted from scratch, with LUT input permutation, locked clocks, 90% locked, a region, boundary pins; the checker is shown to catch corrupted results |

## Commands

```
qcvfitter info <netlist.json> [--qsf f] [--sdc f] [--top T] [--depth N] [--issues N] [--no-device]
qcvfitter rbf2route <in.rbf> -o <out.route> [--check]   routing of an existing bitstream (reference data)
qcvfitter route ...                                     negotiated-congestion router (K4, docs/router.md)
qcvfitter prepack | place | sta | asm | drc | bitsim    stubs or other packages (K2, K3, K5, K6)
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
src/util/             JSON pull parser, text and name helpers
tests/                unit tests, synth.sh, designs/, data/
```

**qfit code reuse.** `CMakeLists.txt` compiles `tools/qfit/src/physnet.cc`,
`decode.cc` and `route.cc` in place into a `qfit_core` library, and
`qcv_core` links it. qcvFitter thus uses qfit's routing-graph access, LAB
decoder and A* router, and fixes to them reach both tools, without changing
qfit or its build. Linking qfit's binary is not possible, and copying the
files would fork them. `qfit/src/eco.cc` and `main.cc` are not used.

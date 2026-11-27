# qfit — incremental fitter on top of a Quartus base fit

After an RTL edit to `hw/fdtd2d`, qfit produces a bitstream for the DE10-Nano
in about 15 seconds, where Quartus Lite's full compile takes 10–11 minutes.
It works on top of the last full Quartus compile: only the logic that changed
is placed and routed again, into resources that compile left free, and those
bits are patched into Quartus's own configuration. Everything else stays
bit for bit what Quartus built, including the HPS, DDR3, PLL, DSPs, RAMs, I/O
and clocks. When a change is beyond what qfit can do safely, it says why and
the normal Quartus compile runs instead.

## Usage (hw/fdtd2d)

```
# ... edit rtl/*.sv ...
make build                    # qfit -> build/qfit/fdtd2d.jam (~15 s); when qfit
                              # cannot do the change: a warning, then the Quartus compile
make program                  # loads whichever of the two the last build produced
FORCE_QUARTUS=1 make build    # skip qfit, Quartus compile
make fit                      # Quartus with the full fitter, always
```

`make build` runs `hw/fdtd2d/scripts/build.sh`:
- **Base:** after every Quartus compile it records that compile as the qfit
  base (`build/qfit-base`, about 20 s). It can only do that while the
  sources are still the ones the `.sof` was compiled from (the build ID). If
  the first edit is made before any base exists, that build uses Quartus.
- **Fallback:** if qfit declines the change, fails, or its binary is
  missing, the warning gives the reason and the Quartus compile runs. The
  reason is printed again at the end. Changes to `fdtd2d.qsf`,
  `fdtd2d.sdc` or `soc_system.qsys` always go to Quartus.
- **Output:** a qfit build writes `build/qfit/active` and leaves
  `output_files/` alone, because that stays the base the next qfit build
  patches.
- **No change:** if the sources match the `.sof`, nothing is built.

`make program` plays the JAM file with `quartus_jli`, since `quartus_pgm`
only takes `.sof`. `make sdcard` still uses the last Quartus build, and warns
when a qfit build is newer. The JTAG chain is shared with `make serve`. While loading,
the program script pauses the web server and drops its link, and the server
reconnects by itself afterwards. The board keeps the base build's build ID,
because the build-ID ROM is not patched; see Limits.

Tools: `QFIT` (the binary from `tools/qfit/build`), `YOSYS`, and `SLANG` (the
yosys-slang plugin, `slang.so`). The defaults are in `hw/fdtd2d/Makefile` and
`scripts/front.sh`. The SLANG default points at the build in the
`fpga-cpu-oss` worktree.

## Verified on the board

Each edit below went through `qfit-eco.sh` on top of the Quartus base. The
result was loaded with `qfit-program.sh` and read back with `make status`.

| Edit | What it exercises | Result |
|---|---|---|
| status probe `passes` field replaced by a free-running 32-bit pixel-clock counter | new registers, 32-bit carry chain across two LABs, clock routing, moving sinks of a black box (the probe) | probe reads 74,3xx,xxx/s (the 74.25 MHz pixel clock) |
| `vic_reg <= sh ^ 8'h0F` in the I2C status logic (50 MHz domain) | changing existing registers (enable and sync reset folded into LUTs), inputs from a state machine Quartus re-encoded one-hot | reg 0x3E reads 0x1F instead of 0x10 |
| NACK field replaced by `step_count[7:0] ^ 8'hA5`, registered on the pixel clock | LUT logic on base registers, second clock domain | reads `step_count ^ 0xA5`, e.g. 0x23 at step 0x186 |
| all three together, through the make targets (then `make qfit` / `make qfit-program`) on a copy of the project | the whole flow | all three values as above; the core keeps running at 60 steps/s with DDR up |

The combined edit takes 6.9 s with the first placer and 15 s with the current
one. Of that, 6 s is the diff and 3 s is place, route and patch.

## How it works

```
qfit-base.sh (after each Quartus compile; make build does it)
  quartus_cdb --back_annotate=lc   site of every register and LUT, by name
  quartus_cpf                      uncompressed .rbf and a JTAG .svf of the .sof
  front.sh                         coarse Yosys netlist of the compiled RTL (1 s)
  map.rpt, sta.rpt                 state machine encodings, inverted registers, timing

qfit-eco.sh (make build)
  front.sh            coarse Yosys netlist of the edited RTL (yosys-slang, 6 s)
  ecodiff.py          structural hash of every sink (register bit, black-box pin,
                      output, memory) down to register outputs; changed and new
                      registers and pins, their logic cones, and how each cone
                      input and output binds to the base (plan.txt)
  eco_synth.sh        Yosys maps only the changed logic to Cyclone V cells (0.2 s)
  qfit eco            decode the base, place, encode, route, check timing, write .rbf (3-5 s)
  rbf2jam.py          .rbf -> JAM for quartus_jli
```

**Matching to the base.** Registers are matched by name: Quartus's
`fdtd_core:u_core|x[3]` is Yosys's `u_core.x` bit 3. Some cases need extra
work:
- **Arrays:** register arrays (pipeline stages) are flattened like Quartus
  does, so `cz[7][0][5]` matches word 7, lane 0, bit 5.
- **Duplicated registers** (`~DUPLICATE`) all lose their sinks to the new one.
- **Inverted registers:** registers Quartus stores inverted are read inverted.
- **Re-encoded state machines:** when Quartus re-encodes one (one-hot), each
  RTL state bit is rebuilt from its state registers, using the encoding
  table in map.rpt.
- **Unused enum bits:** enum bits above the largest value are known to be 0.

**Changed registers** either keep their base flip-flop or move:
- **Kept in place:** the register stays where Quartus put it. Its D comes
  from the packed-register path (an E/F pin), and its fan-out is untouched.
  qfit does this when the pin and enable checks allow it.
- **Moved:** a new register takes over every sink that is still live. Sinks
  that only fed the replaced logic are left alone.

**Placement.** New logic goes into free ALMs as close as possible to the
base logic it connects to:
- **Free ALMs in used LABs:** registers can go there only if the LAB already
  has a clock line with the same clock, no enable and an inactive async
  clear.
- **Free LABs:** carry chains go into LABs Quartus left entirely free,
  continuing into the LAB below.

**Encoding** is the inverse of the calibrated decoder below. **Routing** is
A* over Mistral's routing graph from any wire the net already owns. When a
path is blocked, it takes wires from other nets and re-routes their sinks
(rip-up and reroute, up to 8 deep).

**Timing** is an estimate with nextpnr-mistral's wire and cell delays
(1.1 V, 100 °C). New register-to-register paths must fit the tightest
fabric clock period (13.46 ns) with 0.3 ns margin. A base sink moved to a
new driver may become later by at most the base's worst slack (from
sta.rpt, 1.05 ns on the pixel clock) minus the margin, because Quartus
only reports the worst path, not each one. Paths into JTAG-clocked logic
(source/probe, the SLD hub) are exempt. If the estimate fails, qfit
declines and Quartus runs. `QFIT_IGNORE_TIMING=1` overrides this; don't
use it for anything you rely on.

## Limits (these fall back to Quartus)

- Memory contents or ports changed (M10K/MLAB). ROM-content changes
  (`gen/*.mif`) are already fast with the dev shell's fit-skipping
  `quartus_sh` wrapper. The build-ID ROM is not patched, so a qfit build
  reports the base's build ID.
- Changed logic that reads a RAM, a DSP or a black-box output directly, or
  a register Quartus removed or merged. Top-level output pins changed.
- Asynchronous resets, falling-edge clocks, or a register on a clock no
  base register uses.
- Routing that cannot be completed. This is the usual failure near the
  densely packed core and engines: moving a register whose sinks sit in a
  full LAB.
- The timing estimate fails. In tests, an edit that doubled `step_count` was
  estimated at about 30 ns on the 13.5 ns pixel clock, and the board indeed
  counted wrongly when timing was ignored. An edit inside the step engines
  (`cz[4]`) was declined at routing.

The timing model is an estimate, not Quartus's sign-off timing. It ignores
clock skew and uses typical wire delays per type. Until it has been
calibrated against Quartus's timing on qfit builds, treat margins under
about 1 ns with care.

## Decoder

`src/decode.cc` turns the configuration into logic and `qfit sim` simulates it
cycle by cycle. Its semantics come from Mistral's LAB diagrams, nextpnr's
encoder and Quartus's own `cyclonev_lcell_comb` simulation model (in
`quartus/eda/sim_lib/cyclonev_atoms.v`). Where those disagree or say nothing,
the calibration suite settled it; each such point is a flag in `Conventions`
(decode.h), with the measured value as the default:

- LUT inputs and outputs are physically inverted; unrouted LUT inputs read
  physical 0. MLAB masks are stored permuted.
- Each half holds two 4-input functions u, v of (A, B, own C/D, TA). A half's
  output picks a pair with its TS and u or v with its *own* F.
- Adders (one per half): sum = cin ^ f0 ^ op2, op2 = !f2(F) or the share-in;
  share-out = f2(TA). Shares run top -> bottom -> next ALM.
- Carry: cut to 0 into ALM 0 unless TTO_DIS, into ALM 5 unless BTO_DIS
  (the *_DIS bits let the carry through). In the base fit, 977 LABs with a
  chain arriving from the LAB above have TTO_DIS set, against 22 without.
- Registers: FF f of a half takes the E/F pin when xPKREG(1-f) is set.
  TCLK_SEL clocks top FF0 and bottom FF1, BCLK_SEL the other two.
  Mistral's CLKk_INV picks CLKIN.1 over CLKIN.0 and CLKk_SEL inverts (names swapped).
  EN*_NINV set inverts the enable; EN*_EN clear means always enabled. The
  synchronous clear only acts on registers fed from the pin path (packed,
  or xSLOAD_EN), when xSCLR_DIS is clear. A free LAB's async clear defaults
  to DATAIN3; Quartus uses the global ACLR0 line instead, and so does qfit.

### Calibration

`calib/` generates random designs (`gen_calib.py <seed> <dir> [n] [all|logic|arith]`),
compiled and back-annotated with Quartus. `check.sh` forces every register to
the RTL state each cycle and compares one clock edge, so each mismatch is a
local decode error. Current results:

| Design | Registers | Local errors | Free-running, 2000 cycles |
|---|---|---|---|
| mixed (enables, clears, loads, arithmetic) | 2276 | 0 | all 2292 registers and 16 pins match |
| logic only | 389 | 0 | 16 pins match |
| arithmetic only | 2718 | 0 | 16 pins match |

## Commands

```
qfit eco <model> <base.rbf> <ba.qsf> <plan.txt> <netlist.txt> <out.rbf>   apply an ECO
qfit roundtrip <model> <in.rbf> <out.rbf>     load and save unchanged
qfit drivers <model> <rbf>                    every block input and its driver (diff two builds)
qfit sim <model> <rbf> <cycles> [...]         cycle simulation of the decoded LAB logic
qfit survey <model> <rbf>                     free LABs/ALMs, carry chain statistics
qfit bmux <model> <rbf> <x> <y> [all]         block settings of one LAB (x < 0: all LABs)
qfit alm / ffs / extract / rninfo             decoder and routing-graph inspection
```

## Building

```
cmake -S tools/qfit -B tools/qfit/build -DMISTRAL_ROOT=<mistral source, rev ebfc0dd> -DCMAKE_BUILD_TYPE=Release
make -C tools/qfit/build qfit
```

Needs cmake, python3, gcc and xz (liblzma). The pinned Mistral needs
`-include array -include cstdint` with current GCC; CMakeLists.txt adds them.
`tools/qfit/build` is ignored by git.

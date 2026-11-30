# G1: Yosys netlist of d204602 that fits

Result: **59,376 ALUT halves** (limit 70,000; device 83,820), **99 DSP blocks**
(limit 112), **370 M10K** (limit 553). MLAB use: 221 LABs. Yosys takes 87 s
(`run.sh` 92 s in total). The tuned netlist matched the RTL in a formal check
of every module except `fdtd_core`, and in a bit-exact system simulation of
the synthesized `fdtd_core`.

## Before / after (whole design, `run.sh`)

The baseline is stock `synth_intel_alm` with G4's vendor-stub fix
(`QCV_BASELINE=1`). It reproduces G4's numbers.

| | baseline | after | Quartus (fit.rpt) |
|---|---:|---:|---:|
| ALUT halves (LUT + arith + MLAB cells) | 90,079 | **59,376** | 48,662 comb. ALUTs |
| LUT cells | 31,348 | 28,530 | |
| adder bits (MISTRAL_ALUT_ARITH) | 55,711 | 27,826 | |
| MLAB cells / LABs | 3,020 / 221 | 3,020 / 221 | 224 LABs (2,240 ALMs for memory) |
| halves counting MLAB as LAB area (20 per LAB) | 91,479 | 60,776 | |
| ALM estimate (LUT6 + other LUTs/2 + arith/2 + 10 per MLAB LAB) | ~47,100 | ~31,700 | 31,899 ALMs needed |
| FF | 83,890 | 77,696 | 57,818 |
| MUL18X18 + MUL27X27 | 193 + 2 | 193 + 2 | 192 + 3 (110 + 2 blocks) |
| DSP blocks (rule below) | 99 | **99** | 112 |
| M10K | 370 | **370** | 344 |
| MISTRAL_NOT | 6,048 | 6,055 | |

The ALM estimate is a lower bound for packing: 41,910 ALMs on the device. It is
not an acceptance number.

### Per module

The engine numbers come from one `fdtd_engine` synthesized alone (`engine.sh`;
its inputs are all live ports in the design too). The rest of the design is the
total minus 32 engines. The per-module rows that `run.sh` prints are only
approximate (see "Attribution" below).

| | baseline | after | Quartus |
|---|---:|---:|---:|
| **one engine:** LUT / arith / MLAB cells | 787 / 1,684 / 78 | 697 / 824 / 78 | 1,375 ALUTs, 6 MLAB LABs |
| one engine: ALUT halves | 2,549 | **1,599** | |
| one engine: FF / M10K / MUL18X18 | 2,193 / 9 / 6 | 2,001 / 9 / 6 | 1,423 / 8 / 3 blocks |
| **rest** (total − 32 engines): ALUT halves | ~8,500 | ~8,200 | |

Of the rest, `u_snap` holds about 1,700 halves, 512 of them MLAB cells: its
snapshot RAM is dual-clock (see "Memories").

## What each change bought

Both changes are techmaps run in the coarse step before `alumacc`. To insert
them, `flow.sh` writes out synth_intel_alm's coarse step; everything else is
stock.

| change | one engine (halves, FF) | whole design |
|---|---|---|
| `cmpconst.v`: compare with a constant → LUT logic | −855 halves | most of −30.7k |
| `addlsb.v`: drop adder bits that add constant zero | −113 halves, −192 FF | |
| both | 2,549 → 1,599 halves, 2,193 → 2,001 FF | 90,079 → 59,376 |
| G4 stub fix (correctness, not size) | — | snapshot node and vendor ports kept |

- **cmpconst.v.** alumacc turns every `$lt/$le/$gt/$ge` into a subtracting
  carry chain, one adder bit per bit of width. The engine saturates five times
  per lane (`sat_op` ×4, `round_sat` ×3, `sat_add`), with two compares each
  against constants such as `26'sd524287`. That came to about 720 adder bits
  per engine (16 compares of 20/21 bits, 12 of 26, 4 of 21). With one side
  constant, a compare is an AND/OR chain, and abc9 packs about five bits into
  each LUT6. Yosys's own `cmp2lut.v` stops at 6 bits; this map takes the wider
  ones. Quartus does the same: its engine has no compare chains.
- **addlsb.v.** `(hx <<< 17) - (d <<< 16)` and the similar `h5_ba`, `h5_bb` and
  `e9_b` add 16 zero LSBs. Neither wreduce nor alumacc trims low bits, so Yosys
  built 37–42-bit chains, and the registers on the zero bits stayed in. Quartus
  removes the same registers: its map report lists `h5_ba/h5_bb/e9_b/e10_b`
  as "Stuck at GND".

The `c_h`/`c_e` hypothesis in the brief was wrong, as G4 also found. Nothing
in the core missed DSP mapping. See "Attribution".

## DSP rule (accept 1)

**Two MUL18X18 share one block; a MUL27X27 takes a block alone; three MUL9X9
share one.** Blocks = ceil(n18 / 2) + n27 + ceil(n9 / 3) = 97 + 2 = 99.

Evidence:
- Mistral's `docs/cyclonev_details.rst` (DSP section) lists the modes: "Two
  18x19 multipliers in parallel", "One 27x27 multiplier", "Three 9x9". In
  two-multiplier mode the inputs are ports A and B, and RESULT[73:37] carries
  B's product.
- Quartus's `fdtd2d.fit.rpt`, "Fitter DSP Block Usage Summary": "Two Independent
  18x18: 110, Independent 27x27: 2, Total 112" for 192 signed 18x18 and 3 mixed
  multipliers. Quartus uses all 112 blocks only because it had spare ones:
  engines 0–26 use 3 blocks each, engines 28–31 use 6. Packed two to a block,
  the same multipliers need 99 blocks. That is also why the brief saw "16 DSP in
  the core": those are engine multipliers spread over more blocks.
- What pairing needs: both products are signed 18x18 (K_W = OP_W = 18), and
  each engine's pairs share the clock and clock enable. Yosys's MUL18X18 is
  combinational, so the shared clock and enable only matter once the fitter
  pulls the neighbouring registers into the block.

## Memories (accept 2)

- **M10K: 370** of 553: 9 per engine (dline 48/80/40 bits × 512 deep, 20 bits
  per block in 512×20 mode), plus FIFOs, ROMs, and the video line buffer.
  Quartus needs 344, 8 per engine.
- **MLAB: 3,020 cells in 221 LABs.** A LAB as MLAB holds 32 × 20 behind one
  write port and one read address; `by_module.py` groups cells by those ports.
  Per engine 6 LABs (kh 18 bits = 1 LAB, ke 21 used bits = 2 LABs, two lanes),
  192 in all. `u_snap`'s dual-clock RAM is 512 cells (26 LABs). Quartus has
  2,240 ALMs = 224 LABs for memory.
- **Dual-clock RAM** (G4's question): not mapped to M10K. Yosys's
  `MISTRAL_M10K` model and `bram_m10k.txt` have one clock (`clocks 1 1`), so
  `ram_dc` falls through to MLAB. Mapping it cleanly needs a new two-clock M10K
  cell (bram rule `clocks 1 2`) that the fitter's prepack also understands.
  That is an interface decision for K1/K2, so I left it out. At d204602 it costs
  26 LABs, so it matters only for the older live-view commits.
- **Yosys sim-model bug found (matters for K6/bitsim):** `bram_m10k_map.v`
  passes the M10K write enable uninverted in 256×40 mode ("8x40-bit mode uses
  WREN[0], which is positive-true") and inverted otherwise. Yosys's
  `mem_sim.v` model always writes on `!A1EN`, so in simulation every 40-bit
  M10K (FIFOs here) is corrupt, with or without my changes. `mem_sim_vl.v` is
  a fixed copy for simulation. The fitter must encode the enable polarity per
  mode the way the map assumes.

## Other findings

- **Registers.** An engine has 2,001 FF against Quartus's 1,423 (2,193 before).
  Quartus's auto shift-register replacement is off in the `.qsf`, so that is
  not the cause. About 168 are each `dline`'s second register (`q <= r`), which
  Quartus puts in the M10K output register. About 400 are multiplier operands
  and products (`h5_k/h5_a/h5_b/e9_k/e9_a`, `h6_pa/h6_pb/e10_p`), which Quartus
  puts in DSP input and output registers (fit.rpt shows input registers in use).
  Yosys's MUL18X18 and M10K cells have neither register, so this is for K2
  prepack to absorb. FFs are not short: 77,696 of 167,640.
- **Inverters (6,055).** All are driven by FFs. They feed MUL18X18 B inputs
  (2,176), M10K write data (2,394), adder LUT inputs (1,260), and FF data (≈200).
  DSP and M10K inputs have per-bit programmable inverters (Mistral docs), and
  adder inputs can fold the inverter into the LUT mask. So almost all of them
  cost nothing once K2's inverter absorption exists. The metric does not count
  them.
- **Shift registers, resource sharing.** The tag, `cz` and `cm` pipelines stay
  as FFs (Quartus does the same here). `share` finds nothing to merge; the
  `e9_a` saturations are different expressions.
- **Attribution.** autoname names every cell made after flattening after a net
  it drives. The engines' last adders drive `out_e/out_h`, which merge with
  fdtd_core's `c_e/c_h`, so ~20k engine adder bits showed up as "u_core c_h".
  `by_module.py` now assigns cells by the deepest-scoped net name and then by
  neighbours. That is better but still leaks some engine cells into `u_core`,
  so the engine numbers above come from `engine.sh`.
- **run.sh fixes.** G4's vendor-stub fix: parameters kept, stubs re-read with
  `read_verilog -sv -lib`, `keep` on the vendor cells. Checked in the final
  netlist: `u_vjtag` and `u_snap_vjtag` (`ir_in` 2 bits), `u_status`
  (altsource_probe) and `u_pll` with a driven 2-bit `outclk` are all present.
  Also, a fresh checkout has no `gen/build_id.hex`, because it needs the Qsys
  output. A placeholder in the output directory stands in; it only changes a
  32-bit ROM word.

## Equivalence evidence (accept 3)

1. **Formal** (`equiv.sh`). Yosys `equiv_opt -assert` compares each module after
   coarse synthesis up to `share` with the same module after the two maps
   (equiv_simple + equiv_induct). All modules except `fdtd_core` pass, with
   zero unproven:
   fdtd_engine 3,374 equivalences / 11 map templates, fdtd_srcgen 1,431 / 4,
   video 341 / 14, snap 1,236 / 9, host_regs 1,359 / 1, jtag_frame_rx 1,242 / 0,
   adv7513_init 133 / 0. RAMs and ROMs (memories over 16 words) are cut out:
   their read data become free inputs, because the maps do not touch them.
   Register arrays become FFs.
2. **System simulation** (`simcheck.sh`). `fdtd_core` (32 engines, srcgen,
   FIFOs, ROMs) is synthesized with the full flow, down to MISTRAL cells, and
   dropped into the project's own Verilator testbench (`sim/sim_top.sv`,
   `sim/tb.cpp`) with Yosys's cell models. Then `scripts/compare.py` checks it
   against the NumPy model: 64 steps, scene 0. Result **PASS**: Ez/Hx/Hy match
   bit for bit, both snapshots match, and the frame matches. Cycles per step
   (1179.2) and passes (3) are the same as the RTL run (`MODE=rtl`, also PASS).
   The run needs the corrected M10K model above. Stock Yosys fails the same
   way with or without my maps; a 16×40 RAM and the `u_ldf` FIFO alone showed
   it, in both Verilator and Icarus.

## Reproduce

```
nix develop -c tools/qcvFitter/synth/run.sh                  # the numbers (≈95 s)
QCV_BASELINE=1 nix develop -c tools/qcvFitter/synth/run.sh   # baseline
nix develop -c tools/qcvFitter/synth/engine.sh               # one engine alone (2 s)
QCV_NO_CMPCONST=1 / QCV_NO_ADDLSB=1                          # one map left out
nix develop -c tools/qcvFitter/synth/equiv.sh                # formal, ≈35 s
nix develop -c tools/qcvFitter/synth/simcheck.sh             # netlist sim, ≈6 min
MODE=rtl nix develop -c tools/qcvFitter/synth/simcheck.sh    # RTL reference
```

Outputs go to `hw/fdtd2d/build/qcv-synth/` (ignored). Nothing under `hw/` is
edited; `simcheck.sh` works in a copy of `gen/` and `scripts/`.

## Not verified

- `fdtd_core` itself (outside the engines and srcgen) was not checked
  formally, only by the 64-step scene-0 simulation. The live-host scenario
  (`make test-live`: host frames, DDR stalls, source table) was not run on the
  netlist.
- `fdtd2d_top`'s glue logic and the vendor black boxes are not in any check.
  Of its submodules, video, snap and host are checked formally.
- Cell models: the simulation trusts Yosys's MISTRAL models, plus the M10K
  enable fix, which I based on `bram_m10k_map.v`'s comment, not on hardware.
  bitsim and the board will tell.
- The DSP pairing rule rests on the Mistral docs and Quartus's report. Whether
  Mistral can encode two-18x18 mode with these signed operands is for the
  assembler package.
- ALUT halves count a LUT6 as one half. A LUT6 really takes a whole ALM, so the
  ALM estimate (~31,700 of 41,910) is the better measure of fit; only placement
  will show the real figure.

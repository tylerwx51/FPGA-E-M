# G4: per-commit inventory of hw/fdtd2d

What each of the ten acceptance commits needs from qcvFitter, measured on
29 Nov 2026 with yosys 0.71 + yosys-slang (the plugin `synth/run.sh` uses) in
the flake. No Quartus was run. The full machine-readable record is
`inventory.json` (one object per commit). `table.md` is the generated wide
table, and this file is the readable digest.

**Reproduce** (about 25 min on 16 cores; writes to `/tmp/qcv`, then
`inventory.json` and `table.md` here):

```
nix develop -c tools/qcvFitter/gates/G4/run_all.sh [/tmp/qcv]
```

Pieces: `synth.sh <proj> <out>` (`FLOW=baseline|fixed`, `ONLY=elab`),
`d1.sh <proj> <out>`, `d1.py`, `inventory.py`, `report.py`.

## Headline

1. **Every commit synthesizes** with the open flow; no commit had a Yosys
   error. **None fits the ALUT budget** with stock `synth_intel_alm`. Tier 1
   needs 109% of the device's 83,820 ALUT halves before the live view and 134%
   after it (464b3d3 on); tier 2 needs 107%. The PLAN §3 framing that only
   d204602 overflows is incomplete: 8703173 already needs 91,260 halves
   (59,339 of them adder bits).
2. **The baseline flow drops logic.** `synth/run.sh` reads the vendor stubs
   through `read_slang --blackboxed-module` and then unsets their parameters.
   That makes one non-parametric black box per vendor module, and `hierarchy`
   cuts every width-parameterised port to the default width:
   - `u_pll.outclk` goes from 2 bits to 1, so HDMI_TX_CLK (outclk[1]) is left undriven;
   - `u_snap_vjtag.ir_in` goes from 2 bits to 1. With IR bit 1 gone, the snapshot
     logic is constant, and `opt_clean` deletes `u_snap_vjtag` and the whole live view.

   **Fix in the tool flow** (`FLOW=fixed` in `synth.sh`, verified): keep the
   parameters, read the stubs a second time with `read_verilog -sv -lib` after
   `read_slang` so `hierarchy` derives one parametric black box per parameter
   set, and set `keep` on the vendor cells. With that fix every vendor port
   has its full width (checked in the netlist), and the live view comes back:
   +128 M10K and +12,288 MLAB cells at 464b3d3, +512 MLAB at d204602. The
   numbers below are for the fixed flow unless marked *baseline*.
   `tools/qcvFitter/synth/run.sh` still has the bug; G1 and K1 should take the fix.
3. **D1: the 32 engines are one netlist** at RTL. Details are in the D1 section below.
4. **PLAN §3's "c_h / c_e" excess is engine logic, not core logic.** In the
   flat d204602 netlist, 13,899 + 4,775 adder cells are named `u_core.c_h…` and
   `u_core.c_e…`. Those are the nets the engines' `out_h` / `out_e` drive, and
   flattened cells take their output net's name. g_eng-named adder cells
   (34,973) + c_h (13,899) + c_e (4,775) = 53,647, against 32 × 1,684 = 53,888
   for 32 engines synthesized one by one. So the core is not hiding ~20k adder
   bits in missed multiplies; the engines are about 1,700 adder bits each.
   Counting LUTs too, the engines are 80,476 of the 90,079 halves, and all
   non-engine logic is about 9,600, not the ~31,000 PLAN §3 estimates. This
   matters for G1.

## The table

Yosys columns: fixed flow, flat `synth_intel_alm -family cyclonev`. Halves are
LUT + arith + MLAB cells, out of 83,820. Every commit has the same PLL, the
same `.sdc` and the same 46 located pins; they are listed once below the table.

| commit | RTL files (top `fdtd2d_top`, list from `.qsf`) | `make gen` | vendor IP instantiated | LUT / arith / FF | MLAB / M10K | DSP 18×18 / 27×27 (min blocks) | ALUT halves fixed (baseline) | RAMs that matter (mapped) | checks the commit offers | soc_system in git |
|---|---|---|---|---|---|---|---|---|---|---|
| 8703173 | pkg, ram_tdp, ram_sdp, rom, core, video, adv7513_init | ok | PLL; SP `STAT` P80/S1 (no vJTAG) | 31,953 / 59,339 / 79,431 | 0 / 479 | 193 / 0 (97) | 91,292 = 108.9% (91,260) | 3 fields 1024×1280 TDP (3×128); display 1024×640 SDP (64); mat ROM 1024×256 init (26); sine, ramp, cmap, I²C ROMs init | test ✓; status (SP); compare.py ✓; no live view, no host link | n/a |
| 3742404 | + host_if | ok | PLL; vJTAG IR1 `u_vjtag`; SP P80/S1 | 32,073 / 59,430 / 80,886 | 0 / 505 | 193 / 1 (98) | 91,503 = 109.2% (91,524) | mat map writable 2048×256 SDP init (52); build_id ROM | test ✓, test-live ✓; status; host link (fdtd2d-server host_jtag.tcl) | n/a |
| 464b3d3 | + snap, − ram_sdp | ok | PLL; vJTAG IR1 + IR2 `u_snap_vjtag`; SP P80/S1 | 40,518 / 59,480 / 83,130 | 12,288 / 633 | 193 / 1 (98) | 112,286 = 134.0% (91,506) | snapshot 1024×384, write clk / read TCK → 12,288 MLAB cells; display now 2 read ports (128); 64× snap_code ROM 256×6 → 64 M10K | test ✓, test-live ✓; status; live view ✓ | n/a |
| 4e11b2c | = 464b3d3 (RTL and gen/ identical; scenes only) | ok | same | same | same | same | same | same | test ✓, test-live ✓ | n/a |
| c4cd91c | = 464b3d3 (RTL and gen/ identical; scenes only) | ok | same | same | same | same | same | same | test ✓, test-live ✓ | n/a |
| 4beca2d | same files | ok | same | 37,939 / 59,498 / 83,412 | 14,912 / 634 | 193 / 1 (98) | 112,349 = 134.0% (91,421) | + per-lane material LUTs `lut_ram` 32×23 and 32×18, ×64 each → 2,624 MLAB cells; mat_lut ROM 16×39 | test ✓, test-live ✓; live view | n/a |
| ba384c5 | same files | ok | same | 38,240 / 59,690 / 83,678 | 14,912 / 634 | 193 / 1 (98) | 112,842 = 134.6% (92,100) | as 4beca2d | test ✓, test-live ✓; live view | n/a |
| 3e99f5d | pkg, host_if, snap, ram_tdp, rom, fifo, engine, srcgen, core, video, adv7513_init | ok, but `gen/build_id.hex` fails (see notes) | PLL; vJTAG IR1 + IR2; SP P128/S1; **soc_system** | 31,034 / 55,654 / 83,436 | 3,020 / 350 | 194 / 2 (99) | 89,708 = 107.0% (88,033) | per engine: 3 delay lines 512×40/48/80 (9 M10K), 4 lut_ram (78 MLAB); 6 FIFOs 16..256 deep × 256..283 (43 M10K); map RLE ROM 4096×15 init; snap ring 64×256 dual-clock → 512 MLAB | test ✓ and test-live ✓ with a placeholder build ID; status; live view | **no**: gitignored, generated from `hw/hps_ddr/make_soc.tcl` |
| 018451f | = 3e99f5d (RTL identical; Makefile, build.sh, README only) | as 3e99f5d | same | same | same | same | same | same | same | no |
| d204602 | as 3e99f5d | as 3e99f5d | as 3e99f5d | 31,348 / 55,711 / 83,890 | 3,020 / 370 | 193 / 2 (99) | 90,079 = 107.5% (88,339) | + source table 512×256 SDP init (13); phase accumulators 2048×32 (7) | test ✓, test-live ✓ (placeholder build ID); status; live view | no |

**Common to all ten commits**

- **PLL:** one `altera_pll` (`u_pll`), `fractional_vco_multiplier "true"`,
  `operation_mode "direct"`, `pll_type/subtype "General"`. 50.0 MHz in on
  FPGA_CLK1_50. Out 0: 74.25 MHz, 0 ps, 50% duty (`pclk`, the only fabric
  clock). Out 1: 74.25 MHz, 6734 ps (180°), 50% duty (`pclk_out`, to
  HDMI_TX_CLK). `rst` tied 0, `locked` used. This fits the PLAN's B4 range.
- **JTAG IP:** all instances use `sld_auto_instance_index "YES"` and
  `sld_instance_index 0`. `altsource_probe`: `instance_id "STAT"`,
  `source_width 1`, `source_initial_value "0"`, `enable_metastability "NO"`.
  The probe is 80 bits (tier 1) or 128 bits (tier 2); the source is the
  "turbo" bit. Host-side the vJTAG nodes are addressed by instance index (`$idx`
  host link, `$sj` snapshot in `tools/fdtd2d-server/host_jtag.tcl`), so B5 must
  enumerate them in the order Quartus's hub does.
- **soc_system ports used** (tier 2, identical in all three): `clk_clk` ← pclk,
  `reset_reset_n` ← 1. f2h_sdram0 is the read port: 27-bit address, 8-bit
  burstcount, read, waitrequest, 256-bit readdata, readdatavalid. f2h_sdram1
  is the write port: address, burstcount, write, waitrequest, 256-bit
  writedata, 32-bit byteenable. `h2f_reset_reset_n` is open, and the 16
  `memory_*` ports go to HPS_DDR3_* pins. The instance sits under
  `` `ifndef VERILATOR``.
- **No other vendor IP is instantiated** (no altsyncram, altshift_taps, LPM,
  altddio or altclkctrl). All RAMs and multipliers are inferred from RTL.
- **Pins (`.qsf`):** 46 located pins in every commit: FPGA_CLK1_50, KEY[2],
  SW[4], LED[8], HDMI_TX_D[24], HDMI_TX_CLK/DE/HS/VS, HDMI_TX_INT,
  HDMI_I2C_SCL/SDA (bidirectional). All 3.3-V LVTTL (5 wildcard assignments),
  with `FAST_OUTPUT_REGISTER ON` for HDMI_TX_D/DE/HS/VS, so the output register
  goes in the IOE. Tier 2 adds 72 HPS_DDR3_* targets with no `PIN_`
  location (hard HPS pins): SSTL-15 class I ×62, differential 1.5-V SSTL
  class I ×10, plus terminations, current strength, `D5_DELAY`,
  `PACKAGE_SKEW_COMPENSATION` and `GLOBAL_SIGNAL OFF` from the UniPHY
  pin-assignment script. These belong to the shell image (H1), not the fabric fit.
- **`.sdc`** (byte-identical in all ten): `create_clock clk50 20 ns
  FPGA_CLK1_50`, `create_clock altera_reserved_tck 33.333 ns`,
  `derive_pll_clocks`, `derive_clock_uncertainty`, tck asynchronous to
  everything. There are false paths from KEY, SW, HDMI_TX_INT and I²C, and to
  LED, I²C and all HDMI_TX outputs. qcvFitter's sta needs one 74.25 MHz
  domain (13.468 ns) plus TCK; the DDR side timing lives inside the HPS shell.
- **Checks:** every commit has `sim/` (Verilator `sim_top` + `tb.cpp`; tier 2
  adds `ddr_model.sv`), and `make test` passes for all ten. It runs Verilator
  and `scripts/compare.py` (bit-exact against the NumPy model in
  `scripts/model.py`), and the HPS commits need the placeholder build ID.
  `make test-live` (scripted host events) exists from 3742404 on and passes
  in all nine of those commits. `make status` is `quartus_stp -t
  scripts/read_status.tcl`: it reads SP instance 0 twice, one second apart,
  and decodes ADV7513 registers (HPD, VIC, PLL lock), I²C NACKs, init passes,
  scene and step count (steps/s). Tier 2 also decodes the DDR state, probe
  status and passes/s. With an argument it writes the turbo source bit.
  `quartus_stp` callers: `hw/fdtd2d/Makefile` (status, turbo) and
  `scripts/read_status.tcl` in all commits; from 3742404 on also
  `tools/fdtd2d-server/server.py` → `host_jtag.tcl` (host link, plus the
  snapshot live view from 464b3d3 on).

## DSP use (fixed flow)

- **Tier 1** (8703173–ba384c5): 192 MUL18X18, 64 per lane group in `u_core`:
  `e11_p` (inputs registered, output into FFs), `h5_pa` and `h5_pb` (inputs
  from logic, output into FFs). Operands are 17×18 up to c4cd91c and 18×18
  from 4beca2d (graded materials). One more 18×17 for the source (`src_p1`),
  and from 3742404 one 27×27 (20×20, `src_p2`). At most 98 blocks of 112.
- **Tier 2:** per engine, 6 MUL18X18: `e10_p` ×2 (inputs registered),
  `h6_pa` ×2 and `h6_pb` ×2 (output to FF only). That is 192 for 32 engines,
  i.e. 3 blocks each as PLAN §3 says. `u_src` adds 1–2 MUL18X18 and 2
  MUL27X27 (3e99f5d: `p7` 18×17, `rowp2` 10×5 and 27×10 with unregistered
  output, `p9` 20×20; d204602: `p10` 18×17, `p12` 20×20, `p14` 20×16).
  That is 99 blocks minimum, against 112 used by Quartus in the main
  checkout's d204602 fit. No Yosys multiplier absorbs its input or output
  registers into the DSP: the FFs stay in the fabric. qcvFitter's DSP
  prepack (B3) should pull them in to match Quartus's register count
  (58,071 vs Yosys's 83,890).

## RAM notes

- RTL shapes from `memory -nomap` (no mapping) are in `inventory.json →
  rtl_memories`, with depth × width, read/write port counts, synchronous
  reads and init. The mapped blocks per memory are in `ram_blocks`.
- **Initial contents:** ROMs and the init RAMs get their full `INIT` (10,240
  bits per M10K) in the netlist. From 3742404 on, `rom.sv` loads `.hex` only
  under `` `ifdef VERILATOR``; both flows use a copy with the guard renamed to
  `QCV_HEXROM`, as `synth/run.sh` does. 8703173's `rom.sv` has no guard and
  is used as is. `ram_tdp`'s `INIT` is never set.
- **Dual-clock RAM:** the snapshot RAM (464b3d3–ba384c5: 1024×384) and
  `ram_dc` (tier 2: 64×256) are written on pclk and read on TCK.
  `synth_intel_alm` has no dual-clock M10K mapping, so they go to MLAB:
  12,288 and 512 cells. Quartus uses M10K (39 blocks per the snap.sv header,
  and 7 in the d204602 fit). qcvFitter needs dual-clock M10K inference, or a
  pre-map pass, or the tier-1 live-view commits cannot fit (+12k halves).
- **M10K over budget:** 464b3d3–ba384c5 need 633–634 M10K in Yosys against
  553 on the device. Two causes. The 64 per-lane `snap_code` case ROMs
  (256×6, `fdtd_pkg`) each become an M10K. The display buffer's second read
  port (snapshot copy) doubles it from 64 to 128 blocks, because Yosys builds
  read-port copies instead of using the TDP's second port. Both are tool-flow
  issues: case ROMs → LUTs or a shared ROM, and TDP read-port packing.

## D1: are the 32 engines one netlist? (3e99f5d, 018451f, d204602)

**Yes at elaboration.** `fdtd_core` instantiates `fdtd_engine u_eng` in a
`for (g = 0; g < NENG; g++)` generate loop with no parameter overrides
(`L = LANES` default). yosys-slang `--keep-hierarchy` makes one module per
instance (`fdtd_engine$fdtd2d_top.u_core.g_eng[N].u_eng`), so variants were
counted by content. `d1.py` canonicalises each body: auto-numbered names are
replaced by their rank, submodules are hashed recursively, and parameters and
connections are compared by name. All 32 hash identical on all three commits.
A deliberate one-parameter mutation of engine 5 does split it into a second
group, so the check can see a difference.

**Instance connections carry no constants.** No input port of any of the 32
`u_eng` cells has a constant bit. The per-index parts are all live signals:
`active = !p_clear && 6'(g) < p_k` is computed in fdtd_core from the run-time
`p_k`, `src_we[g]` comes from fdtd_srcgen, and the chain links
`in_* = c_*[g]`, `out_* = c_*[g+1]`. Engine 0's inputs come from registers
(`e_dly[6]`, `t_dly[6]`, `e0_h`), and engine 31's outputs go to the exit logic
(`xh`, `x_e`, `x_tag`, all fields used).

**After flattening the copies do differ**, 32 different cell-count profiles:
arith 816–1,308 and FF 2,027–2,112 per engine by name. That comes from
flat-design optimisation across engine boundaries (cross-boundary merging and
ABC on the whole design) and from name-based attribution of merged cells, not
from the RTL. Synthesized alone (`d1.sh` → `eng1/eng2.*`), one engine is
deterministic: two runs are identical. d204602: 784 LUT / 1,684 arith / 2,193
FF / 78 MLAB / 9 M10K / 6 MUL18X18, i.e. 2,546 ALUT halves. 3e99f5d: 791 /
1,684 / 2,192 / same blocks.

**Consequence for D1/D2:** per-module synthesis gives one hashable engine
netlist, as design D assumes. 32 copies are 81,472 ALUT halves. In the flat
d204602 netlist, cells named g_eng plus the engine-output-named c_h/c_e cells
come to 80,476 halves (LUT 24,333 + arith 53,647 + MLAB 2,496). So
module-level synthesis costs about 1% against today's flat run. Everything
else (core control, FIFOs, srcgen, video, host, snap) is about 9,600 halves.
For the design to fit, the engine has to shrink (G1); the core is not the
problem.

## Notes per commit

- **8703173:** the only commit without virtual JTAG (no host link); the board
  is checked only by `make status`. 64 lanes, 1024×1280 fields in M10K.
  `read_status.tcl`'s header says "64-bit probe", but the RTL probe is 80
  bits and the script reads bits up to 79.
- **3742404:** adds the host link (vJTAG IR1, `host_if`), `make serve`
  (`tools/fdtd2d-server`), `make fit`, `test-live` and the build-ID ROM.
  The material map becomes writable (2048×256, `ram_sdp_init`).
- **464b3d3, 4e11b2c, c4cd91c:** the live view (snap.sv, second vJTAG IR2).
  The three commits have identical RTL and generated files; only the
  run-time scenes differ, so one netlist serves all three.
- **4beca2d, ba384c5:** per-lane material tables in MLAB (`lut_ram`, 2,624
  cells: the only MLAB use that is meant as MLAB in tier 1). ba384c5 adds
  per-row source phase (small).
- **3e99f5d, 018451f:** identical RTL (018451f only changes the Makefile,
  build.sh and README), so identical netlists. **`make gen` succeeds, but
  `gen/build_id.hex` fails:** `scripts/build_id.py` hashes every `*_FILE` in
  the `.qsf`, including the ignored `soc_system/synthesis/soc_system.qip`.
  `make test`, `lint`, `build` and `sim` all depend on it, so a clean
  checkout cannot run `make test` until `make qsys` has run, and that needs
  Quartus's `qsys-generate`. With a placeholder `gen/build_id.hex`, test and
  test-live pass. For synthesis, `synth.sh` writes the placeholder ID
  `00000001` into its own output directory. A qcvFitter build needs either
  the real ID (generate soc_system once, H1) or a defined substitute.
- **d204602:** adds the per-row source table (`srctab`, 512×256 SDP init)
  and the phase accumulators (2048×32). Same engine.
- **soc_system:** `soc_system.qsys` and `soc_system/` are never tracked;
  they are listed in `hw/fdtd2d/.gitignore` from 3e99f5d on, and regenerated
  from `hw/hps_ddr/make_soc.tcl`, which last changed in 3e99f5d. So all three
  HPS commits share one `.qsys`, and G3/H1's "once per soc_system.qsys" means
  once. The main checkout's untracked copy is the generated one.

## Not verified / limits

- Synthesis wall times in `inventory.json` were measured with five Yosys
  runs in parallel (150–210 s, 2.3–2.9 GB each); alone they are faster
  (PLAN §3: 101 s for d204602).
- Quartus reference numbers exist only for the main checkout's last fit
  (d204602-like, 27 Nov: 31,899 ALMs, 58,071 registers, 344 RAM blocks, 112
  DSP). There are no Quartus reports for the older commits, so their
  Yosys-vs-Quartus gaps are not measured.
- The exact cause of the per-engine differences after flattening (which
  cells merge across engines) is not traced. Only the totals are reconciled.
- Board behaviour (`make status`, live view) was not exercised; the rules
  forbid board access in this package.

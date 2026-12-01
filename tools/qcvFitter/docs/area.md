# A1: area of the mapped and packed design

Work package A1 makes the netlist qcvFitter fits smaller, with function
proven, for d204602 first and without making the other nine fdtd2d commits
worse. Code: `synth/qcv_area.cc` (a Yosys plugin, built on first use by
`synth/flow.sh`), `synth/addalu.v`, `synth/flow.sh`, `synth/equiv_a1.sh`,
`src/prepack/` (`module_local`). Tests: `tests/a1/`, `tests/designs/a1_area`,
`tests/a1.cmake`.

## 0. Result (30 Nov, d204602 first)

**Packing options of the build flow:** `qcvfitter build` runs `prepack --local
on --module-local off`: the glue packed local (K3b), kept modules (D1) dense
(new default, section 2.7). A flat netlist has no kept modules, so it is packed
`--local on`.

### d204602, hierarchical (`QCV_HIER=1`), ALMs after prepack

| | before | after (build options) | after, all `--local on` | Quartus (needed / used) |
|---|---:|---:|---:|---:|
| **per engine** | 1,005 | **797** | 888 | 843 / 972 |
| ALUT halves (LUT + adder + MLAB) | 1,592 (690 + 824 + 78) | 1,428 (392 + 958 + 78) | | 1,375 ALUTs + 60 memory ALMs |
| registers, in ALMs / in DSP / in M10K | 1,749 / 252 / 0 | 1,509 / 324 / 168 | | 1,421 / about 530 / 168 |
| M10K / DSP / memory LABs | 9 / 3 / 6 | 9 / 3 / 6 | | 8.4 / 3.4 / 6 |
| **rest** (glue + 2 kept FIFOs) | 5,677 + 2 x 376 = 6,429 | 5,629 + 2 x 238 = **6,105** | 5,629 + 2 x 262 = 6,153 | 4,925 / 6,452 |
| glue registers, in ALMs / DSP / M10K | 11,747 / 179 / 0 | 10,148 / 144 / 1,535 + 566 (FIFOs) | | |
| **total ALMs** | 38,589 | **31,609** | 34,569 | 31,899 / 37,564 |
| LABs (estimate: logic ALMs / 10 + memory LABs) | 3,943 | 3,238 | | |
| LABs after placement (3 seeds) | 4,177-4,180 | 3,802-3,832 | 4,048-4,060 | 3,877 (logic) + 224 memory |
| ALUT halves, whole design | 59,429 | 54,335 | | |
| FF, whole design | 77,702 | 70,126 | | 57,818 in ALMs |
| M10K / DSP blocks / memory LABs | 377 / 99 / 195 | 377 / 99 / 195 | | 344 / 112 / 224 |

Targets: at most 880 ALMs per engine (797) and at most 34,500 in all (31,609)
with the build's options: **met**. With `--local on` everywhere (the build
before A1) the engine target is not quite met (888) and the total is 34,569.

### d204602, flat (`synth/run.sh`), `prepack --local on`

| | before | after |
|---|---:|---:|
| ALMs (`--local on` / dense) | 37,708 / 35,460 | 32,682 / 30,242 |
| LAB estimate | 3,838 | 3,335 |
| ALUT halves (LUT + adder + MLAB) | 59,060 (28,708 + 27,844 + 2,508) | 54,398 (19,283 + 32,607 + 2,508) |
| FF | 77,655 | 70,081 |
| M10K / DSP / memory LABs | 377 / 99 / 195 | 377 / 99 / 195 |

### Placement (d204602 hierarchical; `qcvfitter place` defaults + `--qsf`, `--skip-type BNONE,CMUXHG --exclude HPS_ --threads 4`, seeds 1-3; slack from `qcvfitter sta` without routing, pixel clock 13.468 ns)

| | HPWL (mean) | LABs | congestion peak / mean | worst slack (seeds 1/2/3) | mean | TNS (seeds) |
|---|---:|---:|---|---|---:|---|
| before | 636,377 | 4,177-4,180 | 1.73-2.01 / 0.62 | −4.30 / −4.71 / −5.23 | −4.75 | −4,868 / −6,070 / −3,024 |
| **after, build options** | **582,480** (−8.5%) | 3,802-3,832 | 1.43-1.68 / 0.60 | −3.73 / −6.20 / −3.87 | **−4.60** | −1,634 / −5,292 / −908 |
| after, all local | 535,482 (−15.9%) | 4,048-4,060 | 1.26-1.96 / 0.53 | −3.04 / −5.01 / −3.66 | −3.90 | −956 / −2,228 / −1,601 |
| Quartus (docs/placer.md 8.1) | 548,640 | 3,877 | 1.31 / 0.46 | +1.23 | | |

Every worst path above is modelled logic (no placeholder block on it). The
two A1 packings trade: dense modules give 230 fewer LABs (Quartus's count) at
8% more wire and about 0.7 ns of mean estimated slack; all-local gives the
shortest wire and the best slack but 34,569 ALMs. Both are better than before
in ALMs, LABs, wire and mean slack. The seed spread (−3.7 to −6.2 ns for one netlist) is larger than either difference.

### All ten commits (flat flow, `prepack --local on`; before = `QCV_A1_OFF=1`)

| commit | ALMs before → after | LAB est. | ALUT halves | FF | M10K | DSP | MLAB LABs | prepack check |
|---|---|---|---|---|---:|---:|---:|---|
| 8703173 | 34,203 → **30,610** | 3,421 → 3,061 | 56,312 → 52,187 | 73,406 → 68,611 | 479 | 97 | 0 | legal |
| 3742404 | 34,081 → **32,583** | 3,409 → 3,259 | 56,886 → 52,438 | 74,873 → 70,078 | 505 | 98 | 0 | legal |
| 464b3d3 | 36,046 → **34,417** | 3,605 → 3,442 | 60,100 → 55,706 | 76,481 → 72,326 | 544 | 98 | 0 | legal |
| 4e11b2c | 36,046 → **34,417** | (as 464b3d3) | | | 544 | 98 | 0 | legal |
| c4cd91c | 36,046 → **34,417** | (as 464b3d3) | | | 544 | 98 | 0 | legal |
| 4beca2d | 36,812 → **32,957** | 3,739 → 3,354 | 60,120 → 55,804 | 76,763 → 72,569 | 545 | 98 | 192 | legal |
| ba384c5 | 36,232 → **33,127** | 3,681 → 3,371 | 60,679 → 56,040 | 77,029 → 72,835 | 545 | 98 | 192 | legal |
| 3e99f5d | 37,628 → **32,415** | 3,830 → 3,308 | 58,826 → 53,695 | 77,212 → 69,926 | 357 | 99 | 195 | legal |
| 018451f | 37,628 → **32,415** | (as 3e99f5d) | | | 357 | 99 | 195 | legal |
| d204602 | 37,708 → **32,682** | 3,838 → 3,335 | 59,060 → 54,398 | 77,655 → 70,081 | 377 | 99 | 195 | legal |

All inside the device (41,910 ALMs, 553 M10K, 112 DSP); none gets worse; M10K,
DSP and memory LABs unchanged everywhere. (4e11b2c and c4cd91c have the RTL of
464b3d3, 018451f that of 3e99f5d, G1b; they were run anyway and give the same
netlists.)

### Function

| check | result |
|---|---|
| `simcheck` d204602 hierarchical, final flow | `make test` PASS (ez, hx, hy, snapshots at 600 / half-res / 300, frame), `make test-live` PASS |
| `simcheck` d204602 flat, final flow | `make test` PASS, `make test-live` PASS |
| `simcheck` 8703173, ba384c5 (flat, final flow) | 8703173 `make test` PASS; ba384c5 `make test` PASS, `make test-live` PASS |
| `synth/equiv_a1.sh` (formal) | d204602 `fdtd_engine`: register passes PASS (2,247 `$equiv`), adder fold PASS (4,283); `a1_area`: both PASS; each mutant fails the check of its pass (truepol, dsp-sclr: regs FAIL; fold: fold FAIL) |
| `qcv_arith_fold` self-check | every rewrite proven by exhaustive evaluation inside the pass (357 in d204602) |
| `a1_e2e` (`tests/a1`) | `a1_area` through synthesis, build, drc, bitsim against the RTL (3,000 cycles, 0 differing), round trip: PASS; mutants `outreg-ce`, `dsp-sclr`, `truepol`, `fold` each FAIL bitsim |
| prepack legality | every ALM of every netlist above re-read and legal |
| `build.sh` (full ctest, after merging `qcvfitter` with the D2-D4 tiles) | 167 of 167 pass (2 opt-in tests skipped as designed: `b5_commits`, `f2a_bs_8703173_rtl`); `a1_e2e` 138 s, `a1_equiv` 5 s |


## 1. Where the gap was (d204602, before A1)

Ours: the hierarchical netlist (`QCV_HIER=1 synth/run.sh`), one engine as the
kept module, `prepack --local on` (the build's packing). Quartus: its fit of the
same RTL (`hw/fdtd2d/output_files/fdtd2d.fit.rpt`, `.map.rpt`, and `unfit` of
`build/qfit-base/base.rbf`).

### 1.1 Per engine

| | ours (before) | Quartus synthesis (map.rpt) | Quartus fit (fit.rpt) |
|---|---:|---:|---:|
| ALMs (prepack / needed) | 1,005 (965 logic + 40 MLAB ALMs = 6 LABs) | | 842.9 needed (60 of it memory), 972 used |
| LUT cells | 690 + 185 NOT (79 kept as LUTs) | 1,235 ALUTs, adders included | 1,375 ALUTs, adders included |
| adder bits | 824 | (in the ALUTs) | (in the ALUTs) |
| registers, all | 2,001 | 1,952 (168 of them in the dlines) | |
| in ALMs | 1,749 | | 1,420.8 |
| in DSP blocks | 252 (216 product, 36 operand) | | about 530 |
| in M10K output registers | 0 | | 168 |
| M10K / DSP / MLAB LABs | 9 / 3 / 6 | | 8.4 / 3.4 / 6 |

Quartus's fitter moves about 540 registers per engine from ALMs into the
blocks (map 1,952 → fit 1,421) and adds about 140 ALUTs for it (1,235 →
1,375): the synchronous clears and inversions of the operand registers become
LUTs in front of the DSP registers.

Where our LUTs went (cones: each LUT attributed to the registers it feeds,
`docs/area.md` scripts in section 7):

| cone | LUTs | why |
|---|---:|---|
| curl `e8_c` (four operands, with `first ? 0 : x` muxes) | 241 + 276 adder bits | Yosys's alumacc made a `$macc`, maccmap a carry-save tree: XOR3 and majority LUTs per bit per 3:2 layer |
| `e9_a`, `h4_d1/2`, `out_e`, `h6_*` saturation and muxes | about 300 | operand muxes and saturation in front of adders, each its own LUT |
| inverters kept as LUTs | 79 | registers stored inverted (dfflegalize allows only a sync reset to 0, so a saturation to all ones is stored inverted) whose readers are RAM data, ports, registers |

### 1.2 Rest of the design

Quartus (fit.rpt, whole minus the 32 engines): 4,925 ALMs needed, 6,452
used, 4,662 ALUTs, 12,351 registers, 75 M10K, 3 DSP, 32 memory LABs. Ours
before: glue 5,677 + 2 × 375 (the kept FIFO) = 6,427 ALMs (`--local on`).

| entity | ours (ALMs, A1, local) | Quartus needed / used |
|---|---:|---:|
| `u_core` own logic | 1,637 | 1,496 / 1,907 |
| `u_wff` | 570 | 404 / 456 |
| `u_wdf` | 292 | 162 / 220 |
| `u_hmf`, `u_ldf` (kept) | 263 each | 329 / 465, 325 / 478 |
| `u_snap` | 596 | 560 / 631 |
| `u_src` | 384 | 330 / 413 |
| `u_video` | 278 | 209 / 234 |
| `u_loader` | 222 | 141 / 259 |
| `u_host_rx` | 172 | 106 / 354 |

### 1.3 Whole design (decoded Quartus netlist against ours)

| | ours before | Quartus decoded |
|---|---:|---:|
| adder bits | 27,844 | 28,802 |
| LUTs | 29,077 + 6,131 NOT | about 19,900 for logic (38,135 decoded LUT cells, 14,532 of them route-throughs by the report) |

The arithmetic is not where the gap is: Quartus uses as many adder halves.
The gap is LUT logic around the adders, inverters, and registers that stay in
ALMs.

### 1.4 What Quartus does that we do not copy

- **Sync loads for muxed registers** (`u_wff`: 49 ALUTs in the report): a
  2:1 mux into a register becomes DATAIN (a route-through LUT) and SDATA (the
  pin path) with the LAB's SLOAD line. In ALMs this is a LUT half either way
  (the route-through), so it saves little and costs a LAB-wide control line.
- **Shared (3-input) adders**, 1,815 ALMs in the fit: Yosys has no cell for
  them; binary adders cover the same sums at one chain per operand pair.
- **Unpaired DSP blocks** (engines 27-31, 109 blocks): Quartus had spare blocks;
  pairing saves 13.
- **The 21-bit `ke` table in two memory LABs**: Quartus does the same (20 ALMs
  each).

## 2. Measures

Each measure is an exact rewrite of the netlist (or a packing option) and can
be switched off on its own (`synth/flow.sh`: `QCV_NO_BINADD`, `QCV_NO_DSPSCLR`,
`QCV_NO_TRUEPOL`, `QCV_NO_OUTREG`, `QCV_NO_ARITHFOLD`; `QCV_A1_OFF=1` sets all
five and gives the flow before A1 cell for cell, checked on the engine).
The passes are a Yosys plugin, `synth/qcv_area.cc`, which `flow.sh` builds
with `yosys-config --build` on first use into `build/yosys-plugin/` and loads
with `plugin -i`, so every script that runs `qcv_flow` (run.sh, engine.sh,
simcheck.sh, generic.sh, the test scripts) gets them. `map_ffs` and `map_luts`
of synth_intel_alm are written out in `flow.sh` (they are Yosys 0.71's own
steps) so that the register passes run between the generic `techmap` and
`dfflegalize`: there the registers are Yosys's fine-grained FF cells with
their init values, sync-reset values and enable priority (`FfData`), which
`dff_map` drops.

### 2.1 Contribution per measure (one d204602 engine, ALMs after prepack)

The final flow with one measure removed (`synth/engine.sh`, `prepack --local
on` / dense):

| | local | dense | LUTs | adder bits | registers (in ALMs) |
|---|---:|---:|---:|---:|---:|
| before A1 | 1,017 | 931 | 784 | 824 | 2,001 (1,749) |
| **final** | **889** | **795** | 392 | 958 | 1,833 (1,509) |
| without binary adders (2.2) | 971 (+82) | 861 (+66) | 612 | 824 | |
| without the adder fold (2.3) | 949 (+60) | 842 (+47) | 512 | 958 | |
| without true polarity (2.4) | 955 (+66) | 870 (+75) | 469 (77 inverters kept) | 958 | |
| without M10K output registers (2.5) | 956 (+67) | 838 (+43) | 395 | 958 | 2,001 |
| without cleared operands into DSP (2.6) | 894 (+5) | 800 (+5) | 401 | 958 | (36 operand registers in DSP instead of 108) |

The measures overlap (the fold works on the adders the binary trees create, an
inverter folds into an adder either way), so the rows do not add up to the
total.

### 2.2 Binary adders for sums of three or more variable operands (`qcv_sumtree`, `addalu.v`)

Yosys's `alumacc` merges a sum of three or more operands into a `$macc`, which
`maccmap` builds as a carry-save tree: each 3:2 layer is an XOR3 and a
majority LUT per bit. On an ALM a carry chain is one half per bit, so for four
operands a binary tree costs 3 halves per bit against 4 LUTs + 1 half. The curl
of every engine (`(hy - hy_l) - (hx - hx_d)`, 22 bits, two lanes) was 241 LUTs
of the engine's 690.

The first version mapped every `$add`/`$sub` to its own chain (`alumacc
-macc-only`). That put three 9-bit chains in series on the delay-line read
address of the core (`dl_ra_h = dl_wa - wpr - 6`, broadcast to all 32
engines) and made it the critical path of the placement estimate (−5.7 to
−10.4 ns, against −4.3 to −5.2 before). So `qcv_sumtree` marks only trees
with at least three **variable** leaf operands (the curl); sums with a
constant term keep the carry-save form (one chain). d204602: 29 trees, 66
adders.

### 2.3 Operand logic into the adders (`qcv_arith_fold`)

`MISTRAL_ALUT_ARITH` computes LUT0(A,B,C,D0) + !LUT1(A,B,C,D1) + CI; Yosys's map
uses LUT0 = A and LUT1 = ±B, so three of the five inputs are constants (its
source even has the TODO "a pass could merge pre-adder logic into this"). After
LUT mapping, a LUT or NOT whose output feeds nothing but adder inputs is
composed into each of those adders' LUT0/LUT1 and removed, when every adder
still fits its cell (each LUT at most 4 inputs, at most 5 in all, 3 shared)
**and the ALM it shares with its chain neighbour** (docs/alm.md 2.4: A and B
shared by both halves; each half has P for both LUTs, E for LUT0, F for LUT1;
the pass takes mode E only, which is conservative). Every rewrite is checked
by the pass itself by exhaustive evaluation of the new cell against the old
cell with the LUT substituted (at most 12 inputs), and prepack re-checks
every ALM (`check ... legal`). d204602: 357 LUTs into 364 adder bits (158 per
engine).

### 2.4 True-polarity registers (`qcv_ff_truepol`)

`dfflegalize` for synth_intel_alm allows a synchronous reset to 0 only; a
register reset to 1 (a saturation to the maximum) is stored inverted with an
inverter after it. When the inverter's readers are LUTs or adders, prepack
folds it; when a reader is an M10K data input, a module port, a multiplier or
another register, it stays a LUT (79 per engine). For those registers the
reset becomes logic in front of D (`FfData::unmap_srst`, Yosys's own exact
transform); the register keeps its init value, so its power-up value is
unchanged. d204602: 205 registers; per engine 77 → 1 inverter LUTs.

### 2.5 Registers into M10K output registers (`qcv_m10k_outreg`)

A `MISTRAL_M10K` whose every read data bit feeds exactly one register (or
nothing) becomes a `QCV_M10K` with `OUTREG 1` and the registers go, when:

- the registers are on the block's clock, rising edge, without resets or
  loads, all on one enable e, **without an init value** (the M10K output
  register's power-up value is not known on silicon, docs/m10k.md 7; a register
  without an RTL initial value has no defined power-up value to keep);
- e is constant 1 (no CE: the FIFOs' `r2`), or e is the block's read enable
  and its write enable (the block writes exactly when e): then `CE = e` gates
  the write, the read latch and the output register together, which is what
  the three did separately (the delay lines `dline`, Quartus's own block for
  them is the same, row `sdp-ce-outreg` of docs/m10k.md 4.3);
- the encoder has the row: SDP below 40 bits with or without CE, SDP at 40
  bits without CE, ROM without CE and read enable.

Done in synthesis rather than prepack, so that the netlist every stage reads,
simulates and encodes is the one with the block's register: no new pack key,
and `simcheck` simulates exactly what is encoded. Read-during-write is
unchanged (the output register follows the read latch). The write enable is
taken from the inverter's input where Yosys drove `A1EN` through one
(`WE_INV 0`, as Quartus encodes it), so that inverter disappears too.
d204602: 76 blocks (9 per engine, all with CE; 67 in the glue: the FIFOs),
2,101 registers. Not converted: the 7 dual-clock `ram_dc` blocks (no encoder
row for an output register there).

### 2.6 Cleared multiplier operands into the DSP block (`qcv_dsp_sclr`)

A DSP input register has no synchronous clear (docs/dsp.md 5). For an operand
whose every bit comes from a register that feeds only multiplier operands (one
clock, one enable, no asynchronous controls), the registers' synchronous
resets become logic in front of D; prepack then absorbs them. Done in
synthesis, as docs/dsp.md asked: the AND/OR goes into the LUT that computes D.

Measured: where D comes straight from a RAM or a register (`h5_k`, `e9_k` =
`active ? table : 0`, read from the MLAB), the clear is a new 2-input LUT per
bit, which costs more ALM space than the register it frees: rewriting all ten
cleared operands of an engine cost 16-19 ALMs. So the pass takes only operands
whose registers' D comes from logic (`h5_a`, `h5_b`: saturations): 4 of 10
operands, 72 registers; prepack absorbs 108 operand registers per engine
(36 before). `QCV_DSPSCLR_ANY_D=1` rewrites all (for measurement).

### 2.7 Kept modules packed dense (`prepack --module-local`, `build --prepack-module-local`)

`--local on` (K3b, docs/placer.md 9) stops dense packing from gluing engines
together; inside one kept module (D1) that cannot happen, since each instance
is its own unit. `PrepackOptions::module_local` packs kept modules with their
own locality; `build` now packs them dense (`--prepack-module-local off`, the
default) and the glue local. Per engine 889 → 795 ALMs.

### 2.8 Not done, and why

- **Memory LABs** (64 of the 195 hold one bit: the 21st bit of each `ke`
  table). Decided by cost: a 32 x 1 memory in registers is 32 registers with
  32 distinct write enables (at most 3 per LAB) plus a 32:1 read mux, about 25
  ALMs or more, against one memory LAB (10 ALM sites); an M10K with spare width
  does not exist at that address (the engine's M10Ks are the delay lines, on
  other addresses), and a spare M10K per table would need a synchronous read,
  which the RTL's asynchronous `lut_ram` (address from an engine port) does not
  allow without changing the timing of `mat_bank`. Quartus spends two LABs on
  each `ke` table as well. Packing the two lanes' 21st bits into one LAB needs
  per-ALM read addresses in a memory LAB, physically possible but unverified
  (docs/mlab.md 8); it would save 32 LABs.
- **Source/probe sync loads** (150 LUTs against Quartus's 26, docs/jtag.md):
  about 60 ALMs for the whole design; a 2:1 mux into a register needs a
  route-through LUT on the DATAIN side anyway, so in ALMs it saves less than the
  LUT count suggests. Left.
- **LUT costs in ABC** (`QCV_ABC_LUTS`, written out with `map_luts`): three
  cost vectors that make 6-input LUTs dearer all gave more ALMs than the stock
  `-maxlut 6` (engine 986-1,003 against 973 at the time); the stock setting
  stays.
- **Duplicated logic**: D1's hierarchical netlist has no logic shared across
  engines; the broadcast address and stall nets are a placement/timing matter
  (D2), not area.


## 3. Reproduce

- One engine, with and without a measure: `nix develop -c synth/engine.sh
  <tree>/hw/fdtd2d <out>` (`QCV_NO_*=1` or `QCV_A1_OFF=1` in the environment),
  then `qcvfitter prepack <out>/engine.json -o e.pack --local on|off`.
- Whole design: `QCV_HIER=1 synth/run.sh <tree>/hw/fdtd2d <out>`, then
  `qcvfitter prepack <out>/fdtd2d.json --qsf <tree>/hw/fdtd2d/fdtd2d.qsf -o
  p.pack --local on --module-local off` (the build's options).
- Formal: `synth/equiv_a1.sh <out> fdtd_engine <tree>/gen/fdtd_pkg.sv
  <tree>/rtl/{ram_tdp,fifo,fdtd_engine}.sv` (about a minute).
- Tests: `ctest -R a1_` (`a1_e2e` about 5 minutes, `a1_equiv` 30 s).
- Before/after of any commit: `QCV_A1_OFF=1` gives the flow before A1 cell for
  cell (checked on the engine: same cells, same parameters).

## 4. Shared files changed

| file | change |
|---|---|
| `synth/flow.sh` | plugin load (`qcv_plugin`), `qcv_sumtree` + `addalu.v` before `alumacc`, `map_ffs` and `map_luts` written out with the passes, `QCV_A1_OFF`, `QCV_ABC_LUTS` |
| `src/prepack/prepack.h`, `src/prepack/modpack.cc` | `PrepackOptions::module_local` (default -1: as `local`, so output unchanged unless set) |
| `src/cmd/prepack.cc` | `--module-local on|off`, recorded in the pack's `meta options` |
| `src/cmd/build.cc` | `--prepack-module-local on|off`, default off (kept modules dense), in the build report; not passed to the `--tiles` path, which has its own `--tile-module-local` |
| `docs/dsp.md` | open question 2 points here |

New: `synth/qcv_area.cc`, `synth/addalu.v`, `synth/equiv_a1.sh`,
`tests/a1.cmake`, `tests/a1/e2e_a1.sh`, `tests/designs/a1_area/`,
`docs/area.md`.

The other F2a/F2c/INT end-to-end tests synthesize with `flow.sh`, so they now
run the A1 passes too (`f2a_blk_ram` and `f2a_blk_mul` exercise the M10K and
DSP rewrites at pin level).

## 5. Open

- **Memory LABs**: per-ALM read addresses in one memory LAB would let the two
  lanes' one-bit `ke` LABs share one (32 LABs); needs a board check (mlab.md 8).
- **`ram_dc` output registers**: no encoder row for a two-clock block with an
  output register and no CE (7 blocks, 256 registers in the glue).
- **Packing density in the glue**: local 5,629 against dense 4,917 ALMs; the
  glue is where engines would be glued together, so it stays local. A
  locality rule that knows module boundaries (glue next to its own engine port)
  could take part of the difference.
- **Timing of dense modules**: the placement estimate costs about 0.7 ns of
  mean slack against all-local packing (inside the seed spread); the router and
  real timing (Q1) will say whether `--prepack-module-local on` should come back.
- **Source/probe** sync loads (about 60 ALMs), see 2.8.

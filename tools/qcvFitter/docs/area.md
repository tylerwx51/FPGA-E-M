# A1: area of the mapped and packed design

Work package A1 makes the netlist qcvFitter fits smaller, with function
proven, for d204602 first and without making the other nine fdtd2d commits
worse. Code: `synth/qcv_area.cc` (a Yosys plugin, built on first use by
`synth/flow.sh`), `synth/addalu.v`, `synth/flow.sh`, `synth/equiv_a1.sh`,
`src/prepack/` (`module_local`). Tests: `tests/a1/`, `tests/designs/a1_area`,
`tests/a1.cmake`.

RESULTS_PLACEHOLDER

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

MEASURES_PLACEHOLDER

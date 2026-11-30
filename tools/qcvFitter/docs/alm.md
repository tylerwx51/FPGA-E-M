# ALM and LAB legality, and prepack (K2)

The placement unit is the ALM (PLAN section 4). Prepack forms ALMs and rigid
objects (carry chains, MLAB groups, blocks); LAB rules are a legality check
that the placer applies when it moves ALMs. Code: `src/alm/` (model),
`src/prepack/` (packer), `src/cmd/prepack.cc` (command).

## 1. API

| Call | What | Cost |
|---|---|---|
| `alm::check_alm(AlmReq, AlmResult&)` | does this ALM work; chosen half modes, pin assignment, xSLOAD_EN/xSCLR_DIS, and the `AlmSummary` the LAB needs | a few µs (search over ≤ 8 pins) |
| `alm::LabState::add/remove/try_add/legal` | incremental LAB state: refcounted distinct control signals and input nets | 0.10 µs per add/remove (`test_alm`, 200k random operations) |
| `alm::control_feasible(...)` | the LAB control-line solver; `LabState` calls it only when the set of distinct control signals changes | ≤ 96 assignments |
| `alm::chain_head_ok(i)` | carry chain may start at ALM index i | O(1) |
| `alm::load_pack_reqs(netlist, pack)` | every ALM of a `.pack` as `AlmReq` + `AlmSummary` (what the placer needs) | 0.26 s for 52k ALMs |
| `alm::validate_rbf(path)` | decode a Quartus bitstream with qfit and check every ALM and LAB | 1.8 s (calib), 3.5 s (fdtd2d) |

Nets are integers. An `AlmReq` lists each half's function as the set of nets
it depends on (its support), so input permutation is free: the assembler
permutes masks to the pins the model (or the router) chose.

## 2. ALM rules

Sources: **[M]** Mistral docs (`docs/lab-cell`, `lab-common`, `lab-modes`,
`gendoc/lab-dmux.rst`, `lab-dp2r.rst`); **[Q]** qfit's decoder
`tools/qfit/src/decode.cc`, calibrated against Quartus with zero register
errors; **[Y]** Yosys `intel_alm/common/alm_sim.v`, `dff_sim.v`;
**[V]** validated on the Quartus bitstreams (section 4).

Pins: A B C D E0 F0 E1 F1. A and B are shared by both halves; C is the top
half's private pin, D the bottom's; E0/F0 belong to the top, E1/F1 to the
bottom [M lab-cell]. Each half holds two 4-LUTs u, v over (A, B, own C/D, TA);
its output picks a pair with TS and u or v with its own F [Q].

1. **Half modes** [M lab-modes, Q]: E (TA = own E: a 5-LUT over A, B, P, E,
   F), FB (TA = register feedback), PE (TA = other half's private pin, TS =
   own E; both halves PE = 6-LUT over A B C D E F), PFB.
2. **One 6-LUT** uses the whole ALM's 64-bit mask: inputs A B C D E0 F0;
   no second function [M]. Its output is on the top half; the bottom can
   carry the same function only with E1 = E0 and F1 = F0.
3. **Two LUTs** (E/E): each ≤ 5 inputs, each on {A, B, own P, own E, own F};
   shared inputs must sit on A/B. Exact condition, with S_t, S_b the input
   sets and k = |S_t ∩ S_b|: |S_t| ≤ 5, |S_b| ≤ 5, k ≤ 2 and
   k + max(0, |S_t| − k − 3) + max(0, |S_b| − k − 3) ≤ 2.
   So 5+3 and 4+4 independent fit, 5+5 needs 2 shared, 5+4 needs 1 shared,
   6+anything does not fit [M, `test_alm`]. The model solves this as pin
   assignment, together with the register pins below.
4. **Adders** [Y, Q]: `MISTRAL_ALUT_ARITH` sum = LUT0(A,B,C,D0) + !LUT1(A,B,C,D1)
   + CI. In hardware LUT0 reads (A, B, P, TA) and LUT1 reads (A, B, P, F);
   TA is own E (mode E) or the other half's P (mode PE); the checker tries
   both. ARITH_SEL is per ALM: no LUT half next to an adder half [M]. Two
   adder bits per ALM, carry top → bottom → next ALM. Shared arithmetic
   (Quartus's 3-input adders, SHARE): LUT1 is the share-out LUT, read with TA
   [Q]; prepack does not generate it (Yosys has no such cell).
5. **Registers**: two per half, t.ff0 t.ff1 b.ff0 b.ff1 (qfit FF T0 T1 B0 B1).
   - D is the half's LUT/adder output, or the half's **E/F pin path**: top
     E0 or F1, bottom E1 or F0, one choice (xEF_SEL) per half, so both
     pin-fed registers of a half (and an SDATA) share one net [M, Q]. A pin
     already used as a LUT input can carry the register data too (free); a
     free pin costs one ALM input. A constant on the pin path is an unrouted
     pin (reads 1 in qfit's convention).
   - xPKREG(1−f) selects the pin for register f [Q, `pk_swap`].
   - **Clock lines**: TCLK_SEL clocks t.ff0 and b.ff1, BCLK_SEL t.ff1 and
     b.ff0 [Q `clk_half=1`; M names them "top and bottom" and "middle" FFs].
     Each pair needs one clock and one enable.
   - **Async clear**: xCLR_SEL per half, ACLR0 or ACLR1 [M]. "No clear" also
     takes a line value.
   - **Sync clear/load** [Q `sclr_mode=3`, `sload_mode=0`]: per half,
     xSCLR_DIS and xSLOAD_EN. A register is cleared when !xSCLR_DIS and
     (xSLOAD_EN or it is pin-fed); a LUT-fed register loads the pin data when
     xSLOAD_EN and the LAB's SLOAD line is active. So a LUT-fed register with a
     sync clear needs xSLOAD_EN, which forbids a sync load anywhere in its LAB
     (`SLOAD_MUST_NONE`); a pin-fed register without clear cannot share a half
     whose clear is on.
   - **Outputs**: per half FFx0 (reg0 or LUT, general routing), FFx1 (reg1 or
     LUT, general), FFx1L (reg1 or LUT, LAB-local) [M lab-dp2r]. Two registers
     plus a LUT output that leaves the LAB do not fit; a LAB-local LUT output
     does.
6. **Inverters**: LUT inputs and outputs fold into the mask; control
   signals have programmable inversion on the LAB lines (CLKk_INV, EN_NINV,
   ACLRk_INV, SCLR_INV, SLOAD_INV) [M lab-common]. The register's pin path
   has no inverter [Q `pin_d_inv=false`].
7. **MLAB memory** (B2, [mlab.md](mlab.md) section 5): both halves in RAM
   mode, one read address per ALM (A B C D F0), write data on E0/E1; only
   t.ff0 / b.ff1 may hold a register: the half's read register on the write
   clock, without enable, clears or load (t.ff1 / b.ff0 hold the write
   data). An MLAB half's `HalfReq` carries `in0` = read address, `in1` =
   write data, write address, enable, clock.

## 3. LAB rules

1. ≤ 10 ALMs [M].
2. **Control lines** [M lab-common, Q], solved by `control_feasible`:
   - two clock sources CLKA (CLKIN0 or DATAIN0), CLKB (CLKIN1 or DATAIN1):
     ≤ 2 distinct clock nets; a clock on the global network uses CLKIN, a
     clock from logic a DATAIN line;
   - three clock lines CLK0..2, each CLKA or CLKB with its own inversion and
     enable EN0..2 on DATAIN2, DATAIN3, DATAIN0 (or none): ≤ 3 distinct
     (clock, polarity, enable) pairs;
   - two async clears ACLR0 (global ACLR0 or DATAIN3), ACLR1 (global ACLR1 or
     DATAIN2), with inversion: ≤ 2 distinct values, "none" counts as one;
   - one sync clear (DATAIN3 or DATAIN1), one sync load (DATAIN2 or DATAIN1);
   - each DATAIN line carries one net (shared by consumers of the same net).
3. **Inputs** [Mistral routing graph, measured]: every LAB/MLAB tile has 46
   TD nodes; ALM input GOUTs select from TDs (21 to 25 of the 46 per pin)
   and 20 LD nodes (the LAB's own FFx1L outputs). The model counts distinct
   input nets not driven inside the LAB (ALM pins plus data-routed control
   nets) and allows ≤ 46. Which TD reaches which pin is the router's problem.
4. **Carry chains**: ALMs consecutive, ALM 9 of LAB (x, y) → ALM 0 of LAB
   (x, y−1). The carry into ALM 0 and ALM 5 can be cut to constant 0
   (TTO_DIS / BTO_DIS clear) [M, Q]; a chain with CI = 0 starts at ALM 0 or
   5 (`chain_head_ok`). Unrelated ALMs may share the LAB.
5. **MLAB**: memory ALMs only in MLAB tiles; a memory LAB holds one memory
   group and nothing else: all ten ALMs of a memory LAB are in RAM mode
   (Quartus's 224 memory LABs [V], B2). Its cells share write address,
   enable and clock; the write port uses clock line 0 with its enable on
   DATAIN.2 and F1 of ALMs 1, 2, 3, 6, 7 ([mlab.md](mlab.md)).

## 4. Validation against Quartus

`qcvfitter prepack --validate-rbf <rbf>` (ctest `alm_quartus_*`) decodes
the bitstream with qfit, turns every used ALM into an `AlmReq` (supports by
exhaustive evaluation of its LUT structure in its decoded mode; each register
with its logical clock, enable, clears and load under qfit's calibrated
semantics; D from the pin path or the LUT) and checks it with the model's
own search, not the decoded pin assignment; then every LAB.

| Design | ALMs used / accepted | LABs used / accepted | adder ALMs (shared) | MLAB memory ALMs | pin-fed registers |
|---|---|---|---|---|---|
| calib1 | 2190 / 2190 | 308 / 308 | 749 (144) | 0 | 43 of 2294 |
| calib_logic | 370 / 370 | 54 / 54 | 0 | 0 | 16 of 405 |
| calib_arith | 2319 / 2319 | 308 / 308 | 1165 (271) | 0 | 96 of 2749 |
| fdtd2d (`qfit-base/base.rbf`) | 38694 / 38694 | 4101 / 4101 | 14667 (1815) | 1632 (224 LABs) | 27085 of 58366 |

**Tightness** (maximum in one LAB, fdtd2d, Quartus / model limit): ALMs
10/10, clock nets 2/2, clock lines 3/3, enables 3/3, async clears 2/2,
DATAIN lines 4/4, external inputs 42/46 (4 LABs above 40; 544 at 35-39).
1441 LABs use a sync clear, 325 a sync load. Every limit except the input
count is reached exactly, so none of them is looser than Quartus needs; the
input limit is 4 above Quartus's maximum (Quartus reports 291 ALMs lost to
"LAB input limits", so it does run into a limit near there).

**Carry chain heads**: of 1319 in fdtd2d, 1124 start at ALM 0/5 with the
carry cut, 96 start at ALM 4 with a top half that generates the carry
(f0 = !f2 for every input: cout independent of cin), 40 get a constant
through empty ALMs. **59 (gap)** take their carry-in from the adder of the
preceding logic ALM (ARITH_SEL = lut, cout = maj(cin, f0, !f2)), a Quartus
trick for chains with a logic carry-in. The model does not generate it;
Yosys chains always start with CI = 0. The calibration designs have none.

**Gaps that are relaxations, not rejections**: modes PE/E and FB are checked
by pin sets (which pins each output may read), not by whether the 64-bit
mask can hold both functions; this matters only for decoded ALMs, since
prepack generates E/E, 6-LUT and adder ALMs only. The 20-LD local-line
limit and per-pin TD reach are not modelled.

## 5. Prepack

```
qcvfitter prepack <netlist.json> [--qsf f] -o <out.pack> [--density high|low]
          [--chain-spare fill|open] [--no-route-through] [--fit-rpt f] [--top T]
```

Steps, in netlist cell order (deterministic, no hash-order dependence); every
ALM is checked with `check_alm` before it is accepted:

1. **Inverters**: a `MISTRAL_NOT` whose sinks are all LUT inputs, adder inputs
   or FF control pins is folded into them (mask variable flipped, control
   polarity flipped). One that feeds only one register's D from a LUT whose
   only sink it is folds into that LUT (mask inverted, `x.tout`). Otherwise it
   stays a 1-input LUT (to registers' D, M10K/DSP data, ports). Constant LUT
   inputs are cofactored away, duplicate inputs merged, irrelevant ones
   dropped.
2. **Carry chains**: from each CI = 0 head along CO → CI; two bits per ALM;
   registers fed by a sum join its half. A CO feeding anything but the next
   CI, or a non-zero CI, is an error (not seen in Yosys output).
3. **LUTs** with the registers fed by their output (up to two per half);
   6-input LUTs take a whole ALM.
4. **Pairs**: candidates share an input or connect directly (nets with fanout
   ≤ 64); best score (2 × shared inputs + connection) that is legal. With
   `--density high`, leftovers pair with any legal neighbour in netlist order.
5. **Lone registers** (D from a register, port, RAM, ...) go into free slots
   via the pin path: an ALM that already has D on a pin, the ALM driving D,
   then (`high`) an ALM with the same control set, then an ALM without
   registers. `--chain-spare open` keeps them out of adder ALMs.
6. The rest go into **register-only ALMs** grouped by control set: per half
   one register through a route-through LUT and one through the pin path, 4
   per ALM (`--no-route-through`: pin path only, unless D is the constant 0).
7. MLAB groups and blocks (section 6).

### Pack keys (additions to formats.md section 3)

- `t.mask` / `t.in` are always written for a half with a LUT, adder or
  route-through: LUT mask over the listed inputs only (support), LSB = input
  value 0; `lut6`: 64-bit mask and six inputs; adder: LUT0 in bits 0-15, LUT1
  in bits 16-31, inputs A, B, C, D0, D1 with `-` for constants.
- A half with `t.mask`/`t.in` and no cell is a **route-through LUT**.
- `x.reg=XXXX`: per slot t.ff0 t.ff1 b.ff0 b.ff1, `L` = D from the half's
  LUT/adder, `P` = from the E/F pin path, `-` empty. (formats.md open
  question 4.)
- `x.tout` / `x.bout`: the net the half drives when it is not the cell's own
  output (inverter folded on the output side).
- `absorbed=`: folded NOTs. A pin driven by a folded NOT reads the NOT's
  input inverted (control pins: inverted LAB line polarity), except a NOT
  whose output is some half's `x.tout`/`x.bout`, which stays a real net.
- `meta options density=...,chain-spare=...,route-through=...`.

## 6. Assumptions for MLAB, M10K, DSP, I/O (B1-B3 refine)

- **MLAB** (B2, [mlab.md](mlab.md) section 5): `MISTRAL_MLAB` cells (32×1)
  grouped by write address, read address, write enable and clock; 20 per
  LAB (one per ALM half, `t.mlab` / `b.mlab`), one `lab mlab` line per group
  of ≤ 10 ALMs. A register on a cell's read data, on the write clock,
  without enable, clears or load, goes into the cell's ALM (`t.ff0` /
  `b.ff1`); other registers on MLAB outputs are packed elsewhere.
- **M10K**: one `block <cell> M10K ram=<cell>` per cell.
- **DSP**: `MUL18X18`/`MUL9X9` paired two per `DSP` block (`m0`, `m1`) in
  netlist order, `MUL27X27` alone (`m27`). Whether two multipliers can share a
  block (clocks, operand sharing) is B3's.
- **I/O**: `MISTRAL_IB/OB/IO` → `GPIO pad=`; `FAST_*_REGISTER` assignments in
  the `.qsf` are reported, not packed. `MISTRAL_CLKBUF` → `CMUXHG buf=`
  (formats.md open question 5). `altera_pll` → `FPLL pll=`, `soc_system` →
  `HPS_CLOCKS_RESETS hps=`, `sld_virtual_jtag` / `altsource_probe` → `JTAG
  vjtag=` / `probe=`; anything else → `BNONE bb=<cell>`.

## 7. Results

`nix develop -c tools/qcvFitter/build.sh` runs `alm`, `prepack` (folds
netlist, `small.json` in four option sets), `prepack_<design>` (synthesize,
pack twice and `cmp`, then validate, cell accounting, ALM legality, and the
functional check of 9,156 halves by 377,010 exhaustive evaluations) and
`alm_quartus_*`.

| Design | ALMs (ours) | Quartus used / needed | ours vs needed | LABs est. / Quartus |
|---|---|---|---|---|
| calib1 | 2019 | 1968 / 1944 | +3.9% | 202 / 308 |
| calib_logic | 270 | 311 / 295 | −8.5% | 27 / 55 |
| calib_arith | 2565 | 2185 / 2114 | +21.3% (explained below) | 257 / 309 |

**calib_arith**: the gap is the netlist. Yosys has 2,796 adder bits; Quartus
has 1,165 adder ALMs (2,330 halves, 271 of them shared 3-input adders), so
the adders alone cost us 1,452 − 1,165 = +287 ALMs. Yosys also implements
the power-up value of 379 registers fed by adders as NOT + register + NOT;
the NOT after an adder cannot fold (inverting one sum bit would invert its
carry), so 450 inverter LUTs remain (up to 225 ALMs). Without the adders our
other ALMs are 1,113 against Quartus's 1,020 to 1,154 (report vs decode).
Packing density: 1.91 LUT/adder halves per ALM (4,894 / 2,565) against
Quartus's 1.77 (3,859 / 2,185).

**calib_logic** is denser than Quartus's "used" because Quartus spreads
logic (its own estimate recovers 16 ALMs by dense packing).

**fdtd2d** (294 MB netlist, `/tmp/qcv/syn2`): read 0.85 s, prepack 2.96 s,
check 0.26 s, total 4.4 s, 618 MiB. 51,799 ALMs: 15,925 LUT pairs, 435
single, 2,793 6-LUTs, 28,407 adder ALMs in 2,144 chains (1,621 of 9-16 ALMs,
388 of 17-32), 2,953 register-only, 1,286 MLAB memory ALMs in 195 LABs;
82,376 registers: 22,785 with their LUT/adder, 50,904 via the pin path in
logic ALMs, 8,687 in register-only ALMs; 6,065 inverters: 1,260 folded, 4,805
kept (mostly to M10K data and multiplier inputs). Quartus: 37,564 ALMs used,
31,899 needed. The difference is G1's: this netlist has 55,478 adder bits
(27,739 ALMs before any logic) where Quartus's whole fit uses 14,667 adder
ALMs. `--density low`: 66,278 ALMs; `--chain-spare open`: 60,509;
`--no-route-through`: 53,187.

## 8. Open questions

For the placer (K3):
- Chain heads at ALM 0/5 only. E4 could add carry-generator heads (as
  Quartus's 96): prepack would need to emit an injector half.
- `SLOAD_MUST_NONE` ALMs (LUT-fed registers with a sync clear) exclude any
  sync load from their LAB; Yosys emits no sync loads, so it is moot today.
- A global flag on clock/aclr nets is decided from the driver (port, CLKBUF,
  black box). Clock promotion is K4's; a demoted clock costs a DATAIN line.

For the assembler (K6):
- Mode, pin assignment and xSLOAD_EN/xSCLR_DIS per half come from
  `check_alm` (`AlmResult`); the router may permute LUT inputs further.
- Route-through halves and `x.reg` need encoding; a constant-1 pin-path
  register uses an unrouted E/F pin (qfit's convention, not calibrated by a
  design that uses it).
- MLAB pin semantics: B2 ([mlab.md](mlab.md)); DSP pairing and the CLKBUF site are B3/K4.

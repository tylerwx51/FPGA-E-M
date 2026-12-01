# B3: DSP blocks

The Cyclone V variable-precision DSP block in qcvFitter: how its settings
and pins encode Yosys's `MISTRAL_MUL18X18` / `MISTRAL_MUL27X27` (and
`MISTRAL_MUL9X9`) with input and output registers, how `unfit` decodes it,
how `asm` encodes it, and how `prepack` pairs multipliers and absorbs
registers. Code: `src/blocks/dsp/`. Tests: `tests/test_dsp.cc`,
`tests/b3.cmake`, `tests/b3/`.

## 1. Results (29 Nov)

| Check | Result |
|---|---|
| Round trip `asm(unfit(base.rbf))` (`dsp_roundtrip_fdtd2d`) | bit-identical in every class (a 0 b 0 c 0 d 0 e 0); **112 of 112 DSP blocks decoded into cells, 0 opaque, 0 DSP entries in the side file, 0 DSP hints** |
| Decode against `fdtd2d.fit.rpt` (`dsp_quartus`) | 112 of 112 blocks agree on mode, location, sign column, AX/AY/BX/BY input registers, output register; multipliers 192 signed + 3 mixed (report: 192 + 3) |
| Structure over the 32 engines (`dsp_quartus`) | one structure for all 32 engines (6 multipliers each, as an unordered set); in every engine exactly two pairs share one operand (h5_k of h6_pa/h6_pb, lanes 0 and 1), on Y in all 32; 192 of 192 engine multipliers have 18 distinct X nets, 18 distinct Y nets, Y[18] = Y[17], product bits 0-35 routed |
| RTL constants (`dsp_quartus`) | fdtd_srcgen's three multiplies: zero-extension bits, sign-extension bits and used product ranges exactly where the RTL puts them (section 6) |
| Open flow (`dsp_openflow`) | d204602's netlist (193 MUL18X18, 2 MUL27X27) -> 99 blocks; each encoded at a DSP site and decoded again: 99 of 99 give the same multipliers, signedness, operand and product nets, registers and clocks back |
| Simulation (`dsp_sim`) | `tests/b3/regmul/regmul.v` through Yosys, prepack (181 registers and 18 inverters absorbed), encode, decode, simulated with Yosys's cell models against the RTL: 3000 cycles, 17,993 comparisons, 0 differing. `dsp_sim_fault` flips one operand inverter after encoding and must (and does) see differences |
| drc | `asm` of the unfit files: 0 configuration findings (was 6: the "HPS" wires of docs/asm.md section 1 are the RESULT outputs of the two top DSP blocks, section 2.3) |
| Register absorption on d204602 | 6,980 product registers, 1,263 operand registers, 2,176 inverters into DSP blocks: prepack 36,468 -> 34,156 ALMs (-6.3%) |

Times: `test_dsp quartus` 4.3 s, `openflow` 4.5 s, prepack of d204602 5.0 s
(peak RSS 399 MiB).

## 2. The block

### 2.1 Site, rows, ports (formats.md open question 2)

- **Site:** `DSP.x.y.0`, y the lower of its two rows, the position Mistral's
  `dsp_get_pos()` lists. The block also covers row y+1, which is not a site.
  112 sites on the 5CSEBA6 (x = 20, 32: y 2..30 even and 33..79 odd;
  x = 54, 86: y 2..30 even, 33, 35).
- **Ports** are named at the block's own (x, y) even when they sit on row
  y+1: `DSP.x.y.<b>:DATAIN.<i>` for data input block b (0-11), bit i (0-8);
  every other port is block-wide (bindex -1): `CLKIN.0-5`, `ENABLE.0-2`,
  `ACLR.0-3`, `RESULT.0-73`, `NEGATE`, `LOADCONST`, `ACCUMULATE`, `SUB`.
  Rows: DATAIN.0-5, ENABLE.0-2, CLKIN.3-5 and RESULT 0-17, 36-54 are on row
  y+1; DATAIN.6-11, CLKIN.0-2, ACLR and RESULT 18-35, 55-73 on row y. The
  round trip writes and reads pin lines in this form.
- **Inputs read 1 when unrouted** (Mistral's note for data bits; also true of
  ENABLE: the two top blocks have no enable routed and no force bit, and the
  design works). Each data bit has an inverter, `DATA_INV`; that is how
  constants 0 are made. There are no routing inverters on DSP inputs.

### 2.2 Multiplier slots and operand bits

Two modes occur in the reference: "two independent 18x18" (`MODE` = M18X19,
Mistral's default) and "independent 27x27" (`MODE` = M27X27).

| Mode | Slot | X (cell A) bits 0.. | Y (cell B) bits 0.. | Product bit k on |
|---|---|---|---|---|
| two | m0 (Quartus "A") | DATAIN.0, DATAIN.1 (18) | DATAIN.2, DATAIN.3, then Y[18] = DATAIN.5.8 (19) | RESULT k, k = 0..36 |
| two | m1 (Quartus "B") | DATAIN.6, DATAIN.7 | DATAIN.8, DATAIN.9, Y[18] = DATAIN.11.8 | RESULT 37 + k |
| 27x27 | m27 | DATAIN.0, 6, 7 (27) | DATAIN.2, 8, 9 (27) | RESULT k, k = 0..53 |

Within a block, bit i of DATAIN.b is operand bit 9*(position of b) + i.
Y is 19 bits in the two-multiplier mode ("18x19"): Quartus routes the Y[17]
net to Y[18] for a signed Y, and leaves it at constant 0 for an unsigned one.
A `MISTRAL_MUL18X18`'s 36-bit product is RESULT 0-35 / 37-72; RESULT 36 and
73 (bit 36 of the 18x19 product) are never used by Quartus here, and a block
that used them would stay opaque.

**Mistral's letters are swapped.** Its data-input table calls DATAIN.0-5
multiplier A, but the muxes that configure that multiplier are the `B*` ones
(`BX_SIGNED`, `BY_SIGNED`, `INREG_CTRL_BX/BY/BZ`, `CLK_BX17_SEL`,
`CLK_BYZ17_SEL`), and DATAIN.6-11 are configured by the `A*` muxes. Evidence:
the 26 blocks with one multiplier (Quartus: AX/AY registers on, B unused)
have data on DATAIN.0-3 and only `B*` signed/register bits set, with
`CLK_AX17_SEL` = `CLK_AYZ17_SEL` = 2 for the idle side; srcgen's p10 has its
unsigned operand {0, ramp} on DATAIN.0-1 with `BX_SIGNED` clear and its signed
sine on DATAIN.2-3 with `BY_SIGNED` set. In 27x27 mode both letters are set
together (X signed: `AX_SIGNED` and `BX_SIGNED`).

### 2.3 Mistral's gap: the two top blocks

Mistral's DSP columns at x = 20 and 32 span rows 33..79, so the block at
y = 79 has its upper row (y = 80) outside the span: `rnode_to_pnode` returns
no port for its GOUT/GIN nodes (DATAIN.0-5, ENABLE, CLKIN.3-5, RESULT 0-17 and
36-54), while `pnode_to_rnode` works. Before B3, unfit therefore saw srcgen's
p10 block with no data inputs at all, and drc reported its RESULT bits as
inputs "reached from GIN.20.80.15, which no block output drives".
`dsp::rnode_to_pnode` is Mistral's function plus a table of the ports whose
node does not map back (built once per model from `pnode_to_rnode`); unfit,
drc and `Device::block_ports` use it (hooks, section 7). Both top blocks now
list 207 ports, like the others.

## 3. Settings: understood, copied, unknown

All 60 DSP muxes of Mistral's table are read (DATA_INV per bit: 181 values
per block). The decoder rebuilds the block's settings from the configuration
it decoded (`encode_config`) and compares every value; a difference in a
setting the model fixes keeps the block opaque, a difference in a free setting
becomes a hint (`x.h.<MUX>[.<i>]=<v>` on the pack block). In fdtd2d no hint
is needed.

| Status | Settings | Meaning |
|---|---|---|
| **understood** | `MODE` | M18X19: two multipliers; M27X27: one 27x27 (the others: opaque) |
| | `AX/AY/BX/BY_SIGNED` | X / Y signed per slot (letters swapped, 2.2); 27x27: A and B letters together |
| | `INREG_CTRL_AX/AY/BX/BY` | X / Y input register of a slot (27x27: both letters) |
| | `OREG_CTRL` | output register, one for the block |
| | `CLK_AX17_SEL`, `CLK_AYZ17_SEL`, `CLK_BX17_SEL`, `CLK_BYZ17_SEL`, `CLK_OPREG_SEL` | clock slot (0-2) of the X, Y and output registers; free when that register is bypassed (canonical 2, 0 for the output) |
| | `CLK0/1/2_SEL` | clock k from `CLKIN.k` (global) or `CLKIN.k+3` (general routing); unused slots: Quartus selects k+3 for k = 1, 2 |
| | `DATA_INV` | per-bit inverter: routed bit = net xor inv; unrouted = 1 xor inv |
| **understood from Mistral's names, never non-default in the samples** | `CLKk_INV`, `ENABLEk_INV`, `ENABLEk_FORCE` | clock / enable inversion, enable forced on; decoded as a `MISTRAL_NOT` on the clock or enable, or ENA = 1 |
| **fixed values copied from Quartus** | `ACC_INV`, `DEC_INV`, `PRELOAD_INV`, `SUB_INV` = 1 | the dynamic-control inputs (accumulate, negate, load constant, subtract) are unrouted (read 1) and inverted to 0 |
| | `ACLR0_SEL` = 2, `ACLR1_SEL` = 3 | asynchronous clears from unrouted general-routing inputs: no clear |
| | `CLK_DYN_CTRL_SEL` = 2 | clock of the dynamic-control registers (unused) |
| | `INREG_CTRL_AZ/BZ` | follow the slot's Y register (Quartus's choice; free, the pre-adder is off) |
| **unknown: must be Mistral's default** | `SYSTOLIC_REG_EN`, `COEF_INPUT_EN`, `DOUBLE_ACC_EN`, `CASCADE_EN`, `DELAY_CASCADE_AY/BY_EN`, `CHAIN_OUTPUT_EN`, `COEF_A/B` (coefficient RAM), `LOAD_VALUE`, `IDIREG_*`, `CASCADE_1ST_EN`, `PREADDER_EN/SUB`, `DFT_*`, `ACLR0/1_INV`, `PARTIAL_RECONFIG_EN` | never non-default in the 112 blocks; a block that sets one stays opaque |

Free settings (hints possible): the signs, registers and clock selects of an
unused slot, the clock selects of bypassed registers, the settings of unused
clock slots, `INREG_CTRL_xZ`, and `DATA_INV` of pins that are no operand bit
of a used slot (canonically 1, i.e. constant 0).

Not known and not needed for fdtd2d: modes M9X9 (three 9x9), M18X19_COMBINED
(sum of two), M18X18P36 (18x18 plus 36); pre-adder, accumulator, cascade,
coefficients; the polarity of the asynchronous clears and which registers each
one clears; the registers' power-up value (taken as 0, as for ALM registers);
whether `DATA_INV` acts before or after the input register.

## 4. Cells, pack blocks, unfit and asm

**Netlist.** A decoded block is ordinary Yosys cells, so the decoded design
simulates with Yosys's models:

- one `MISTRAL_MUL18X18` per used slot (two mode) or one `MISTRAL_MUL27X27`,
  named `DSP_<x>_<y>.m0|m1|m27`, with `A_SIGNED`/`B_SIGNED` written out
  (Yosys's default is 1); A = X, B = Y;
- one `MISTRAL_FF` per input register bit with a distinct source (sign
  extension shares one) and per routed product bit when the output register
  is on: D = the block input (or the product), CLK/ENA from the slot,
  ACLR = 1, SCLR = SLOAD = SDATA = 0. A register on a constant-0 bit is left
  out (it stays 0); one on a constant 1 is kept (it is 0 until the first
  enabled edge);
- a `MISTRAL_NOT` per inverted routed input net (data, clock, enable).

**Pack block** `block DSP_<x>_<y> DSP m0=<cell> [m1=<cell>] | m27=<cell>`,
plus one role per absorbed cell: `<slot>.a.<bit>` / `<slot>.b.<bit>` input
registers, `<slot>.y.<bit>` product registers, `inv.<n>` / `<slot>.ai<n>` /
`clk<k>.inv` / `ena<k>.inv` inverters, and `x.h.*` hints. Role names are for
people; asm finds absorbed cells by their nets (an FF whose Q is an operand
pin is that bit's input register; an FF whose D is a product bit is its output
register; a NOT driving an operand pin, a clock or an enable is that input's
inverter). The same form serves prepack's output (section 5).

**`dsp::plan_block`** (netlist side, shared by asm and the router): from a
pack block, the configuration (mode, signs, registers, clock slots), the net
each DATAIN pin must carry (`data`; a sign-extended bit reaches several
pins, Y[18] included), the clock and enable net of each used slot, and the
net on each RESULT output. Errors when the cells do not fit one block (the
pairing rule below). Clock slots are numbered in the order output register,
m0 X, m0 Y, m1 X, m1 Y.

**asm** (`dsp::assemble_block`): plan, then check the route's pin lines: every
planned DATAIN pin carries its net, a slot's clock is on `CLKIN.k` (global;
`CLK<k>_SEL` = k) or `CLKIN.k+3` (`k+3`), its enable on `ENABLE.k` (an enable
that is always on stays unrouted), and no other input of the block carries a
net. Then canonical settings, hints on free settings (others ignored), write.

**unfit** (`dsp::unfit_block`): settings -> configuration; slots used = any
routed operand pin or product bit; every routed input must be an operand bit,
clock or enable the configuration reads; Y[18] must be the sign of Y or 0;
canonical settings compared (section 3); then cells. Anything else: the block
stays opaque with a note `DSP_x_y kept opaque: <reason>`.

## 5. Prepack: pairing rule and register absorption

**Pairing rule** (what one block can hold, enforced by `plan_block`):

- one `MISTRAL_MUL27X27` alone, or up to two `MISTRAL_MUL18X18` /
  `MISTRAL_MUL9X9` (a 9x9 takes an 18x18 slot, its operands sign- or
  zero-extended on the pins, product on the low 18 bits);
- the two slots share the output register: both products registered in the
  block with the same clock and enable, or both not;
- at most three distinct (clock, clock inversion, enable, enable inversion)
  combinations over the output register and the four input registers;
- each operand is registered as a whole or not at all, all its registers on
  one clock and enable;
- signedness is free per operand and slot; nothing else is shared (the
  operands of the two slots are independent pins).

Prepack (`dsp::prepack_blocks`, called from `prepack()`): multipliers are
grouped by their product-register (clock, enable), or "none"; within a group
pairs sharing an operand net come first (in fdtd2d: h6_pa/h6_pb, which share
h5_k), then the rest in netlist order; 27x27 alone. Same pairing as Quartus's
for the engines (Mult0+1, 2+3, 4+5), 99 blocks for d204602 (G1's count).

**Absorption** (option `dsp_regs`, on by default; `prepack --no-dsp-regs`):

| What | Condition | d204602 |
|---|---|---|
| product registers | the FF is the only sink of its product bit, no clear or load; all of a multiplier's on one clock/enable; both slots agree | 6,980 (all 195 multipliers) |
| operand registers | every non-zero bit straight from such an FF, one clock/enable, the FF's only sinks are operand pins of the block; no constant-1 bit | 1,263 (70 operands: the 64 e9_a operands, srcgen's) |
| operand inverters | a `MISTRAL_NOT` whose output only feeds operand pins of the block -> `DATA_INV` (exact; also with `--no-dsp-regs`) | 2,176 |

Not absorbed, with the reason: 192 engine operands whose registers have a
synchronous clear (h5_k and e9_k: `active ? k : 0`; h5_a/h5_b: saturation),
and 128 operands that reach the multiplier through an inverter (h5_a/h5_b:
Yosys stores them inverted). A DSP input register has no synchronous clear,
and an inverter in front of an absorbed register changes its power-up value.
Quartus absorbs these because it puts the clear (and the inversion) in a LUT
in front of the DSP register. qcvFitter could do the same only by creating a
LUT per bit with a new output net, which a `.pack` cannot name; that belongs in
synthesis (a Yosys step that turns `$sdff` feeding a multiplier into a LUT and
a plain register) or in a later netlist-rewriting prepack. That is 4,608 more
registers for d204602 (h5_k, e9_k, h5_a, h5_b; all have a synchronous clear,
2,176 of them also reach the multiplier through an inverter).

## 6. What the checks confirm, and what they cannot

Decode against the fit report (mode, location, signedness, which input
registers and the output register) holds for all 112 blocks. Structural
checks (`test_dsp quartus`):

- **The 32 engines** are one module: every engine's six multipliers have the
  same structure (operand bits all routed, 18 distinct X and Y nets each,
  Y[18] on the Y[17] net, product bits 0-35 routed, registers on, signed),
  and in every engine the two h6 pairs share one operand each (h5_k, lanes
  0 and 1), always on Y, while the e10 pair shares none. This holds whether
  the pair sits in one block (engines 0-26) or in two (27-31).
- **fdtd_srcgen** (the RTL's widths below the slot width):
  - p10 = sine_q (18-bit signed) x {0, ramp_q} (17-bit): X[0..16] distinct
    nets from the ROM, X[17] = constant 0, X unsigned; Y[0..17] distinct,
    Y[18] = Y[17], Y signed; product bits 15-34 routed (s11 takes bits
    16-35 plus rounding bit 15; bit 35 equals 34 for an 18 x 17 product).
  - p12 = s11 (20-bit signed) x {0, amp_q} (20-bit), 27x27: X[0..19]
    distinct, X[20..26] all the X[19] net; Y[0..19] distinct, Y[20..26] = 0;
    product bits 15-35.
  - p14 = v13 (20-bit signed) x {0, g13} (16-bit): X as above; Y[0..15]
    distinct, Y[16..26] = 0; product bits 11-35 (r14 = (p14 + 2^11) >>> 12).

This confirms the data-block order of each operand (where its low and high
parts are), the position of Y[18], which operand is X and which Y for the sign
bits, the zero and sign-extension positions, and the alignment of product bit
k with RESULT k at both ends of the used ranges. It cannot confirm the order
of bits inside a 9-bit data block or inside the product between the ends (a
consistent permutation would look the same in all 32 engines), the
arithmetic itself (the signed 18x19 semantics, rounding), the polarity of
`DATA_INV` on routed bits (taken as non-inverting at 0), the registers'
power-up value and enable behaviour, or the clock-slot numbering beyond slot 0
(only slot 0 is used). **A whole-design simulation of the decoded Quartus
bitstream against the RTL is a later package (bitsim, which also needs the
M10K and MLAB decoders that feed these multipliers); it will exercise the
mapping fully.** The simulation here (`dsp_sim`) checks the other direction:
that the cells prepack hands over, encoded and decoded through the model,
compute the RTL, i.e. that encode and decode agree with each other and with
the Yosys models; it uses the same assumptions about the hardware.

**Open flow against Quartus** (`test_dsp openflow`, the block of the same RTL
multiply, matched by Quartus's Mult numbering = source order, and by the
product register in Yosys's cell name):

| Difference | Why |
|---|---|
| `INREG_CTRL_*` REG in Quartus, BYPASS in ours, with `CLK_*17_SEL` 0 vs 2 | Quartus registers every operand (it moves the synchronous clear and the inversion into LUTs in front); we absorb only clean registers (section 5). For e10 only X (e9_k) differs: e9_a is absorbed |
| `DATA_INV` of Y (blocks 2, 3, 8, 9) 1 in ours, 0 in Quartus, 17 of 18 bits | Yosys keeps h5_a/h5_b inverted in their registers and feeds the multiplier through a NOT, which we absorb as `DATA_INV`; Quartus inverts in the LUT before its register |
| the shared k is X (cell A) in ours, Y in Quartus | Yosys's `mul2dsp` puts h5_k on A; equivalent, no setting differs because all operand bits are routed |
| e10 / h6 blocks Quartus left single (engines 27-31) | Quartus had spare blocks and used one per multiplier; ours pairs them (99 blocks); the second slot's signs, registers and `DATA_INV` then differ by construction |

**Board test (BRD, 30 Nov, docs/board.md 3.4):** signed 18x18 single and
paired, 27x27, 9x9, with operand and product registers in the block and
without, and an operand through an inverter (`DATA_INV` on routed bits,
taken as non-inverting at 0), built by the flow and run on the DE10-Nano:
the products' signature equals the RTL. That confirms the arithmetic, the
bit orders, `DATA_INV` on routed bits and the register enables in slot 0 on
silicon. Unsigned multiplies and clock slots other than 0 remain untested.

## 7. Hooks in shared files

All marked `// B3` in the code.

- `src/asm/unfit.cc`: include; after `pn.extract(cv)`, fill missing
  `driver_port` with `dsp::rnode_to_pnode`; the sink loop and the route-pin
  loop use `dsp::rnode_to_pnode`; in the opaque-block loop, a DSP block goes
  through `dsp::unfit_block` first (opaque only if that fails, with a note);
  `format_unfit_stats` prints `decoded <type> <n>`.
- `src/asm/unfit.h`: `UnfitStats::decoded_kinds` (blocks decoded into cells,
  per type; meant for B1-B5 alike).
- `src/asm/asm.cc`: include; a `DSP` block that is not opaque goes to
  `dsp::assemble_block`.
- `src/asm/drc.cc`: include; `drc_config` takes a driver from
  `dsp::rnode_to_pnode` before reporting an undriven input.
- `src/device/device.cc`: include; `block_ports` maps nodes back with
  `dsp::rnode_to_pnode`.
- `src/prepack/prepack.cc`: include; `dsp::prepack_blocks` before ALM
  packing; its NOT cells marked absorbed after `fold_inverters`, its FFs marked
  done after `index_ffs`; the old netlist-order DSP pairing is replaced by its
  blocks; stats text appended.
- `src/prepack/prepack.h`: `PrepackOptions::dsp_regs`, `PrepackStats::dsp_text`.
- `src/cmd/prepack.cc`: `--no-dsp-regs`.

**For the placer and router.** DSP sites are `Device::sites(CV::DSP)`; any
block fits any site (no mode-dependent restriction was found); a block is one
rigid object on one site. The router takes the block's input pins from
`dsp::plan_block(nl, block)`: `data` (pin -> net), the slot clocks (to
`CLKIN.k`, or `CLKIN.k+3` from general routing) and enables (`ENABLE.k`); the
outputs are routing roots at the RESULT ports. Port nodes: `pnode_to_rnode`,
and `dsp::rnode_to_pnode` for the reverse.

## 8. Open questions

1. The hardware facts in section 6's "cannot" list wait for bitsim of a
   decoded Quartus bitstream (needs B1/B2's M10K and MLAB decoding).
2. The 4,608 operand registers with synchronous clears in d204602 (2,176 of
   them also inverted): synthesis or a netlist rewrite, not the pack
   (section 5).
   A1 (docs/area.md 2.6, 2.4): done in synthesis (`qcv_dsp_sclr`,
   `qcv_ff_truepol`) where the register's D comes from logic, so the clear
   merges into the LUT that computes D; d204602 now absorbs 108 operand
   registers per engine. Where D comes from the MLAB (`h5_k`, `e9_k`) the
   rewrite would cost a LUT per bit and is left.
3. docs/asm.md section 1 attributes the six drc findings to HPS wires; they
   were the top DSP blocks' outputs and are gone (section 2.3).
4. Other DSP modes (9x9 triple, sum of two, 18x18+36, pre-adder, accumulator,
   coefficients) need samples; none of the existing bitstreams uses them.

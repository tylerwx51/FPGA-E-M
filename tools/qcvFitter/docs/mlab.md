# B2: MLAB memory

`unfit` turns every LAB in memory mode into Yosys `MISTRAL_MLAB` cells (32 ×
1, write on a clock edge, asynchronous read) plus `MISTRAL_FF` read registers
in the same ALMs, and `asm` encodes them. The packing rule is in the legality
model and prepack follows it. Code: `src/blocks/mlab/`. Tests:
`tests/test_mlab.cc`, `tests/test_mlab_yosys.cc`, `tests/b2.cmake`,
`tests/b2/`.

## 1. Results (29 Nov)

Reference: `hw/fdtd2d/build/qfit-base/base.rbf` (fit E of G3) with
`output_files/fdtd2d.fit.rpt` from the same fit; fits A and C of G3
(`/tmp/g3run/rbf/{A,C}.rbf`) for more samples.

| Check (ctest) | Result |
|---|---|
| unfit, memory LABs as cells (`b2_fdtd2d`) | 224 of 224 memory LABs decode fully: 3,048 `MISTRAL_MLAB` cells and 548 read registers in 1,632 ALMs, 224 `lab mlab` lines; 0 opaque, 0 MLAB entries left in the side file, 0 unfit problems |
| asm(unfit(base.rbf)) (`b2_fdtd2d`, `k6_roundtrip_fdtd2d`) | 0 differing configuration bits in every class (a b c d e), drc 0 violations |
| against the fit report (`tests/b2/report_check.py`) | all 132 MLAB memories of the RAM summary: mode (simple dual port), clock mode (single), depth (32, or 16 for the two FIFOs), width (summed over the memory's LABs), output registers (548 bits, all in the FIFOs), MLAB count and location agree; each of the 224 decoded LABs is in exactly one memory |
| engines (`report_check.py`) | each of the four engine tables decodes to one structure in all 32 copies (kh: 18 bits in one LAB; ke: 20 + 1 bits in two LABs; no read registers, no constant address bits) |
| bit order from the RTL (`report_check.py`) | FIFOs: all 60 address ports (write and read, 30 LABs) are LSB-first binary counters in the model's bit order, bit 4 constant. Engines and `x_cls`: in all 194 32-word LABs, address bit 4 is the material bank on both ports (`raddr = {mat_bank, id}`, `waddr[4]` from `~s_bank`). Data: each of the 1,152 kh bits (32 engines × 2 lanes × 18) reaches the same multiplier operand bit from the same write-data net in every copy, which places E0's data in the top half and E1's in the bottom |
| older fits A, C (`b2_fdtd2d`) | 224 of 224 memory LABs decode in each (their whole round trip stops on K6 logic-LAB problems unrelated to memory: `ACLR0_SEL`, `TEF_SEL` in logic LABs) |
| open flow d204602 (`mlab_yosys`) | 3,020 cells in 221 memory LABs: every ALM and LAB legal in the model; each LAB encoded, written to a device, read back, decoded and compared with its cells: 221 equal; the decoded cells written as unfit netlist cells and read back: equal |
| against Quartus for the same RTL memory (`mlab_yosys`) | kh and ke tables (4 LAB pairs): LAB-wide settings identical; per-ALM differences only in the number of used ALMs and which output port carries the read data (6.2) |
| function (`b2_sim`) | two 32 × 8 memories (separate read and write addresses; one read through a register) through Yosys, prepack, encode, device bits, decode, simulated against the RTL: 18,000 checks, 0 differing. Negative control (two read address bits swapped in one decoded cell): 2,271 differing |
| unit (`mlab`) | 80 random memory LABs (1-20 bits, read registers, per-ALM read addresses, clock on CLKIN.0/1, constant address bit, always-on write enable) through encode, device, read back, decode: all equal; error cases; the legality rule's accept and reject cases |

**Board (BRD, 30 Nov):** not tested. Yosys maps a 32-word RAM to
`MISTRAL_MLAB` only without initial contents, and the flow's router still
refuses MLAB memory (docs/board.md 4.2, `board/findings/mlab_refused`).

**Not verified until a whole-design simulation of the decoded Quartus
bitstream or a board test:** the contents layout (2.4: every reference
memory starts at zero, so where a non-zero word sits is a hypothesis), and
everything in section 4.3. The function test checks the codec and the cell
semantics against each other, not the hardware: an encoder and decoder that
agree on a wrong table would pass it. What the hardware does is supported by
the reference data in the rows above, all of which come from Quartus's own
designs.

## 2. The memory LAB

Mistral calls MLAB RAM mode unknown. Its MLAB mux table (`data/mlab-mux.txt`)
names the settings; what follows is from the 224 memory LABs of fit E (and
the same 224 in A and C), the fit report and the RTL.

### 2.1 What a memory LAB is

- **RAM mode is LAB-wide.** In every memory LAB all ten ALMs have `TMODE` =
  `BMODE` = ram (2,240 of 2,240), also in the 64 LABs that use a single ALM.
  A memory LAB therefore holds no logic, and a partly filled one costs the
  whole LAB.
- **One memory per LAB, 32 words × 20 bits.** Each ALM half is a 32 × 1
  memory; the 20 share one write port. The fit report calls all of them
  simple dual port, single clock, 32 or 16 words, input registers on.
- In all 224 LABs the read address is the same on every used ALM. Each
  ALM has its own pins, so a per-ALM read address is physically possible;
  Quartus never does it (section 5).

### 2.2 Ports

| Signal | Where | Evidence |
|---|---|---|
| write address bit 0..4 | F1 of ALM 2, 3, 7, 6, 1 (LAB-wide: these pins carry it even when the ALM holds no bit) | F1 of exactly these five ALMs in 194 LABs; four of them (no ALM 1) in the 30 FIFO LABs; order: 2.3 |
| write data | E0 (top half), E1 (bottom) | per-ALM nets; kh pairing (section 1) |
| write enable | DATAIN.2 = the enable of clock line 0, `EN0_NINV` = 0 (active high) | 224 of 224 |
| write clock | clock line 0 from CLKIN.0 (213 LABs) or CLKIN.1 (11) | `CLK0_INV` picks source B, as in logic LABs |
| read address bit 0..4 | pins A, B, C, D, F0 of each ALM (both halves) | 2.3 |
| read data | the half's comb output on FFx0 / FFx1 (`xDFFk` = nlut) | 2,513 outputs; FFx1L never used, accepted by the model |
| read register | top FF0 (FFT0), bottom FF1 (FFB1, FFB1L); `TCLK_SEL` = clk2 | 548 bits, exactly the FIFOs' "output registers" |
| write-data registers | top FF1 and bottom FF0, from the pin path (`TPKREG0`, `BPKREG1`), clock line 0 (`BCLK_SEL` = clk0) | set in every used ALM (1,632); never on an output |

### 2.3 Address bit order

- **Pairing of F0 and ALM 1.** In the 16-word FIFOs, read pin F0 and F1 of
  ALM 1 are both unrouted (the constant address bit), so they are the same
  bit; 194 LABs route both.
- **Bits 0..3.** In the two FIFOs the write pointer and the read pointer are
  binary counters. The register driving each address pin has a next-state
  function that depends on the lower bits: write side F1 of ALM 2, 3, 7, 6;
  read side A, B, C, D, LSB first (`report_check.py`, "counters"). Pointer
  bit k on one port is pointer bit k on the other, so this pairs A with ALM
  2, B with 3, C with 7, D with 6.
- **Bit 4 in the engines:** `raddr = {mat_bank, id}`; the cones of F0 and of
  F1 of ALM 1 share the bank register, no other address pin's cone has it
  (194 of 194 LABs).

### 2.4 Contents

`LUT_MASK` (64 bits per ALM, stored order undone by `lab::mlab_unpermute`)
holds both halves' 32 words. Measured: every used ALM stores all ones and
every unused ALM all zeros; read values are the complement of the stored
bit (as LUT outputs are), so all reference memories start at 0, which is
what the RTL (no init) and Quartus's power-up rule give.

The layout of the words is a **hypothesis**: the read goes through the
half's LUT tree as in logic mode (own sub-LUT pair, own private pin and the
other half's private pin as the low address bits, F0 selecting the 16-bit
sub-LUT), with pin values the complements of the address bits
(`content_bit()` in `mlab.cc`). It matters only for memories with initial
contents, which neither the reference nor Yosys (its `lutram_mlab.txt` maps
no init) produces.

## 3. The cells

- **`MISTRAL_MLAB`** (Yosys): `A1ADDR[5]`, `A1DATA`, `A1EN`, `CLK1`,
  `B1ADDR[5]`, `B1DATA`. Extension: parameter `INIT` (32 bits, word w at bit
  w), written by unfit only when non-zero; `src/blocks/mlab/qcv_mlab_sim.v`
  is the model with it (Yosys's `mem_sim.v` has none). No reference memory
  needs it.
- **Read register:** a plain `MISTRAL_FF` (D = the cell's `B1DATA`, the write
  clock, ENA 1, no clears or load) in slot `t.ff0` / `b.ff1` of the ALM.
- **unfit names:** cells `a<x>_<y>_<alm>.t|b.mlab`, `.t.ff0` / `.b.ff1`; read
  data nets `a<x>_<y>_<alm>.t|b` as for LUT outputs; `lab l<x>_<y>.mem mlab
  <alms>`; each ALM placed on `MLAB.x.y.alm`. Unrouted inputs are the
  constant 1.
- **From a netlist** (`from_pack`): cells sharing a LAB must share write
  address, enable and clock; both halves of an ALM must share the read
  address. An address bit tied to 0 on the write port and every read port
  becomes unrouted (1) with the contents moved (word w to w ^ bit). A bit
  tied to 0 on some ports only, write data tied to 0 that is read, and a
  write enable tied to 0 are refused (an ALM input has no inverter).

## 4. Settings

### 4.1 Understood

| Setting | Meaning |
|---|---|
| `TMODE`, `BMODE` = ram (all 10 ALMs) | memory mode |
| `RAM_DIS` = 0, and the G3 class-e bit (`mlab_ram_bit`) = 1 | memory LAB |
| `LUT_MASK` | contents (zero verified; layout 2.4) |
| `TPKREG0`, `BPKREG1` = 1 (used ALMs) | write data from E0 / E1 into top FF1 / bottom FF0 |
| `BCLK_SEL` = clk0 (used ALMs) | write-data registers on clock line 0 |
| `TCLK_SEL` = clk2 | read registers on clock line 2 |
| `TDFF0`, `TDFF1`, `BDFF0`, `BDFF1` (`xDFF1L`) = nlut | that output carries the read data |
| `EN0_NINV` = 0 | write enable from DATAIN.2, active high |
| `CLK0_INV`, `CLK2_INV` = 1 | clock lines 0 and 2 from CLKIN.1 (with `CLKA_SEL` = gin2) |

### 4.2 Copied from Quartus as fixed values

Every memory LAB in all three fits has them; their meaning is not
established: `WRITE_EN` = 1, `WRITE_PULSE_LENGTH` = 650, `MCRG_VOLTAGE` =
vccl, `T_FEEDBACK_SEL` = 1 (all 10 ALMs), `TSCLR_DIS` = `BSCLR_DIS` = 1 and
`BCLR_SEL` = 1 (used ALMs), `SCLR_DIS` = 1, `ACLR0_SEL` = aclr0, `ACLR1_SEL`
= aclr1, `EN2_EN` = 0, and `CLKA_SEL` = gin2 when the clock is on CLKIN.1.

**Side file per setting:** nothing. Every non-default setting of the 224
LABs is one of the above, and the decoder accepts a LAB only when the
encoder reproduces its non-default settings exactly (`decode()` compares the
whole set).

### 4.3 Unknown or not supported

Never seen in a reference LAB; the encoder refuses or warns, the decoder
leaves the LAB opaque with a note:

- `BMODE` = rom, `MADDG_VOLTAGE`, other `WRITE_PULSE_LENGTH` values, the 64 ×
  10 mode (a sixth address bit), byte enables.
- A write enable that is always on (`EN0_EN` = 0): encoded, with a warning
  ("not seen in a Quartus bitstream").
- Clocks from DATAIN, inverted clocks, a read register on another clock
  than the write clock or with an enable, clear or load (line 2 has none
  in the reference), anything on ACLR or DATAIN.0/1/3, logic in a memory LAB.

## 5. Legality and packing

The rule (`src/blocks/mlab/mlab_legal.cc`, called from `alm/alm.cc` and
`alm/packreq.cc`; alm.md 2.7 and 3.5):

- **A memory LAB** is an MLAB tile whose ten ALMs are all in RAM mode: no
  logic ALM beside memory ALMs, one memory group per LAB (`LabState`,
  unchanged), at most 20 bits. A partly filled one costs the whole LAB.
- **Shared by all cells of a LAB:** write address, write enable, write clock
  (all of them LAB-wide pins or lines).
- **Read address:** both halves of an ALM share it (pins A B C D F0). Across
  the ALMs of a LAB the pins are separate, so different read addresses per
  ALM are physically possible, but Quartus never does it and it is not
  verified: prepack groups cells by write port **and** read address, as
  Quartus does; `check_alm` checks only the per-ALM rule.
- **Registers:** top FF1 and bottom FF0 are the write-data registers (no
  other use). Top FF0 and bottom FF1 may hold the half's read register: D
  = the cell's read data, the write clock, no enable, clears or load. No
  pin-path registers (E0/E1 carry the write data).
- **LAB summary:** an MLAB ALM asks for clock line 0 with the write enable
  (line 2 for read registers), and counts the write address and enable as
  LAB inputs; the clock is global (CLKIN). The memory pins need 31 of the
  LAB's 46 inputs at most.

**Model interface** (no existing interface changed): an MLAB half's
`HalfReq` now carries `in0` = read address bits 0-4 and `in1` = {write data,
write address 0-4, write enable, clock} (`mlab::fill_half_req`); empty
vectors, as from the Quartus validation, are not checked.

**Prepack** (`mlab::prepack_groups`): groups as before (write address, read
address, enable, clock; 20 per LAB, two per ALM in netlist order), and now
also moves a register whose D is a cell's read data, on the write clock,
without enable, clears or load, into that ALM, before lone registers are
packed. d204602 has none that qualify (its MLAB outputs feed registers with
enables or on other clocks); the function test's registered read does.

**Placer:** needs nothing beyond `lab mlab` groups and `LabState`: any bit
may sit in any ALM of the tile. **Router:** `mlab::pin_uses(pos, alm,
half, read_reg)` lists, per cell pin, the tile ports: `A1ADDR[i]` on F1 of
ALM `waddr_alm[i]` (also when that ALM is empty), `A1DATA` on E0/E1,
`A1EN` on DATAIN.2, `CLK1` on CLKIN.0 or .1 (choice), `B1ADDR[i]` on the
ALM's A B C D F0 (fixed: no permutation), `B1DATA` on any of the half's
three outputs (choice), the read register on FFT0 or FFB1/FFB1L.

## 6. Open flow against Quartus

### 6.1 Memories in d204602 (221 LABs, 3,020 cells)

| Memory | LABs |
|---|---:|
| engine `g_kh[0]`, `g_kh[1]` (18 bits, 32 copies each) | 64 |
| engine `g_ke[0]`, `g_ke[1]` (21 bits: 20 + 1, 32 copies each) | 128 |
| `g_cls[0]`, `g_cls[1]` (2 bits) | 2 |
| `u_core.route` (8 bits) | 1 |
| `u_snap.u_ring` (512 bits) | 26 |

The FIFOs that Quartus put in MLABs are M10K in the open flow, and the snap
ring is MLAB there; Quartus's `x_cls` has the same structure as Yosys's
`g_cls`.

### 6.2 Settings compared (same RTL memory)

| Memory | Quartus LAB | Differences | Why |
|---|---|---|---|
| kh[0] engine 0 | (3,55) | per-ALM settings 10 vs 9 times; `xDFFk` | Quartus spreads 18 bits over 10 ALMs, prepack pairs them in 9; which output carries the read data is a routing choice |
| kh[1] engine 5 | (6,44) | same | same |
| ke[0] engine 0, 20 bits | (28,54) | `xDFFk` only | routing |
| ke[0] engine 0, 1 bit | (28,48) | `TDFF0` vs `TDFF1` | routing |

LAB-wide settings are identical in all four once the Yosys LAB uses the
same CLKIN as Quartus's.

## 7. Hooks

| File | What |
|---|---|
| `src/asm/unfit.cc` | include; `mem_lab` set (4 lines after the LAB settings are read); `lab_decoded` also true for `mem_lab` (pins and output nets as in decoded LABs); 8 lines at the top of the opaque-block loop: `mlab::unfit_lab(...)`, else a note and `mlab::pins_as_ports` (the LAB stays opaque) |
| `src/asm/asm.cc` | include; 3 lines before the LAB encoder: memory LABs go to `mlab::asm_lab` and leave the LAB map |
| `src/alm/alm.cc` | include; the `req.mlab` branch of `check_alm` calls `mlab::check_alm`; 2 lines: `mlab::summarize` before the outputs are sorted |
| `src/alm/packreq.cc` | include; 1 line in `make_req`: `mlab::fill_half_req` |
| `src/prepack/prepack.cc` | include; 3 lines before `pack_lone_regs` (`mlab::prepack_groups`, mark absorbed registers); the old grouping loop replaced by one that builds the ALMs from the groups |

## 8. Open questions

- Per-ALM read addresses in one LAB (5): a board test would settle it, and
  the engines' lane copies could then share LABs.
- The contents layout (2.4) and every feature in 4.3, until a Quartus sample
  or a board test.
- Read registers on another clock or with an enable (the snap ring's read
  side): line 2 is a normal clock line with an enable on DATAIN.0, so it is
  probably possible; no sample.
- Fits A and C: K6's logic-LAB codec reports `ACLR0_SEL` / `TEF_SEL`
  differences in a few logic LABs (not memory).

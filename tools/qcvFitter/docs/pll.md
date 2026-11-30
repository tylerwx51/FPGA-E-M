# B4: the fractional PLL (FPLL) for `altera_pll`

Code: `src/blocks/pll/` (`pll.{h,cc}` model, solver and bit codec;
`pll_place.{h,cc}` placement data; `pll_hooks.{h,cc}` the asm/unfit hooks;
`altera_pll_sim.v` the simulation stand-in). Tests: `tests/test_pll.cc`,
`tests/b4.cmake`, `tests/b4/`.

## 1. Results (29 Nov)

| Check | Result |
|---|---|
| From parameters to Quartus's bits, fdtd2d (`base.rbf`, FPLL(0,14)) | all 6 FPLL blocks bit-identical; feedback enable, both clock-buffer `INPUT_SEL`s, CMUXHG `TESTSYN_ENOUT_SELECT`, NRESET0 inverter equal (`test_pll`) |
| The same, ddr_test (G3's uncompressed `H.rbf`, FPLL(0,0)) | all FPLL blocks bit-identical; same extra settings equal |
| Round trip `asm(unfit(base.rbf))` with the FPLL as an `altera_pll` cell | 0 differing bits in every class (`b4_roundtrip_fdtd2d_pll`, and K6's `k6_roundtrip_fdtd2d`, which now runs with the cell too); no PLL hint needed |
| Decoded parameters (base.rbf) | exactly the RTL's: `74.250000 MHz`, `0 ps` / `6734 ps`, 50 %, `fractional_vco_multiplier "true"`, `50.0 MHz` |
| Solver against the fit reports | fdtd2d: N 1, M 8, K 3908420153, C 6/6, PRST 1/4, PH mux 0/0; ddr_test: N 2, M 12, C 2, PRST 1. All equal to Quartus's report |
| Stand-in simulation of the decoded cell | 74.25 MHz, phases 0 / 6734.000 ps, 50 % duty (`b4_sim_pll`) |
| ddr_test full round trip | not possible yet: K6 cannot encode its LABs' asynchronous clears (149 LAB self-check errors, none in the PLL). The PLL part is covered by the from-parameters check |

**Inputs the from-parameters check uses** besides the `altera_pll`
parameters: the reference pin (`V11`), the FPLL site, and the placement of
each output (counter and clock buffer: fdtd2d C7 -> `CMUXVG(42,0)` output 2,
C5 -> `CMUXHG(0,35)` output 3; ddr_test C5 -> `CMUXVG(42,0)` output 2). Which
counter drives which output is a placement choice: from one FPLL, C5..C8
reach the same clock mux, and the rule behind Quartus's choice (C7 for
outclk0 and C5 for outclk1) is not known.

## 2. The settings

Mistral names (`data/fpll-mux.txt`), values as in Mistral's mux API. Value
lists for the enumerations are from Quartus's atom models
(`eda/sim_lib/cyclonev_atoms.v`: `cyclonev_fractional_pll`,
`cyclonev_pll_output_counter`, `cyclonev_pll_refclk_select`) and the
`altera_pll` IP Tcl (`ip/altera/altera_pll/source/top/pll_hw_extra.tcl`,
MIF writer: charge pump and resistor tables). Mistral's defaults (the blank
state, checked against the calibration designs, which have no PLL) line up
with the atom defaults where both exist (`CLKIN_0_SRC` 2 = `ref_clk0`,
`CNT_IN_SRC` 2 = `test_clk0`), which is how the value lists were matched.

Status: **understood** (computed from the request), **fitted** (a rule
fitted to the two samples), **copied** (a constant Quartus writes in both
samples; meaning unknown or only partly known).

| Setting | fdtd2d | ddr_test | Meaning | Status |
|---|---|---|---|---|
| `N_CNT_HI/LO_DIV_SETTING`, `N_CNT_BYPASS_EN`, `N_CNT_ODD_DIV_DUTY_EN` | 0/0, bypass | 1/1 | reference divider N = hi + lo, or 1 when bypassed (hi = lo = 256, written 0) | understood (odd N's odd flag unverified) |
| `M_CNT_HI/LO_DIV_SETTING`, `M_CNT_BYPASS_EN`, `M_CNT_ODD_DIV_DUTY_EN` | 4/4 | 6/6 | feedback divider M | understood (odd M unverified) |
| `FRACTIONAL_DIVISION_SETTING` | 0xe8f5c239 | 1 | K: VCO = fref (M + K/2^32) / N in fractional mode; 1 in integer mode (the atom's default) | fractional: **fitted** (rounding, see 3); integer: copied |
| `DSM_OUT_SEL` | 1 | 0 | delta-sigma modulator on (fractional mode) | understood as on/off; the atom lists 1 as `1st_order`, Quartus writes 1 |
| `FRACTIONAL_CARRY_OUT` | default (3) | default | 32-bit K (atom list 8/16/24/32) | understood |
| `DPRIO0_CNT_HI_DIV[k]`, `DPRIO0_CNT_LO_DIV[k]` | 3/3 | 1/1 | output counter Ck = hi + lo; duty = hi / C | understood |
| `BYPASS_EN[k]`, `DPRIO0_CNT_ODD_DIV_EVEN_DUTY_EN[k]` | 0 | 0 | C = 1; odd C with the half-cycle duty correction | inferred from the atom, unverified (no sample) |
| `CNT_PRESET[k]` | 1, 4 | 1 | phase: PRST - 1 whole VCO cycles (VCO after the post divider) | understood (two outputs, two values) |
| `CNT_PH_MUX_PRESET[k]` | 0 | 0 | VCO phase tap, eighths of a VCO cycle | inferred, unverified (no sample uses a tap) |
| `CNT_IN_SRC[k]` | 0 | 0 | counter input `ph_mux_clk` (atom list; default `test_clk0`) | understood |
| `C<k>_COUT_EN` | C5, C7 | C5 | counter k drives its `PLLCOUT.k` to the clock muxes | understood |
| `CLKIN_0_SRC` | 4 | 4 | reference = `clk_0` = `CLKIN.0` (list `core_ref_clk adj_pll_clk ref_clk0 ref_clk1 clk_0 ..`); `CLKIN.n` -> 4 + n | understood for n = 0; n > 0 by the list, unverified |
| `CLKIN_1_SRC` | default (3) | default | second reference `ref_clk1` (unused) | understood |
| `VCO_DIV` | 0 | 0 | VCO post divider 2: Quartus reports VCO 445.5 / 300 MHz, below the 600 MHz physical minimum, and its max-lock figures give 800 MHz (1600 physical) | copied (both samples equal; that 0 means /2 is inferred) |
| `CP_CURRENT` | 2 (20 uA) | 1 (10 uA) | charge pump current, index into 5/10/20/30/40 uA | value **fitted**: fractional 20 uA, integer 10 uA; Quartus's rule unknown |
| `BWCTRL` | 7 | 7 | loop filter resistor, index into 18k..500 ohm: 4 kohm | copied |
| `LOCK_FILTER_CFG_SETTING`, `UNLOCK_FILTER_CFG_SETTING` | 0x19, 2 | same | lock detector filter counts | copied |
| `CTRL_OVERRIDE_SETTING` | 0 | 0 | `pll_ctrl_override_setting` false | copied |
| `FPLL_ENABLE` | 1 | 1 | block enabled | copied (obvious meaning) |
| `NREVERT_INVERT` | 1 | 1 | unknown | copied |
| `TCLK_SEL` | 0 | 0 | `pll_tclk_sel` = `n_src` (atom list n_src, m_src) | copied |
| `VCO0PH_EN`, `VCO_PH0..7_EN` | 1 | 1 | VCO phase outputs enabled | copied |
| `FBCLK_MUX_1/2`, `M_CNT_IN_SRC` | default | default | feedback through the global clock network (`glb`, `fb_1`), M fed from the phase mux | understood: normal mode with global feedback, also when the RTL says `operation_mode "direct"` (both samples) |
| inverter on `NRESET0` | 1 | 1 | rst (active high) to the active-low reset; an unrouted rst reads 0 | understood for a tied-low rst; a routed rst is unverified |
| `CMUXVG(42,0).PLL_FEEDBACK_ENABLE_j` | j = 0 | j = 2 | puts the M counter (`PLLMOUT0` -> `PLLMIN.j`) on the clock network for feedback; j from the p2p table of the FPLL site | understood |
| feedback route | `GCLKFB.22.18.2` ... `DCMUX.0.1.5` -> `FBCLK_IN_L0` | `GCLKFB.22.18.0` ... -> `FBCLK_IN_R0` | ordinary routing from the feedback mux's `CLKFBOUT` line to the FPLL | root and sink computed (`feedback_route`) and equal to Quartus's; the nodes between are the router's choice (ours differ) |
| `FPLL(0,73).PL_AUX_BG_POWERDOWN` | 1 | 1 | aux bandgap power-down of the top-left FPLL | copied: set in every Quartus file here with a PLL, absent in the calibration designs. Every such file also has the HPS shell, so a PLL-less HPS design could set it too |
| clock buffer `INPUT_SEL` | 0x12, 0x17 | 0x08 | the counter's `PLLIN` input | understood (K6's clock-buffer code) |
| CMUXHG `TESTSYN_ENOUT_SELECT[k]` | PRE_SYNENB | PRE_SYNENB | set on every used CMUXHG output in both designs (PLL, TCK and HPS clocks alike) | copied; a clock-buffer rule, not a PLL one |

Counts for the two references (non-default FPLL settings only): fdtd2d 16
understood, 1 fitted (K), 17 copied; ddr_test 5 understood, 2 fitted (K = 1,
charge pump), 17 copied. The copied ones are the same 17 in both (lock
filter, resistor, VCO post divider, phase enables, control constants).
Plus the aux bit (copied) and the feedback enable and inverter
(understood).

**Important unknowns:** Quartus's charge-pump and resistor rule for other
frequency plans (loop bandwidth); what `NREVERT_INVERT` and the lock-filter
values do; whether `VCO_DIV` = 0 is /2 (only that value is seen); the
`PL_AUX_BG_POWERDOWN` trigger; the phase-tap step size; odd M/N/C encodings.

## 3. The solver (`pll::solve`)

1. The VCO (after the post divider of 2; the frequency Quartus reports) is a
   common multiple of the outputs, 300..800 MHz (600..1600 MHz physical).
   Each output gets C = VCO / f (1..512) within 1e-6 MHz.
2. Duty: hi = duty * C / 100 exactly, or half a count more with the odd flag.
3. Phase: in eighths of a VCO period, normalised into one output period,
   within 1 ps of the request (altera_pll gives whole ps). PRST = whole
   cycles + 1, PH mux = remainder.
4. N and M: an exact integer ratio uses integer mode (PFD 5..325 MHz).
   Otherwise, with `fractional_vco_multiplier "true"`, fractional mode
   (PFD 50..160 MHz) with M = floor and K as below.
5. Preference among legal solutions, **fitted to the two samples**: M >= 8
   first, then the lowest VCO, then the lowest N. With it, ddr_test's
   150 MHz gives N 2, M 12, VCO 300 (not N 1, M 6), and fdtd2d's 74.25 MHz
   gives C 6, M 8.91 (not C 5, M 7.425).
6. **K** = floor(((VCO - 1e-6 MHz) * N / fref - M) * 2^32). Quartus's K
   0xe8f5c239 is the VCO 445.499999 MHz, not 445.5 (round(0.91 * 2^32) would
   be 86 higher); "one 1e-6 MHz below, then floor" reproduces it. One sample.
7. Charge pump 20 uA (fractional) or 10 uA (integer), resistor 4 kohm: the
   samples' values.

It refuses what it cannot meet and says why: no VCO multiple (integer mode
suggests fractional), duty or phase not realisable, too many outputs. The
achieved values are in `Config::out[].freq/phase/duty` (`pll::describe`).
`test_pll` runs six further plans (100 MHz; 25/50/100 MHz with 90 degrees
on 100; 148.5 MHz; 65 + 130 MHz; 75 + 100 MHz; 74.25 + 148.5 MHz), each
encoded and decoded again, and six refusals (74.25 MHz in integer mode,
33.333333 MHz integer, 0.5 MHz, 900 MHz, a 1234 ps phase on 100 MHz, 33 %
duty on 100 MHz). **Equivalence:** for both references the solver gives Quartus's
values exactly, so no equivalence argument is needed there; for other
plans the values are legal and meet the request, but Quartus may choose
other counters (the preference rule is fitted to two points).

**Hints.** Where a decoded PLL differs from what the solver would choose,
unfit writes the differing choices as `.pack` keys (`x.pll.n`, `m`, `k`,
`cp`, `bw`, `o<i>.hi/lo/odd/prst/phmux`), and asm applies them only if the
outputs still meet the parameters. base.rbf needs none.

## 4. Encode and decode

**asm** (`pll::asm_block`, block `FPLL pll=<cell>` on site `FPLL.x.y.0`):
parameters -> solver; reference input: the pad driving `refclk` (an
`MISTRAL_IB`, or the top port of a pad cell) and the p2p path from its
`COMBOUT` to this FPLL's `CLKIN.n` (error if none); counters: `x.pll.c<i>`
keys, else the output net's `PLLIN` pin line on its clock buffer (the
counter driving that input), else the lowest free; writes the FPLL, the
NRESET0 inverter, the feedback enable and the aux bit. `locked` is an
ordinary routed net from `LOCK0`; a signal on `rst` must be routed to
`NRESET0`. Clock buffers are K6's (`INPUT_SEL` from the `PLLIN` pin line).

**unfit** (`pll::unfit_hook`): an opaque FPLL whose non-default settings
decode and encode back exactly (and whose only inverter is NRESET0 = 1,
whose ports in use are `FBCLK_IN`, `LOCK0`, `PLLCOUT`, with the feedback
enable and aux bit present) becomes an `altera_pll` cell: `refclk` = the
pad's net (the pad is made an input, or created if unfit had not made it),
`rst` = 0, `fbclk` = the feedback net, `outclk[i]` = the counters' `PLLCOUT`
nets, `locked` = the `LOCK0` net. Outputs are ordered by counter, highest
first (fdtd2d: C7 = outclk0, C5 = outclk1, as in the RTL). Anything else
stays opaque with a note saying why.

The reference frequency is not in the bitstream: unfit assumes 50 MHz (all
DE10-Nano FPGA clock pins), `QCV_PLL_REF_MHZ` overrides. The right source is
the `.sdc`'s `create_clock`; unfit has no `--sdc` option yet.

## 5. Placement data (`pll_place.h`)

- `ref_inputs(pad)`: FPLL sites and `CLKIN.n` a pad reaches. `V11`
  (FPGA_CLK1_50) reaches FPLL(0,0) and (0,14) on CLKIN.0 and (0,31) on
  CLKIN.2.
- `out_paths(fpll)`: counter -> clock mux `PLLIN` (FPLL(0,14): C5..C8 ->
  CMUXVG(42,0) PLLIN 8..11 and CMUXHG(0,35) PLLIN 15..12).
- `feedback_mux(fpll)`: the global clock mux and `PLLMIN.j` of the M counter.
- `feedback_route(fpll)`: root = the mux's `CLKFBOUT` line of rank j among
  its PLL-fed `PLLMIN` inputs (verified for (0,14) and (0,0)), sink = the
  first `FBCLK_IN_L0/R0` reached; a shortest clock-network path between
  them. FPLL(0,31) gets no path (its feedback is a dedicated p2p link from
  `CMUXHG(0,35).CLKFBOUT.3`, not handled).
- `sites()`: the six FPLLs (0,0), (0,14), (0,31), (0,55), (0,73), (89,0).

prepack is unchanged (it already makes `block <cell> FPLL pll=<cell>`).

## 6. The second FPLL in the full design

`FPLL(0,73)` is not a PLL in use: its only non-default setting is
`PL_AUX_BG_POWERDOWN` = 1 (the aux bandgap of that block powered down),
present in every Quartus bitstream here with a fabric PLL (fdtd2d's fits,
ddr_test), absent in the calibration designs. The PLL is `FPLL(0,14)`
(Quartus: `FRACTIONALPLL_X0_Y15_N0`); ddr_test's is `FPLL(0,0)`.

## 7. Simulation stand-in

`src/blocks/pll/altera_pll_sim.v`: module `altera_pll` with the parameters
as strings (parsed with `$sscanf`), up to 9 outputs. Outputs are 0 until
`locked`, which rises 16 reference edges after `rst` falls; phases count
from that edge. No loop dynamics, jitter or loss of reference.

## 8. Open points and what is unverified

- **Synthesis flow:** the current netlists (e.g. G1's `fdtd2d.json`) carry
  `altera_pll`'s string parameters cut to 32 bits (`" MHz"`, `"4 ps"`,
  `"eral"`): `tools/qfit/yosys/stubs.sv` declares them untyped with `""`
  defaults. `parse_request` refuses such values with a message; the stub or
  `synth/run.sh` must keep full strings (`parameter string ...`), which is
  outside B4's files.
- **Board (BRD, 30 Nov, docs/board.md 3.2):** fdtd2d's request (N 1, M 8,
  K 0xe8f5c239, C 6, FPLL(0,14), feedback route) locks and stays locked,
  and both outputs run at exactly 74.25 MHz (edge counts against the 50 MHz
  reference). The 180° phase was not measured.
- Lock behaviour, jitter and loop stability: only the board can confirm
  (later package). The charge pump/resistor rule matters most there for
  other frequency plans.
- Unverified encodings: odd N/M/C, bypassed C, phase taps, CLKIN.1..3,
  feedback roots of FPLL(0,31)/(0,55)/(0,73)/(89,0), a routed reset, a PLL
  on FPLL(0,73) itself.
- Counter choice for outputs is the placer's; Quartus's rule unknown.
- K6 fix made along the way: unfit's FF cell creation held a reference into
  the cell vector across `sig_net` (which can add NOT cells), crashing on
  ddr_test.

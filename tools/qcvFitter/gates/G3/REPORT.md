# G3: are the HPS/DDR shell bits independent of the fabric design?

**Verdict: yes, on 4 independent Quartus fits (6 pairs) that share
`soc_system.qsys`.** One shell bit set (14,533 bits) is defined below by block
and pin identity, not by observed equality. It is bit-identical in all four
fits. Every other periphery difference between those fits is design routing,
user I/O, the fabric PLL, the JTAG usercode, or a constant tie-off on an HPS
data input. The fitter has to generate all of those anyway.

**Limits of the evidence:**
- Three of the four fits (A, C, E) are fdtd2d builds with the same top-level
  HPS wiring, the same `.qsf` and the same pins.
- Only one fit, ddr_test (H), has a different top level, different user pins
  and a different set of driven HPS signals.
- So the claim "the shell survives a different subset of signals on an enabled
  HPS port" rests on one fit. The claim "the shell survives a different fabric
  design" rests on all four.

Differences that are not fully explained (section 4.3):
- `HPS_CLOCKS(51,80).RIGHT_CLOCK_SEL[0]` differs between fdtd2d (0x03, the
  no-HPS default) and ddr_test (0x02). It is the clock path into the HPS
  f2sdram port clocks. Mistral does not document what the values mean.
- Bits 22..39 of option-RAM strip 5, which Mistral does not attribute. They
  change only between *compressed* files and are constant in every
  uncompressed file.

Neither is part of the shell.

## 1. Bitstreams and provenance

The brief listed many `.rbf` files. Most of them turned out to be copies:

- **The compressed 4.08 MB `fdtd2d.rbf` is one file.** All 9 paths have
  sha256 `c96e4e94…`, dated 25 Nov 20:29. It is a stale copy left beside
  every later fit; no fit wrote it.
- **The later fits exist only as `.sof`.** They were converted here with
  `quartus_cpf -c x.sof x.rbf`. That is the programming-file converter, which
  `qfit-base.sh` also uses; no synthesis, fit, assembler or timing was run.
- **A, B and D are one bitstream.** Their `.sof` files differ, but the
  converted `.rbf` files are byte-identical (`53a84560…`, which is also
  `/tmp/fitlab/base/output_files/base.rbf`). Their RTL directories differ
  today only because files were edited *after* each fit: the mtimes of
  `fdtd2d_top.sv` and `adv7513_init.sv` are later than the `.sof`. B was fitted
  with 392,217 back-annotated location assignments, A and D without, and the
  output is still identical.

| Id | Source (sha256 of the source file) | Tool and date | Design | Counted as |
|---|---|---|---|---|
| A | `/tmp/fitlab/fdtd2d/output_files/fdtd2d.sof` (`6a416e0e…`) → cpf | Quartus 25.1 fit + asm, 26 Nov 16:39 | fdtd2d (3e99f5d era), 31,659 ALMs, 2.96 Mbit RAM | **fit 1** |
| B | `/tmp/fitlab/base/output_files/fdtd2d.sof` (`f3cdadcf…`) → cpf | Quartus, 26 Nov 12:46, with back-annotated locations | same as A | same bits as A |
| D | `/tmp/fitlab/bt/hw/fdtd2d/output_files/fdtd2d.sof` (`e97e9c98…`) → cpf | Quartus, 27 Nov 00:49 | same as A | same bits as A |
| F | `hw/fdtd2d/output_files/fdtd2d.rbf` and 8 copies in `/tmp/fitlab` (`c96e4e94…`), compressed | Quartus cpf, 25 Nov 20:29 | A's placement and routing; differs from A only in 34 M10K bits (build-ID ROM), the JTAG usercode and compression | not independent |
| C | `/tmp/fitlab/e2e/hw/fdtd2d/output_files/fdtd2d.sof` (`4095f6ba…`) → cpf | Quartus, 26 Nov 22:11 | A plus the qfit test edits: pixel-clock counter on the probe, `vic_reg ^ 0x0F`, `cz[4] ^ 1` in the engines; 31,691 ALMs | **fit 2** |
| E | `hw/fdtd2d/output_files/fdtd2d.sof` (`82735975…`) → cpf; equals `hw/fdtd2d/build/qfit-base/base.rbf` (`70f734a0…`) | Quartus, 27 Nov 20:58 | working tree one hour before d204602 (source table, larger ROMs); 31,899 ALMs, 3.16 Mbit RAM | **fit 3** |
| H | `hw/hps_ddr/output_files/ddr_test.sof` (`aa6b1d80…`) → cpf; Hq = the compressed `ddr_test.rbf` (`c8574d29…`), the same fit | Quartus, 25 Nov 17:50 | ddr_test: different top level, 956 ALMs, own PLL, different pins, also uses `h2f_reset` | **fit 4** |
| calib1, calib_logic, calib_arith | `/tmp/fitlab/calib*/output_files/calib.rbf` (`79ca5450…`, `efe3f729…`, `8945c442…`) | Quartus, 26 Nov | random logic, no HPS, 17 pins | no-HPS baseline |

**`.qsys` checks:**
- A, B, C, D, E and H all use `soc_system.qsys` with sha256 `ca2b0ead…`.
  hps_ddr's copy is byte-identical to fdtd2d's, and the generated `soc_system`
  HDL is identical.
- In A, C, E and H the `soc_system u_soc (...)` port list is the same text,
  except that H connects `h2f_reset_reset_n`.
- `hps_isw_handoff/` is identical between the two projects.
- F's `.qsys` cannot be checked (the files from 25 Nov 20:29 are gone). Its
  periphery equals A's except for the option bits.

Not used as evidence:
- The 7.0 MB files written by qfit: `eco/e*/`, `edit1/2/out`, `rt_test.rbf`,
  `base/output_files/rt.rbf`, `bt/.../build/qfit/`. They patch fit A.
- `mistral/*.rbf`.

They were checked anyway: the shell set and the whole periphery are unchanged
in every qfit output (`results/shell_qfit_outputs.txt`).

**Independent same-`.qsys` fits: 4 (A, C, E, H), so 6 pairs.** A and C are
nearly the same RTL. Both are full refits, though: 3.97 M fabric-logic bits
and 2.01 M routing bits differ between them.

## 2. Method (`shellbits`)

`shellbits.cc` links Mistral (rev ebfc0dd) and assigns every configuration bit
to an owner. It walks Mistral's own tables the same way Mistral's readers do:
- block muxes: `cv-bmux.cc`, `bmux_val_read`, for all 26 block kinds and the
  option RAM
- routing muxes: `cv-rmux.cc`, `rmux_get_val`, for every rnode with a mux
  pattern
- programmable inverters: `cv-inv.cc`
- forced-1 bits

Mistral keeps these tables private, so they are opened with `#define private
public`; no Mistral or qfit code is changed. Ownership depends only on the die,
so one map serves every file.

Owners fall into five classes:
- (a) LAB, MLAB, M10K and DSP block muxes, including RAM contents
- (b) routing muxes; the ones whose destination is a periphery-block input are
  flagged
- (c) GPIO block muxes, and inverters on GPIO inputs
- (d) every other periphery block mux (HPS_CLOCKS, DQS16, DLL, TERM, LVL,
  SERPAR, FPLL, CMUX*, HMC, CBUF, …), inverters on non-GPIO periphery inputs,
  forced-1 bits and the option RAM
- (e) bits no owner covers

**Coverage check:**
- `roundtrip` loads each file and saves it again with Mistral (qfit's writer).
- `rawlost` maps every byte that does not come back to its place in the file.
- ddr_test comes back byte-exact.
- In A, C and E the only lost bits are the per-frame EDCRC and CRC16 words of
  512–576 CRAM frames. They are 32-frame runs at the M10K columns in use.
  Quartus and Mistral both write a non-zero EDCRC there, but different values.
- The header, the option RAM, every peripheral-RAM bit and every
  configuration-array bit come back exactly.

So the Mistral arrays (`oram`, `pram`, `cram`) carry everything in the file
except check words.

## 3. Class sizes

Positions per class. Of the CRAM, 7605 × (7024 − 32) is carried in the file;
rows 0–31 are not in the `.rbf`.

| Class | CRAM | PRAM | ORAM | Total |
|---|---:|---:|---:|---:|
| a: fabric logic | 10,194,480 | 0 | 0 | 10,194,480 |
| b: routing muxes | 12,984,560 | 0 | 0 | 12,984,560 |
| c: I/O | 3,559 | 19,306 | 0 | 22,865 |
| d: periphery | 8,459 | 67,723 | 145 | 76,327 |
| e: unattributed | 29,983,102 | 12,545 | 1,135 | 29,996,782 |

Ownership overlaps are small: 985 CRAM positions claimed by two class-a
owners, and 205 PRAM positions shared by the CMUXVR and CMUXVG views of one
block.

Set bits per file:

| File | a | b | c | d | e |
|---|---:|---:|---:|---:|---:|
| A | 4,891,122 | 1,209,172 | 2,970 | 6,525 | 1,277 |
| C | 4,891,700 | 1,200,493 | 2,970 | 6,525 | 1,277 |
| E | 5,095,979 | 1,215,601 | 2,970 | 6,521 | 1,277 |
| H | 386,379 | 37,699 | 2,827 | 6,398 | 1,053 |
| F | 4,891,112 | 1,209,172 | 2,970 | 6,523 | 1,276 |
| calib1 | 414,507 | 61,980 | 2,586 | 4,900 | 1,055 |

**Class e in detail.** 30 M CRAM positions belong to no owner, but in ten
bitstreams only one kind of them is ever set:
- **MLAB tile bit dx=43, dy=45: 224 set in A, C and E, 0 in H and the
  calibration designs.** In every MLAB tile of every file it equals
  `!RAM_DIS` (`results/mlabbit.txt`): an MLAB-memory-mode bit that Mistral does
  not name. It belongs with class a, and B2 has to set it.
- **PRAM chains 5 and 12: 60 set bits each,** at the same positions in every
  file, HPS or not.
- **Option RAM: about 933 set bits.** Strips 8–11 and 16–31 are all ones, as in
  Mistral's `oram_clear` defaults. Strip 5, bits 22–39, varies only among
  compressed files: it is `abaacd803f` in every uncompressed file, and
  `f9158d…`, `7aa7ed…`, `77c33d…` in F, calib1 and calib_logic. It looks like a
  field tied to the compressed stream.

**No HPS or DDR configuration sits in unattributed bits.** A vs calib1 and H vs
calib1 differ in class e only by the MLAB bit and option strip 5.

## 4. Differences between same-`.qsys` fits

Every owner in classes c and d, every inverter, and every routing mux into a
periphery input that differs anywhere in {A, C, E, H} is listed in
`results/shell_outside_ACEHF.txt`. The raw diffs are in
`results/diff_*_*.txt` and the per-input source/driver traces in
`results/portmux_ACEH.txt` and `results/ports_HPS.txt`.

### 4.1 A vs C vs E (same top level, pins and `.qsf`)

| Class | A–C | A–E | C–E |
|---|---:|---:|---:|
| c: I/O | 0 | 0 | 0 |
| d: periphery | 12 bits, one owner: `OPT.JTAG_ID` | 14, `OPT.JTAG_ID` | 16, `OPT.JTAG_ID` |
| e | 290, all MLAB bit 43.45 | 356, same | 346, same |
| routing muxes into periphery inputs that differ | 346 | 334 | 344 |

The periphery-input muxes are the only design-dependent periphery state.
`portmux` traces each one to its driving block in each file:

| Destination | Count | Driver in each file | Explained by |
|---|---:|---:|---|
| `HPS_FPGA2SDRAM(52,53)` `WR_DATA` | 256 | a LAB or MLAB flip-flop, a different one per fit | f2sdram write data from fabric registers |
| `HPS_FPGA2SDRAM(52,53)` `CMD_DATA` / `CMD_VALID` | 57 / 2 | LAB flip-flops | f2sdram address, burstcount and command from fabric |
| `HMC(25,0)` `IOINTADDRDOUT`, `BADOUT`, `CASNDOUT`, `RASNDOUT`, `WENDOUT`, `DQDOUT`, `DQSBDOUT` | 20 | LAB or MLAB flip-flops | HDMI pins AD10…AH6 (`HDMI_TX_D[*]`, `HDMI_TX_VS`, `HDMI_TX_DE`), reached through the bypass of the FPGA-side HMC. The HMC's own muxes are at default in every file; the HPS has its own SDRAM controller. |
| `GPIO(2..6,0)`, `GPIO(34,0)`, `GPIO(89,4/8/9)` `DATAOUT` | 17 | flip-flops; LED[3] (`GPIO(89,9)` pad 1) is driven by the PLL `LOCK0` in every fit | HDMI data/HS/I2C and LED pins |
| `GPIO(2,0)`, `GPIO(4,0)` `CLKOUT` (DCMUX) | 5 | `CMUXVG(42,0)` output 2 (the pixel clock) in every file; only default vs explicit selection changes | output-register clocking of HDMI pins |

`OPT.JTAG_ID` is the JTAG USERCODE. Quartus derives it from the design, so it
is expected to change.

The inverter on every HPS input is the same across A, C and E, and so is every
HPS_CLOCKS, DQS16, DLL, TERM, LVL, SERPAR, FPLL and CMUX bit.

### 4.2 A, C, E vs H (different top level, pins, PLL and signal subset; same `.qsys`)

Besides everything in 4.1 (all HDMI pins are undriven in H), these differ:

| Owner (coordinates) | What differs | Explained by |
|---|---|---|
| `FPLL(0,14)`, 34 muxes; `FPLL(0,0)`, 24 muxes; `CMUXVG(42,0)`, `CMUXHG(0,35)`, `CMUXHG(89,35)`; `RMUX` into `CMUX*:CLKIN` and `FPLL:FBCLK_IN_L0`; `INV FPLL:NRESET0` | each design has its own PLL in a different location | the fabric PLL and clock network (B4) |
| `GPIO(2..40,0)`, `GPIO(60,0)`, `GPIO(66,0)`, `GPIO(89,23)`, `GPIO(89,25)`; `DQS16(4,0)`, `(28,0)`, `(36,0)`, `(60,0)`, `(68,0)` (output register / OE settings); 56 `INV GPIO:OEIN`, 4 `INV GPIO:DATAOUT`; 4 `INV HMC:IOINT{DQ,DQSB}OE` | HDMI pins exist only in fdtd2d; the other pins differ between the `.qsf` files | user I/O from the `.qsf` |
| `RMUX CTRL(0,2):TDOUTAP` | the JTAG TDO driver is a different LAB | the SLD hub's placement |
| 16 × `INV HPS_FPGA2SDRAM:CMD_DATA` and 14 `RMUX` into `CMD_DATA` that differ only between fdtd2d and H. On Mistral's command block 1, bits 21–25, 27, 36, 37 and 39–41, and on block 0, bits 39–41: constant (inverter set, mux at default) in fdtd2d, driven by fabric in H. Block 0, bits 26–28: the other way round. | which command bits the RTL drives with signals and which with constants | the RTL's use of the f2sdram command word. **This is the "different subset of signals" case: the constant tie-offs on HPS data inputs depend on the design.** |
| `HPS_CLOCKS(51,80).RIGHT_CLOCK_SEL[0]`: A/C/E = 0x03 (same as the no-HPS designs), H = 0x02; one CRAM bit (4543,6900) | the f2sdram port clocks (`CMD_PORT_CLK_*`, `RD_CLK_*`, `WR_CLK_*`) enter through DCMUXes at (51,58..64), which are at default in every file. The clock choice is therefore made inside HPS_CLOCKS, whose mapping Mistral leaves undone ("GOUT/GIN/DCMUX mapping is done except for HPS_CLOCKS"). | **partly explained**: both designs clock the f2sdram ports from a fabric PLL output, on different clock lines. The value must come from the fitter's clock routing; its encoding is unknown. |

Nothing in the DDR3 I/O column, DLL, TERM, LVL or SERPAR differs between A
and H, and nothing in the HPS port constants (`CFG_*`, `HPS_BOOT`,
`HPS_DBG_APB`) differs either.

### 4.3 Not explained

1. `RIGHT_CLOCK_SEL` (above): the kind of difference is known, the encoding is
   not.
2. Option strip 5, bits 22–39: unattributed, and different between compressed
   files (F vs Hq vs calib*). In uncompressed files it is constant, and A vs F
   (the same fabric) differs there. It is not design-dependent in uncompressed
   output. The fix is to write uncompressed and copy the option RAM from the
   shell.

## 5. Which bits are the HPS/DDR configuration (vs the no-HPS designs)

A vs calib1 and H vs calib1 differ in the same periphery blocks, with the same
values, and A vs H shows none of them. These blocks are the HPS/DDR
configuration in the bitstream:

| Blocks | Content (examples) |
|---|---|
| GPIO at x=89, y=42..80: the 72 `HPS_DDR3_*` pins plus 2 `VREFB6*_HPS` pins | `IOCSR_STD`, `TERMINATION_MODE` = `RT_RS_DYNAMIC` / `RS_STATIC`, `TERMINATION_CONTROL`, `DRIVE_STRENGTH`, `USE_WEAK_PULLUP` |
| `DQS16(89,44)`, `(89,51)`, `(89,58)`, `(89,65)`, `(89,73)`, `(89,79)` | about 250 muxes each for the 4 DQ lanes; about 90 each for the two address/command groups (`INPUT_REG*_SEL`, `RB_*FIFO*`, `DQS_POSTAMBLE_*`, `OUTREG_*`) |
| `DLL(89,81)` | `DLL_INPUT=TB_PLL1`, `DELAY_CONTROL=BIT7`, `STATIC_DLL_SETTING=0x08`, … |
| `TERM(89,34)` | OCT calibration `CAL_MODE=RS_12_15V`, `RSMULT_2` |
| `SERPAR(89,42)`, `SERPAR(89,69)` | `ENSER_SELECT=BLOCK_0` |
| `LVL(17,0)`, `LVL(17,81)` | `DELAY_CLK_SEL=PLL`, clock gating off |
| HPS input ports tied to constants by programmable inverters | `HPS_FPGA2SDRAM(52,53)` `CFG_PORT_WIDTH` (8), `CFG_CPORT_TYPE` (10), `CFG_CPORT_RFIFO_MAP` / `CFG_CPORT_WFIFO_MAP` (18 + 18), `CFG_RFIFO_CPORT_MAP` / `CFG_WFIFO_CPORT_MAP` (16 + 12), `CFG_AXI_MM_SELECT` (6); `HPS_BOOT(52,74)` `BSEL`, `CSEL`; `HPS_DBG_APB(52,80)` `P_CLK_EN`, `DBG_APB_DISABLE` |

The f2sdram port configuration from the `.qsys` (port widths, command-port
types, FIFO maps) is therefore not a block mux. It is a set of HPS inputs whose
routing mux stays at default (undriven) and whose programmable inverter is
set. The SDRAM controller and PHY timing are not in the `.rbf`; the U-Boot SPL
loads them from `hps_isw_handoff`, which is identical between the two
projects.

## 6. Shell image definition (for H1 and the assembler)

**H1 records, and the assembler copies verbatim**, the values of these owners
(`in_shell()` in `shellbits.cc`):

1. GPIO per-pin muxes (the span-4 muxes, the `i` lines of Mistral's
   `gpio-mux.txt`) of every pin whose use in the shell fit's `.pin` file is
   `HPS_DDR3_*` or `*_HPS`. Also the per-block muxes (span 1, `g`) of every
   GPIO block that holds such a pin. On this board that is 74 pins in 24 GPIO
   blocks at x=89, y=42..80. No other used pin shares those blocks; check
   `other used pins` in the tool output.
2. Every mux of a DQS16 group that holds such a pin (`DQS16(89,y)` serves GPIO
   y−2..y+1): `DQS16(89,44)`, `(89,51)`, `(89,58)`, `(89,65)`, `(89,73)`,
   `(89,79)`.
3. `DLL(89,81)`, `TERM(89,34)`, `SERPAR(89,42)`, `SERPAR(89,69)`, `LVL(17,0)`,
   `LVL(17,81)`: all muxes.
4. The programmable inverter, and the routing mux, of every
   `HPS_FPGA2SDRAM:CFG_*` input and every `HPS_BOOT` and `HPS_DBG_APB` input.

**Size:** 7,439 owners, 2,290 CRAM bits and 12,243 PRAM bits.
`results/shell_bits.txt.gz` lists every bit with its value in A.
- **Differing bits across A, C, E, H and F: 0.** The result is the same when
  the pins come from ddr_test's `.pin` (`results/shell_Hpins.txt`).
- **Differing bits between A and calib1 within this set: 2,126.** The set is
  real configuration, not default bits.

**Recommended base for the assembler.** Besides the set above, take these from
the shell image too: all unattributed PRAM and option-RAM bits (constant in
every file), and the option RAM with `COMPRESSION_DIS=1`. Then overwrite
`JTAG_ID` if wanted.

**Generated by qcvFitter, never copied:**
- All of classes a and b, including the MLAB bit 43.45 (`= !RAM_DIS`).
- Routing into HPS inputs: `HPS_FPGA2SDRAM` `WR_DATA`, `CMD_DATA`,
  `CMD_VALID` (and `RD_READY`, `WR_*` if used); routing from HPS outputs
  (`readdata`, `waitrequest`, `readdatavalid`, `h2f_reset`) into the fabric.
- **Constant tie-offs on HPS data and command inputs.** Undriven inputs whose
  inverter is set to 1 depend on which bits the RTL drives (section 4.2), so
  H2 must emit them from the netlist's constants.
- `HPS_CLOCKS(51,80)` muxes, from the clock network carrying the `clk_clk`
  net. The encoding must still be learned; until then it is a known risk for
  H3.
- User I/O: GPIO, DQS16, DCMUX `CLKOUT` and inverters of `.qsf` pins outside
  the shell, including the HDMI pins behind the `HMC(25,0)` bypass. The HMC's
  muxes stay at default; its input inverters follow the pins.
- `FPLL`, `CMUX*`, `CTRL` routing.

**Outside the configuration arrays.** Layout from `cv-files.cc`, all
regenerated by Mistral's `rbf_save`, which is what qfit writes with:

| Part | Content | qfit/Mistral writer |
|---|---|---|
| bytes 0x00–0x7F | 0xFF preamble | written |
| 0x80–0x83 | `jjjj` sync | written |
| 0x84–0x123 | option RAM, 32 strips × 40 bits | written from `oram`; copy from the shell |
| 0x124–0x127 | 0x0000 + CRC16 of the option block | recomputed |
| rest of the first frame | 0xFF | written |
| PRAM: 43 frames of (227 + 2) × 4 bytes | 32 peripheral chains bit-interleaved; `2a c5 01` marker in the last frame; CRC16 per frame | written and recomputed |
| CRAM: 7605 frames of 916 bytes (40,408 + 7605 × 916 + 616 = 7,007,204, the uncompressed file size) | 224 header bits (`84 3e 01` first frame, `42 9f 00` last); data; EDCRC32 (0 in the no-EDCRC zones); CRC16 | written and recomputed. EDCRC differs from Quartus in the M10K columns. Harmless here: `CRC_ERROR_DETECTION_EN=0` in every file, and qfit's patched files of this kind ran on the board. |
| compression | nibble-mask scheme over the framed CRAM when `COMPRESSION_DIS=0` | Mistral can write it, but its end padding differs from Quartus (trailer 575 vs 616 bytes) and option strip 5 is not updated. **Write uncompressed.** |
| postamble | `ec 64` + zeros + CRC16; `ae fb` + 8 zeros + CRC16; 0xFF fill | written |

## 7. Untested

- **Only one fit (ddr_test) has a different HPS signal subset, pins and top
  level.** Its result is above: the shell is unchanged, and the differences are
  tie-offs and `RIGHT_CLOCK_SEL`.
- **No fit uses a different set of f2sdram ports, widths, bridges (h2f, lw
  h2f, f2h) or interrupts.** All of those need a `.qsys` change, which means
  re-recording anyway. But the shell list (section 6, item 4) only names
  `CFG_*`, `HPS_BOOT` and `HPS_DBG_APB`. Other HPS blocks (for example
  `HPS_HPS2FPGA`, `HPS_INTERRUPTS`) were at default in every file, and their
  constant ports were never seen.
- **No fit drives a `CFG_*` port from logic or leaves an f2sdram data port
  entirely unconnected.** Whether Quartus then changes the `CFG_*` constants is
  unknown.
- **No fit uses a non-DDR pin in a GPIO or DQS16 block shared with DDR3 pins**
  (for example `Y26` in GPIO(89,44)). The per-block GPIO muxes and DQS16 muxes
  in the shell would then also carry user I/O settings.
- **The meaning of `HPS_CLOCKS` `RIGHT_CLOCK_SEL` / `TOP_CLOCK_SEL` values.**
  Only two values were observed.
- **Nothing was loaded on the board.** No bitstream assembled as "fabric from
  one fit + shell from another" exists yet. Equality of the bits is shown; that
  such a stitched file brings DDR up is not.
- **Whether the HPS needs anything beyond these FPGA bits and the SPL handoff.**
  Not examined.
- **F's `.qsys` (25 Nov 20:29) cannot be checked.** F is not counted.
- **Class e still holds 12,545 PRAM and 1,135 option-RAM positions that Mistral
  cannot name.** Their set bits are constant across all ten bitstreams (HPS and
  no-HPS), so copying them from the shell is safe for these designs. What they
  do is unknown.

## 8. Reproduce

```
tools/qcvFitter/gates/G3/build.sh          # builds build/shellbits (cmake/gcc from nixpkgs; Mistral ebfc0dd)
tools/qcvFitter/gates/G3/run.sh /tmp/g3work
```

`run.sh` copies the inputs (section 1; path and sha256 of each in
`results/inputs.txt`), converts the `.sof` files with `quartus_cpf`, runs every
`shellbits` command and writes the summaries to `results/`. It takes about
3 minutes.

Single commands, run inside WORK/rbf:

```
shellbits classes A.rbf C.rbf E.rbf H.rbf calib1.rbf     # section 3
shellbits diff A.rbf C.rbf                               # section 4 (add 'all' for fabric owners)
shellbits portmux A.rbf C.rbf E.rbf H.rbf                # periphery-input muxes with drivers
shellbits ports HPS A.rbf C.rbf E.rbf H.rbf calib1.rbf   # HPS inputs: driver / constant / inverter
shellbits shell out.txt E.pin A.rbf C.rbf E.rbf H.rbf    # section 6
shellbits roundtrip|rawlost|unattr|opts|mlabbit ...
```

`results/rbf_sha256.txt` holds the sha256 of every converted `.rbf`.
Bitstreams are not committed.

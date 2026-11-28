# fdtd2d: 2D FDTD wave simulator on the DE10-Nano, live over HDMI

TMz FDTD (Ez, Hx, Hy) on grids up to 512×704 cells, held in the HPS's DDR3
and streamed through 32 chained step engines, shown at 1280×720 with Ez as
colour. A graded absorbing layer sits at the grid edges. KEY1 cycles through
five built-in scenes:

0. **Double slit** (256×256): a continuous plane wave (λ = 16 cells) hits a PEC wall with two slits.
1. **Grating** (256×256): the same plane wave hits a PEC wall with 8 slits (8
   cells open in every 24). Besides the straight-through zeroth order, the ±1
   orders leave at asin(16/24) ≈ 42° and fan apart; ±2 are evanescent.
2. **Grating 512** (512×512): 16 slits, which the 256 grid has no room for.
3. **Lens 512** (512×512): a biconvex n = 1.5 lens twice the size of `lens`, with
   its focus about 280 cells behind it, still inside the absorber.
4. **Phased array 512** (512×512): 16 point sources half a wavelength apart; the
   beam is half as wide as the 8-source array's.

Upload-only (from `make serve`): `lens`, `two_fibers` and `phased_array`. Every
scene has a *size* knob (128 to 512 in steps of 64), so any of them can run at
another grid size. Every grid row has its own source frequency and phase
(the source table, below): the *peak angle* slider steers a phased array's
beam with a per-row phase slope, and each *source block* (a run of rows with
source cells) can be given its own wavelength, phase and amplitude.

## How the grid streams through DDR

The DE10-Nano's only large memory is the HPS's 1 GB DDR3. The FPGA reaches it
through the HPS's FPGA-to-SDRAM bridge: one 256-bit read-only port and one
256-bit write-only port (`soc_system`, from `../hps_ddr/make_soc.tcl`). The
roles of DDR and on-chip memory are the reverse of before:

| | where |
|---|---|
| fields: 8 bytes per cell `{4'b0, Hy, Hx, Ez}` | DDR, `0x2000_0000` |
| material maps: 4 bits per cell, one region per slot | DDR, `0x2040_0000` + slot × 256 KB |
| display frames: 1 byte per cell `{class, code}`, 4 of them | DDR, `0x2060_0000` + n × 512 KB |
| one row of the stream per engine (3 delay lines) | M10K, 9 blocks per engine |
| read/write FIFOs, built-in maps (run-length ROM), sine/ramp/palette ROMs | M10K |

One **pass** reads the whole grid in raster order, 2 cells per clock, runs it
through **32 step engines** in a chain (`rtl/fdtd_engine.sv`), and writes it
back in place. Each engine does one full time step: the fused H + E update,
bit for bit as before (`scripts/model.py`). Its neighbours come from row
delay lines instead of field RAMs. So one trip through DDR runs up to 32 time
steps. Engines past the requested count pass the stream through unchanged,
so 1 or 4 steps per video frame still work. Each engine has 2 lanes with 3
multiplies per cell, 3 DSP blocks per engine when the fitter pairs the 18×18s.
The shared source generator (`rtl/fdtd_srcgen.sv`) adds 3 more (sine × ramp,
× slot amplitude, × row gain; its per-row `t × inc` is shift-and-add logic).
That is 99 DSP blocks fully packed, out of 112.
Quartus reports 112 used because it spreads pairs into blocks that are free
anyway; a build with 13 extra multipliers still fits.

Speed at the 74.25 MHz pixel clock: one pass takes about (NY + 32) × NX/2
clocks, so about 63,000 steps/s at 256×256 and 14,500 at 512×512, if DDR keeps
up. The stream needs about 2.5 GB/s of the DDR3's 3.2 GB/s peak.

DDR only works once HPS software has set up the SDRAM controller and released
the bridge's port resets. Nothing runs Linux here: the SD card holds U-Boot
(SPL + U-Boot, `nix/uboot-de10-nano.nix`), which sets up the DDR, loads
`fpga.rbf` from the card's FAT partition and runs `bridge enable`. The core
does not trust the order of events. After reset it writes a word to DDR and
reads it back until that works, then unpacks the built-in maps into their
slots, clears the fields and starts. LED4 lights once that's done; `make status`
shows the state and the probe retries.

Card setup (once, and again whenever the bitstream's HPS part changes):

```
make sdcard        # output_files/fdtd2d.rbf + U-Boot -> ../hps_ddr/sdcard.img
sudo dd if=../hps_ddr/sdcard.img of=/dev/sdX bs=4M conv=fsync status=progress
```

After that, `make program` over JTAG works as before (see *Reloading the
FPGA* below). The card only needs rebuilding when U-Boot changes, or to make
a new bitstream the power-on default.

Architecture diagram: [docs/architecture.html](docs/architecture.html)

## Controls

| Input | Function |
|---|---|
| KEY0 | restart (clear all fields) |
| KEY1 | next scene (also restarts) |
| SW1:0 | steps per video frame: 1, 4, 32, or unlimited (~63,000 steps/s at 256², ~14,500 at 512²) |
| SW2 | pause |
| SW3 | display gain ×4 (makes the weak diffracted waves easier to see) |
| LED0 | heartbeat (toggles every 16 steps) |
| LED1 | ADV7513 configured (all I²C bytes ACKed) |
| LED2 | monitor connected (hot-plug detect) |
| LED3 | pixel PLL locked |
| LED4 | DDR works and the built-in maps are loaded |

The host can take over SW3:0, upload scenes and change the source while the
simulation runs, and read the field back for a live view in the browser; see
[Live control](#live-control-over-jtag) and [Live view](#live-view).

## Build and run

From the repo root, run `nix develop` (or let direnv load it: `direnv allow` once in the repo root, then it loads on every `cd`), then from this directory:

```
make test      # Verilator run, bit-exact compare against scripts/model.py (STEPS=600, SCENE=0..4)
make test-live # same, with scene uploads/swaps/parameter changes sent mid-run through the JTAG receiver (800 steps)
make sdcard    # SD card image: U-Boot + output_files/fdtd2d.rbf (see "How the grid streams through DDR")
make build     # Quartus compile (skips the fitter if only ROM contents changed, see below)
make fit       # Quartus compile with the full fitter, always
make program   # load over JTAG (volatile)
make status    # read the on-chip status probe over JTAG
make turbo TURBO=1   # unlimited steps via a JTAG bit (TURBO=0 hands control back to SW1:0)
make serve     # web UI on http://localhost:8000 for live scene/parameter changes (SERVE_ARGS=--dry-run without a board)
```

### Layout-only rebuilds skip the fitter

The scene layout (`gen/mat_map`), source waveform, ramp and colormap are ROM
contents. Quartus reads them from `gen/*.mif` (`ram_init_file`); Verilator reads
`gen/*.hex`. The dev shell puts a wrapper in front of `quartus_sh` (see
`flake.nix`). If nothing but `.mif` files changed since the last full compile, it
skips synthesis and the fitter and runs `quartus_cdb --update_mif` + `quartus_asm`
on the existing fit. That takes under a minute instead of about 7.5 minutes. Placement
and timing are unchanged, so the previous timing results still apply. The
wrapper prints a warning naming the changed files. Run `make fit` to rerun the
fitter anyway.

Changes that touch logic still take the full flow automatically. That includes the
source amplitude (`src_amp`) and the number of scenes, which live in
`gen/fdtd_pkg.sv`, plus any RTL, `.qsf` or `.sdc` edit. The material table
(`params.material_table()`) is a ROM (`gen/mat_lut.mif`) loaded at reset, so it
takes the no-fitter path too.
The wrapper only sees command-line builds. If the `.sof` was rebuilt some other
way, such as from the Quartus GUI, the next `make build` notices and does a full fit.

## Layout

- `scripts/params.py`: shared constants (grid, fixed point, materials, absorber, source waveform)
- `scripts/scenes/`: one module per scene layout (`double_slit.py`, `grating.py`, `lens.py`, `two_fibers.py`, `phased_array.py`)
- `scripts/gen_tables.py`: writes the ROM images (`gen/*.hex` for Verilator, `gen/*.mif` for Quartus) and `gen/fdtd_pkg.sv`
- `scripts/model.py`: bit-exact NumPy model of the hardware arithmetic
- `scripts/dispersion.py`: numerical dispersion of the Yee grid (speed error by wavelength, medium and S) behind the server's warnings
- `rtl/fdtd_core.sv`: pass controller, DDR probe, map loader, stream reader/writer, the engine chain, display frames
- `rtl/fdtd_engine.sv`: one time step (fused H + E update) on a 2-cell-wide raster stream
- `rtl/fdtd_srcgen.sv`: source values for all 32 engines from one shared pipeline (per-row source table, phase accumulators)
- `rtl/fifo.sv`: stream FIFOs, delay lines, dual-clock RAM
- `rtl/video.sv`: 720p timing, row fetch from the DDR display frame, palette
- `rtl/adv7513_init.sv`: HDMI transmitter setup and status polling over I²C
- `rtl/fdtd2d_top.sv`: board top (PLL, controls, LEDs, JTAG status probe)
- `rtl/host_if.sv`: host link (Virtual JTAG frame receiver, register file, map writes)
- `rtl/snap.sv`: live view (second Virtual JTAG node: display frames read back from DDR by the host)
- `sim/ddr_model.sv`: the two FPGA-to-SDRAM ports for Verilator, with random waitrequest and latency
- `../hps_ddr/`: HPS system (`make_soc.tcl`), a standalone DDR test design, and the SD card image script
- `scripts/hostproto.py`: host-link frame encoder, shared by the Verilator test and the web UI
- `../../tools/fdtd2d-server/`: the web UI (`server.py`, `web/`, `host_jtag.tcl`)
- `scripts/build_id.py`: bitstream fingerprint (gen/build_id.mif), used by the server to decide whether to reload the .sof
- `scripts/live_scenario.py`: the mid-run host-link test played by `make test-live`
- `sim/`: Verilator testbench (fields, a captured video frame and snapshots read through the JTAG node) and the I²C testbench

Each scene is a module in `scripts/scenes/` with a `NAME`, a default source
amplitude (`SRC_AMP`), integer layout knobs (`PARAMS`) and a `build(**params)`
that returns the map. `SCENES` in `scripts/scenes/__init__.py` lists the
built-in ones, baked into the bitstream in KEY1 order; `ALL` adds the scenes
that are only uploaded at run time (`lens`, `two_fibers`, `phased_array`). The
built-in maps are run-length coded into one ROM (`gen/map_rle`, cells that
match the default absorber frame cost nothing), which the core unpacks into
the DDR slots at reset. Each cell is a 4-bit ID: 0 vacuum, 1 PEC, 2
source, 3–6 glass filling ¼, ½, ¾ and all of the cell, 7–15 absorber levels.
The partial glass levels anti-alias curved surfaces: `params.glass_id(f)` maps
the fraction of a cell inside the glass to the nearest level, with
eps = 1 + f·(eps_glass − 1). That plain area average is the right one because
Ez runs parallel to every surface. `scenes/lens.py` uses it (`smooth = 0` gives
the old staircase). To add a built-in scene, write a
module, append it to `SCENES`, then run `make test build program`; to add an
upload-only one, append it to `ALL` and restart the server.

## Live control over JTAG

Each slot (one per built-in scene) has a material map region in DDR and its
own grid size. A Virtual JTAG node (`rtl/host_if.sv`) receives 288-bit frames
over the USB-Blaster: map words (64 cells each, written straight to DDR), and
registers for the running slot, per-slot size (`DIMS`) and source amplitude,
the per-row source table, restart and a SW3:0 override. Scene, amplitude and
source changes take effect between two passes, so the server writes a new layout into
another slot and then swaps: the fields carry on into the new geometry with
no tearing. Swapping to a slot of a different size restarts the fields.
Writing the running slot in place ("Edit running slot") is also allowed; that
one pass may see a mix of old and new words.

Source table (`SRC`, registers 256+, host-link version 8; it replaces
`PHASE_INC` and `PHASE_ROW`): every grid row y has a phase step `inc[y]`
(its frequency: `2³² · S / λ`), a 16-bit phase offset `off[y]` and a gain
`gain[y]` (1.0 = 4096, up to ×16, multiplied after the slot's amplitude and
saturated to the field width: one more DSP block). Source cells in row y run
at `acc[y] + off[y] · 2¹⁶`, where the accumulator `acc[y]` is 0 after a
clear and gains `inc[y]` every time step, so retuning a row continues its
wave instead of jumping. The table has two banks, 4 rows per 256-bit word
(M10K): the host writes every row into the back bank and commits
(`SRC_COMMIT`, `hostproto.src_frames`), and the banks swap between passes.
The accumulators live in two more M10K banks. A pass reads `acc[y]` from one
bank, gives engine t the phase `acc[y] + t · inc[y] + off[y]` (5 shifted adds,
no DSP), and when it serves the pass's last engine writes `acc[y] + k · inc[y]`
into the other bank; the core swaps them after the pass. That engine is the
furthest behind, so nothing reads the row again in that pass.

The server groups the running map's source rows into blocks (runs of adjacent
rows with source cells). Each block can have its own wavelength, phase and
amplitude factor (longer waves radiate more strongly from the same drive);
the other rows use the global wavelength, and the peak angle θ adds
`−360° · sin θ · y / λ[y]` to row y. It also checks every wavelength in use
for numerical dispersion (`scripts/dispersion.py`): the 2D Yee dispersion
relation is solved from the Courant number `S` and the cells per wavelength,
in vacuum and in the densest glass on the map, rather than assuming the
current steps. The page shows a warning, without blocking anything, when the
worst-direction speed error passes the level of 12 cells per wavelength at
S = 0.5 (0.88%). `python3 scripts/dispersion.py 8 16 64` prints the numbers.

`make serve` starts the web UI in [`tools/fdtd2d-server`](../../tools/fdtd2d-server): pick any scene, move its knobs (the
preview updates as you go), then *Swap in live*, *Swap in + restart* or *Edit
running slot*. Only words that differ from what the slot already holds are
sent, plus the slot's `DIMS` when the size changes. The Source and Run panels change the wavelength, source blocks, amplitude, steps per
frame, pause and gain immediately. The server keeps one `quartus_stp` child
open and locks the cable only per command, so `make status` still works
alongside it.

The server also looks after the board connection. It waits for the
USB-Blaster, and if the FPGA is not running `output_files/fdtd2d.sof` it
loads the file (about 4 s) before connecting. That covers a power cycle (no
host-link node) and a stale or different bitstream. To tell the two builds
apart, `scripts/build_id.py` hashes every bitstream input into a 32-bit build
ID. The ID sits in a one-word ROM (`gen/build_id.mif`, so a scene-only
rebuild still skips the fitter), is reported in the JTAG status word, and
`make build` copies it to `output_files/fdtd2d.build_id`. A `make build` that
finishes while the server runs is loaded too. If a disconnected board comes
back, the server picks it up again. The page shows the connection state, with
a *Load bitstream* button when the server won't load the file on its own:
under `SERVE_ARGS=--no-program`, or when the board still doesn't match after
one load.

What each material ID *means* (its coefficients, flags and display class) is
data too. Every lane keeps its own copy of the 16-entry table in MLABs, in two
banks: the host writes all 16 entries into the back bank and commits, and the
banks swap between two passes (`hostproto.mat_frames`). At reset a loader
copies `gen/mat_lut` into both banks. The server sends `params.material_table()`
when it connects and with each scene upload whenever it differs from what the
board holds. So after editing a material in `params.py`, restart the server
instead of rebuilding. Frame and register formats: `rtl/host_if.sv` and
`scripts/hostproto.py`. `make test-live` plays `scripts/live_scenario.py`
(clear, full upload + live swap, amplitude, wavelength, partial in-place edit,
upload to the idle slot, swap, material table swaps, a phased array at two
wavelengths, steered, then retuned mid-run with an uncommitted table in
between, a 384×384 upload and swap) through the real JTAG shift register in
Verilator and checks the fields bit for bit against the model (row gains,
one of them saturating, included), at step 716 with long DDR stalls
(`+ddr_stalls`: the engines must take each row's source value even when the
chain stalls on a row's first word, which the board's bridge does)
(before the size change clears the fields) and at step 800.

## Live view

`make serve`'s page shows Ez as it runs (`SERVE_ARGS=--live-fps N`). Every
pass writes a display frame to DDR: one byte per cell, the 2-bit class (PEC,
absorber, glass) and a 6-bit code companded in the colormap's sqrt space
(`params.snap_code`, so even |v| = 1 keeps its own level). The HDMI output
draws the same bytes through the same palette (`params.snap_palette`). Four
frames rotate: the newest finished one, one the video shows, one the
snapshot node holds, and the one being written, so no reader ever waits for
the core and no picture mixes two passes.

A second Virtual JTAG node (`rtl/snap.sv`) does the readback:

1. A short scan with IR 2 pins the newest frame and starts prefetching it
   from DDR into a 64-beat ring.
2. A READ scan (IR 1) shifts out a 256-bit header (magic, sequence number,
   step counter, slot, map-write counter, NX, NY) and then NX × NY bytes:
   ~22 ms at 256×256 and ~90 ms at 512×512 at the USB-Blaster II's 24 MHz TCK,
   so up to ~40 and ~11 frames/s.

Each frame is one whole pass (up to 32 steps), and taking one costs the
simulation nothing. JTAG is the limit: the USB-Blaster II moves ~23 Mbit/s,
so a full 512×512 frame (2.1 Mbit) takes 91 ms, about 11 frames/s. IR 3
requests the frame at half resolution (every second cell of every second
row, a quarter of the bits), and the server uses that for any grid larger
than 256×256 (`SERVE_ARGS=--live-res full|half|auto`). That reaches the 30
frames/s target at 512×512; HDMI always shows full resolution.

**Reloading the FPGA.** JTAG configuration never completes (CONF_DONE stays
low) while the FPGA-to-SDRAM bridge ports are out of reset. So U-Boot does not
just enable the bridge once: after loading `fpga.rbf` it loops every 10 ms on
the FPGA Manager's mode. When a reconfiguration starts (the FPGA leaves user
mode) it puts the ports back in reset, and once the new design runs it
enables the bridge again. `make program`, and the server's automatic reload,
just work; the core's DDR probe sees the ports come back a few ms after
configuration. The UART shows "FPGA reconfiguring: f2sdram ports held in
reset" / "FPGA in user mode: bridge enabled" each time. `make test` reads frames back through the node in
Verilator, one of them while passes run back to back, and checks them byte
for byte against the model.

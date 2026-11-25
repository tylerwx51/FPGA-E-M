# fdtd2d: 2D FDTD wave simulator on the DE10-Nano, live over HDMI

256×256 TMz FDTD grid (Ez, Hx, Hy) held entirely in M10K, updated 64 cells
per clock with the H and E updates fused into one pass (about 71,100 time steps/s), shown at 1280×720 with Ez as colour. A graded absorbing layer sits at the grid
edges. KEY1 switches between two scenes:

0. **Double slit**: a continuous plane wave (λ = 16 cells) hits a PEC wall with two slits.
1. **Grating**: the same plane wave hits a PEC wall with 8 slits (8 cells open
   in every 24). Besides the straight-through zeroth order, the ±1 orders leave
   at asin(16/24) ≈ 42° and fan apart across the grid; ±2 are evanescent. More
   slits don't fit: at λ = 16 these 8 already span 176 of the 208 rows inside
   the absorber, and a shorter wavelength has too few cells per wave. Glass
   (IDs 3–6, teal tint) is still supported; `scripts/scenes/two_fibers.py`
   holds the old two-fiber layout (not built in; upload it from `make serve`).

Also upload-only: **phased array** (`scripts/scenes/phased_array.py`), with
eight point sources half a wavelength apart in one column. The *peak angle* slider
in `make serve` gives each grid row its own source phase
(`phase + y · PHASE_ROW`). That tilts where the eight wavelets add up, so the
beam swings to the chosen angle (within about 1° in the model, from −80° to +80°).

Architecture diagram: [docs/architecture.html](docs/architecture.html)

## Controls

| Input | Function |
|---|---|
| KEY0 | restart (clear all fields) |
| KEY1 | next scene (also restarts) |
| SW1:0 | steps per video frame: 1, 4, 32, or unlimited (~71,100 steps/s) |
| SW2 | pause |
| SW3 | display gain ×4 (makes the weak diffracted waves easier to see) |
| LED0 | heartbeat (toggles every 16 steps) |
| LED1 | ADV7513 configured (all I²C bytes ACKed) |
| LED2 | monitor connected (hot-plug detect) |
| LED3 | pixel PLL locked |

The host can take over SW3:0, upload scenes and change the source while the
simulation runs, and read the field back for a live view in the browser; see
[Live control](#live-control-over-jtag) and [Live view](#live-view).

## Build and run

From the repo root, run `nix develop` (or let direnv load it: `direnv allow` once in the repo root, then it loads on every `cd`), then from this directory:

```
make test      # Verilator run, bit-exact compare against scripts/model.py (STEPS=600, SCENE=0|1)
make test-live # same, with scene uploads/swaps/parameter changes sent mid-run through the JTAG receiver (800 steps)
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
- `rtl/fdtd_core.sv`: controller, H/E streaming passes, source generator
- `rtl/video.sv`: 720p timing, display buffer read, colormap
- `rtl/adv7513_init.sv`: HDMI transmitter setup and status polling over I²C
- `rtl/fdtd2d_top.sv`: board top (PLL, controls, LEDs, JTAG status probe)
- `rtl/host_if.sv`: host link (Virtual JTAG frame receiver, register file, map writes)
- `rtl/snap.sv`: live view (second Virtual JTAG node: field snapshots read back by the host)
- `scripts/hostproto.py`: host-link frame encoder, shared by the Verilator test and the web UI
- `../../tools/fdtd2d-server/`: the web UI (`server.py`, `web/`, `host_jtag.tcl`)
- `scripts/build_id.py`: bitstream fingerprint (gen/build_id.mif), used by the server to decide whether to reload the .sof
- `scripts/live_scenario.py`: the mid-run host-link test played by `make test-live`
- `sim/`: Verilator testbench (fields, a captured video frame and snapshots read through the JTAG node) and the I²C testbench

Each scene is a module in `scripts/scenes/` with a `NAME`, a default source
amplitude (`SRC_AMP`), integer layout knobs (`PARAMS`) and a `build(**params)`
that returns the map. `SCENES` in `scripts/scenes/__init__.py` lists the
built-in ones, baked into the bitstream in KEY1 order; `ALL` adds the scenes
that are only uploaded at run time (`lens`, `two_fibers`, `phased_array`). All slot maps sit
back to back in one M10K RAM. Each cell is a 4-bit ID: 0 vacuum, 1 PEC, 2
source, 3–6 glass filling ¼, ½, ¾ and all of the cell, 7–15 absorber levels.
The partial glass levels anti-alias curved surfaces: `params.glass_id(f)` maps
the fraction of a cell inside the glass to the nearest level, with
eps = 1 + f·(eps_glass − 1). That plain area average is the right one because
Ez runs parallel to every surface. `scenes/lens.py` uses it (`smooth = 0` gives
the old staircase). To add a built-in scene, write a
module, append it to `SCENES`, then run `make test build program`; to add an
upload-only one, append it to `ALL` and restart the server.

## Live control over JTAG

The material map is a RAM with a write port: 2 slots × 1024 words × 64 cells
(the same 52 M10K blocks the ROM took). A Virtual JTAG node
(`rtl/host_if.sv`) receives 272-bit frames over the USB-Blaster: map words,
and registers for the running slot, per-slot source amplitude, source phase
step (wavelength), a per-row source phase offset (beam steering), restart and a
SW3:0 override. Scene, amplitude and phase
changes take effect between two time steps, so the server writes a new layout
into the idle slot and then swaps: the fields carry on into the new geometry
with no tearing. Writing the running slot in place ("Edit running slot") is
also allowed; that one step may see a mix of old and new words.

Steering (`PHASE_ROW`, register 5, host-link version 6): source cells in grid
row y run at phase `phase + y · PHASE_ROW` instead of all sharing one phase.
The core works out a row's phase a few cycles ahead of the word that needs it,
with a shift-and-add in logic because no DSP blocks are left. The phase then
goes through the same sine ROM and two multiplies as before, so `PHASE_ROW = 0`
gives exactly the old source. The server turns an angle θ into
`PHASE_ROW = −360° · sin θ / λ` per row, and sends it again when the wavelength
changes.

`make serve` starts the web UI in [`tools/fdtd2d-server`](../../tools/fdtd2d-server): pick any scene, move its knobs (the
preview updates as you go), then *Swap in live*, *Swap in + restart* or *Edit
running slot*. Only words that differ from what the slot already holds are
sent. The Source and Run panels change the wavelength, amplitude, steps per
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
banks swap between two time steps (`hostproto.mat_frames`). At reset a loader
copies `gen/mat_lut` into both banks. The server sends `params.material_table()`
when it connects and with each scene upload whenever it differs from what the
board holds. So after editing a material in `params.py`, restart the server
instead of rebuilding. Frame and register formats: `rtl/host_if.sv` and
`scripts/hostproto.py`. `make test-live` plays `scripts/live_scenario.py`
(clear, full upload + live swap, amplitude, wavelength, partial in-place edit,
upload to the idle slot, swap, material table swaps, a steered phased array) through the real JTAG
shift register in Verilator and checks the fields bit for bit against the model.

## Live view

`make serve`'s page shows Ez as it runs, at 30 frames/s (`SERVE_ARGS=--live-fps N`;
the cable tops out around 45). Each frame is one whole time step.
A second Virtual JTAG node (`rtl/snap.sv`) does the readback:

1. The server shifts a short scan with IR 2. Its Capture-DR asks the clk side
   for a snapshot. The snapshot block holds the core at the next step boundary
   (`step_req` and `clear_req` are gated) and copies the display buffer's 1024
   words into a 1024 × 384 snapshot RAM. It reads them through the buffer's
   core-side port, which is free while the core idles. That costs ~14 µs per
   frame, about 0.04% of the steps at full speed. Each 8-bit display value is
   stored as a 6-bit code, companded in the colormap's sqrt space
   (`params.snap_code`), so even |v| = 1 keeps its own level.
2. A READ scan (IR 1) shifts out a header word (magic, sequence number, busy,
   step counter, running slot, map-write counter) and then the 393,216 data
   bits, ~17 ms at the USB-Blaster II's 24 MHz TCK.

The cell classes (PEC, absorber, glass) come from the same buffer. An IR 3
request copies them instead, and the server asks for one only when the header
shows the slot or the map changed, or the step counter went backwards (a
clear). The page draws `{class, code}` through the palette from
`params.snap_palette`, which uses the same colour rules as `rtl/video.sv`.

The snapshot RAM uses 39 M10K, which brings the design to 544 of 553. To free
that space, the display buffer became a true dual-port RAM (`ram_tdp`): the
snapshot shares the core's write port instead of needing a buffer copy of its
own. The host-link version went to 4, so the server reloads an older
bitstream. `make test` also reads snapshots back through the node in
Verilator, one of them taken while the core runs back to back. It checks each
one against the model's display values.

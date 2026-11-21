# fdtd2d: 2D FDTD double slit on the DE10-Nano, live over HDMI

256×256 TMz FDTD grid (Ez, Hx, Hy) held entirely in M10K, updated 64 cells
per clock with the H and E updates fused into one pass (about 71,100 time steps/s), shown at 1280×720 with Ez as colour. The first scene is a double
slit: a continuous plane wave (λ = 16 cells) hits a PEC wall with two slits.
A graded absorbing layer sits at the grid edges.

Architecture diagram: [docs/architecture.html](docs/architecture.html)

## Controls

| Input | Function |
|---|---|
| KEY0 | restart (clear all fields) |
| SW1:0 | steps per video frame: 1, 4, 32, or unlimited (~71,100 steps/s) |
| SW2 | pause |
| SW3 | display gain ×4 (makes the weak diffracted waves easier to see) |
| LED0 | heartbeat (toggles every 16 steps) |
| LED1 | ADV7513 configured (all I²C bytes ACKed) |
| LED2 | monitor connected (hot-plug detect) |
| LED3 | pixel PLL locked |

## Build and run

From the repo root, run `nix develop`, then from this directory:

```
make test      # Verilator run, bit-exact compare against scripts/model.py (STEPS=600)
make build     # Quartus compile
make program   # load over JTAG (volatile)
make status    # read the on-chip status probe over JTAG
make turbo TURBO=1   # unlimited steps via a JTAG bit (TURBO=0 hands control back to SW1:0)
```

## Layout

- `scripts/params.py`: every constant (grid, fixed point, materials, geometry, source)
- `scripts/gen_tables.py`: writes `gen/*.hex` ROM images and `gen/fdtd_pkg.sv`
- `scripts/model.py`: bit-exact NumPy model of the hardware arithmetic
- `rtl/fdtd_core.sv`: controller, H/E streaming passes, source generator
- `rtl/video.sv`: 720p timing, display buffer read, colormap
- `rtl/adv7513_init.sv`: HDMI transmitter setup and status polling over I²C
- `rtl/fdtd2d_top.sv`: board top (PLL, controls, LEDs, JTAG status probe)
- `sim/`: Verilator testbench (fields plus a captured video frame) and the I²C testbench

To change the scene, edit `material_map()` in `scripts/params.py`. Each cell is
a 4-bit ID: 0 vacuum, 1 PEC, 2 source, 3 glass, 4–15 absorber levels. Then run
`make test build program`.

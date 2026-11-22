# fdtd2d control server

Web UI for the FDTD simulator in [`hw/fdtd2d`](../../hw/fdtd2d). It runs on
the machine the DE10-Nano's USB-Blaster is plugged into. From the page you can
watch the field live (30 frames/s read back over JTAG), pick a scene, tune its
layout and the source, and push the result to the board while the simulation
runs.

```sh
nix develop            # from the repo root (or let direnv do it)
cd tools/fdtd2d-server
python3 server.py --port 8000          # then open http://localhost:8000/
python3 server.py --dry-run            # no board: a stand-in link
python3 server.py --no-program         # never load the bitstream on its own
python3 server.py --live-fps 20        # live view rate (default 30, the cable allows ~45)
```

`make serve` from `hw/fdtd2d` does the same (`PORT=…`, `SERVE_ARGS=…`).

The server waits for the board and loads `hw/fdtd2d/output_files/fdtd2d.sof`
whenever the FPGA isn't running it: after a power cycle, or when the build ID
the board reports differs from the one `make build` recorded. It does the
same when a `make build` finishes while it runs, and reconnects to a board
that was unplugged and comes back.

The live view only reads from the board while a page is open. See
[Live view](../../hw/fdtd2d/README.md#live-view) for the hardware side. The
`/api/live` stream format is documented on `Live` in `server.py`.

| File | |
|---|---|
| `server.py` | HTTP server, board connection supervisor, scene uploads, live view (`/api/live`) |
| `host_jtag.tcl` | `quartus_stp` bridge to the Virtual JTAG node, driven through named pipes in `.run/` |
| `web/index.html` | the page |

Shared with the hardware build and tests, in `hw/fdtd2d/scripts`:
- `hostproto.py`: frame format
- `scenes/`: layouts
- `params.py`: grid and source parameters
- `build_id.py`: the bitstream fingerprint

"""Compare the Verilator run against the reference model, bit for bit.

usage: python3 compare.py <steps> [bright] [scene] [events]
With an events file (see sim/tb.cpp) the model applies the same host frames
at the same steps. Reads build/sim_fields.hex (the DDR model's field region)
and build/sim_frame.ppm, writes build/model_frame.png and build/sim_frame.png.
Also checks the display frames the testbench read back through rtl/snap.sv
(build/sim_snap*.bin) against the model's display bytes. Exit status 1 on
mismatch.
"""
import os
import sys

import numpy as np
from PIL import Image

import hostproto as H
import model
import params as P
import scenes

BUILD = "../build"


def load_fields(nx, ny):
    """$writememh of the field region: 256-bit words of 4 cells, cell i at
    bits [64i +: 64] = {4'b0, Hy, Hx, Ez} -> (ez, hx, hy) arrays, ny x nx."""
    mask = (1 << P.FIELD_W) - 1
    cells = []
    for line in open(f"{BUILD}/sim_fields.hex"):
        line = line.strip()
        if not line or line.startswith("//"):
            continue
        word = int(line, 16)
        cells.extend((word >> (64 * i)) & ((1 << 64) - 1) for i in range(4))
    raw = np.array(cells[:nx * ny], dtype=np.uint64)
    out = []
    for k in range(3):
        v = ((raw >> np.uint64(20 * k)) & np.uint64(mask)).astype(np.int64)
        v = np.where(v >= 1 << (P.FIELD_W - 1), v - (1 << P.FIELD_W), v)
        out.append(v.reshape(ny, nx))
    return out


def load_snapshot(path):
    """READ scan bytes -> (header, ny x nx display bytes)."""
    hdr, body = H.split_snapshot(open(path, "rb").read())
    return hdr, np.frombuffer(body, dtype=np.uint8).astype(np.int64).reshape(hdr["ny"], hdr["nx"])


def check_snapshot(path, disp, what, want_step):
    hdr, got = load_snapshot(path)
    if hdr["half"]:
        disp = disp[::2, ::2]
    ok = hdr["magic"] == H.SNAP_MAGIC and hdr["step_count"] == want_step and got.shape == disp.shape
    if hdr["step_count"] != want_step:
        print(f"{what}: header step {hdr['step_count']}, expected {want_step}")
    if got.shape != disp.shape:
        print(f"{what}: {got.shape[1]} x {got.shape[0]}, expected {disp.shape[1]} x {disp.shape[0]}")
        return False
    bad = np.argwhere(got != disp)
    if len(bad):
        y, x = bad[0]
        print(f"{what}: {len(bad)} mismatches, first at y={y} x={x}: sim={got[y, x]:02x} model={disp[y, x]:02x}")
        ok = False
    elif ok:
        print(f"{what}: match (step {want_step}, {hdr['nx']} x {hdr['ny']})")
    return ok


def main():
    steps = int(sys.argv[1])
    bright = len(sys.argv) > 2 and sys.argv[2] != "0"
    scene = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    print(f"scene {scene}: {scenes.SCENES[scene].NAME}")
    events = {}
    if len(sys.argv) > 4:
        for line in open(sys.argv[4]):
            parts = line.split()
            if len(parts) == 2 and not line.startswith("#"):
                events.setdefault(int(parts[0]), []).append(int(parts[1], 16))
        print(f"events: {sum(map(len, events.values()))} host frames at steps {sorted(events)}")
    shift = P.DISP_SHIFT[1 if bright else 0]
    run_snap = f"{BUILD}/sim_snap_run.bin"
    run_step = load_snapshot(run_snap)[0]["step_count"] if os.path.exists(run_snap) else None
    if run_step is not None and events:
        run_step = None
    run_disp = None
    m = model.Model(scene)
    for n in range(steps + 1):
        for f in events.get(n, []):
            m.apply(f)
        if n == run_step:
            run_disp = m.display_bytes(shift)
        if n < steps:
            m.step()

    ok = True
    for name, sim in zip(("ez", "hx", "hy"), load_fields(m.nx, m.ny)):
        ref = getattr(m, name)
        bad = np.argwhere(sim != ref)
        if len(bad):
            ok = False
            y, x = bad[0]
            print(f"{name}: {len(bad)} mismatches, first at y={y} x={x}: sim={sim[y, x]} model={ref[y, x]}")
        else:
            print(f"{name}: match ({np.abs(ref).max()} peak)")

    disp = m.display_bytes(shift)
    ok &= check_snapshot(f"{BUILD}/sim_snap.bin", disp, "snapshot", m.n)
    ok &= check_snapshot(f"{BUILD}/sim_snap_half.bin", disp, "snapshot half-res", m.n)
    if run_step is not None:
        ok &= run_disp is not None and check_snapshot(run_snap, run_disp, "snapshot mid-run", run_step)

    # Frame: the grid region must equal the model render.
    frame = np.array(Image.open(f"{BUILD}/sim_frame.ppm"))
    Image.fromarray(frame).save(f"{BUILD}/sim_frame.png")
    ref = model.render(disp)
    h, w = ref.shape[:2]
    x0, y0 = (1280 - w) // 2, (720 - h) // 2
    Image.fromarray(ref).save(f"{BUILD}/model_frame.png")
    got = frame[y0:y0 + h, x0:x0 + w]
    diff = np.argwhere((got != ref).any(axis=2))
    if len(diff):
        ok = False
        y, x = diff[0]
        print(f"frame: {len(diff)} pixel mismatches, first at ({x},{y}): sim={got[y, x]} model={ref[y, x]}")
    else:
        print("frame: grid region matches model render")
    print("PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()

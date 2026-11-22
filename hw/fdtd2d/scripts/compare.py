"""Compare the Verilator run against the reference model, bit for bit.

usage: python3 compare.py <steps> [bright] [scene] [events]
With an events file (see sim/tb.cpp) the model applies the same host frames
at the same steps. Reads build/sim_{ez,hx,hy}.hex and build/sim_frame.ppm, writes
build/model_frame.png and build/sim_frame.png. Also checks the snapshots the
testbench read back through rtl/snap.sv (build/sim_snap_*.bin) against the
model's display values. Exit status 1 on mismatch.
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


def load_field(name):
    """$writememh of WORDS x (LANES*20)-bit words -> N x N signed array."""
    mask = (1 << P.FIELD_W) - 1
    cells = []
    for line in open(f"{BUILD}/sim_{name}.hex"):
        line = line.strip()
        if not line or line.startswith("//"):
            continue
        word = int(line, 16)
        cells.extend((word >> (l * P.FIELD_W)) & mask for l in range(P.LANES))
    raw = np.array(cells, dtype=np.int64)
    raw = np.where(raw >= 1 << (P.FIELD_W - 1), raw - (1 << P.FIELD_W), raw)
    return raw.reshape(P.N, P.N)


SNAP_LUT = np.array([P.snap_code(v) for v in range(256)], dtype=np.uint8)


def load_snapshot(path):
    """READ scan bytes -> (header, N x N codes or classes)."""
    hdr, body = H.split_snapshot(open(path, "rb").read())
    bits = np.unpackbits(np.frombuffer(body, dtype=np.uint8), bitorder="little")
    w = 2 if hdr["mode"] == "class" else P.SNAP_CODE_BITS
    cells = bits.reshape(-1, w) @ (1 << np.arange(w))
    return hdr, cells.reshape(P.N, P.N)


def check_snapshot(path, disp10, what, want_step):
    hdr, got = load_snapshot(path)
    ref = (disp10 >> 8) if hdr["mode"] == "class" else SNAP_LUT[disp10 & 0xFF]
    bad = np.argwhere(got != ref)
    ok = hdr["magic"] == H.SNAP_MAGIC and hdr["step_count"] == want_step and not len(bad)
    if hdr["step_count"] != want_step:
        print(f"{what}: header step {hdr['step_count']}, expected {want_step}")
    if len(bad):
        y, x = bad[0]
        print(f"{what}: {len(bad)} mismatches, first at y={y} x={x}: sim={got[y, x]} model={ref[y, x]}")
    elif ok:
        print(f"{what}: match (step {want_step})")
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
    for name in ("ez", "hx", "hy"):
        sim, ref = load_field(name), getattr(m, name)
        bad = np.argwhere(sim != ref)
        if len(bad):
            ok = False
            y, x = bad[0]
            print(f"{name}: {len(bad)} mismatches, first at y={y} x={x}: sim={sim[y, x]} model={ref[y, x]}")
        else:
            print(f"{name}: match ({np.abs(ref).max()} peak)")

    disp = m.display_bytes(shift)
    ok &= check_snapshot(f"{BUILD}/sim_snap_field.bin", disp, "snapshot field", m.n)
    ok &= check_snapshot(f"{BUILD}/sim_snap_class.bin", disp, "snapshot class", m.n)
    if run_step is not None:
        ok &= run_disp is not None and check_snapshot(run_snap, run_disp, "snapshot mid-run", run_step)

    # Frame: the 512x512 grid region must equal the model render; outside is background.
    frame = np.array(Image.open(f"{BUILD}/sim_frame.ppm"))
    Image.fromarray(frame).save(f"{BUILD}/sim_frame.png")
    x0, y0 = (1280 - 512) // 2, (720 - 512) // 2
    ref = model.render(m.display_bytes(P.DISP_SHIFT[1 if bright else 0]))
    Image.fromarray(ref).save(f"{BUILD}/model_frame.png")
    got = frame[y0:y0 + 512, x0:x0 + 512]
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

"""Compare the Verilator run against the reference model, bit for bit.

usage: python3 compare.py <steps> [bright] [scene] [events]
With an events file (see sim/tb.cpp) the model applies the same host frames
at the same steps. Reads build/sim_{ez,hx,hy}.hex and build/sim_frame.ppm, writes
build/model_frame.png and build/sim_frame.png. Exit status 1 on mismatch.
"""
import sys

import numpy as np
from PIL import Image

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
    m = model.Model(scene)
    for n in range(steps + 1):
        for f in events.get(n, []):
            m.apply(f)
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

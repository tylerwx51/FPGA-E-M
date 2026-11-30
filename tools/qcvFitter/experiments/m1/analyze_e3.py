#!/usr/bin/env python3
"""Did E3 split LABs? Per E3 run directory ($M1_WORK/runs/<tag>/<run>):
the tiles with overused wires after the first route (cong0.txt), their ALMs
in the first placement (d0.place) and the final one (d.place), the same for
the ring of tiles around them, and the loop history from the sweep CSV.

  experiments/m1/analyze_e3.py results/exp3_li46.csv [tag]
"""
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import m1lib as L  # noqa: E402


def main():
    path = sys.argv[1]
    tag = sys.argv[2] if len(sys.argv) > 2 else Path(path).stem
    print("| run | first route: overused (TD / other), hot LABs | ALMs on hot tiles: before -> after | hot LABs that lost ALMs | ALMs on the ring around them: before -> after | LABs used before -> after | HPWL before -> after | overuse per loop | ALMs moved (sum) |")
    print("|---|---|---|---:|---|---|---|---|---:|")
    for r in csv.DictReader(open(path)):
        if r["mode"] not in ("E3", "E34") or r["l0_routed"] == "True":
            continue
        d = L.WORK / "runs" / tag / ("%s_%s_%s_s%s" % (r["design"], r["fill_target"], r["mode"], r["seed"]))
        c0, p0, p1 = d / "cong0.txt", d / "d0.place", d / "d.place"
        if not (c0.exists() and p0.exists() and p1.exists()):
            continue
        tiles = L.cong_tiles(str(c0))
        hot = {xy for xy, v in tiles.items() if v[0] > 0 or v[1] > 0}
        td = sum(v[0] for v in tiles.values())
        ot = sum(v[1] for v in tiles.values())
        o0, o1 = L.lab_occupancy(str(p0)), L.lab_occupancy(str(p1))
        ring = {(x + dx, y + dy) for x, y in hot for dx in (-1, 0, 1) for dy in (-1, 0, 1)} - hot
        hb, ha = sum(o0.get(t, 0) for t in hot), sum(o1.get(t, 0) for t in hot)
        rb, ra = sum(o0.get(t, 0) for t in ring), sum(o1.get(t, 0) for t in ring)
        lost = sum(1 for t in hot if o1.get(t, 0) < o0.get(t, 0))
        h = json.loads(r["e3_hist"])
        curve = " ".join(str(x["overused"]) for x in h)
        print("| %s %s %s s%s | %d (%d / %d), %d | %d -> %d | %d of %d | %d -> %d | %s -> %s | %s -> %s | %s | %s |" % (
            r["design"], r["fill_target"], r["mode"], r["seed"], td + ot, td, ot, len(hot), hb, ha, lost, len(hot),
            rb, ra, r["l0_labs"], r["labs"], r["l0_hpwl"], r["hpwl"], curve, r["e3_moved"]))


if __name__ == "__main__":
    main()

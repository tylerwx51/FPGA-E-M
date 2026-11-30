#!/usr/bin/env python3
"""M1 sweep: designs x fill levels x modes x seeds through prepack, place,
clocks, route (with the E3 loop for E3 modes) and sta; one CSV row per run.

  experiments/m1/sweep.py --designs calib1,calib_arith --fills free,0.9 --modes E1,E2,E4,E3,E34 \
      --seeds 1-5 --jobs 2 -o results/main.csv

Netlists: $M1_WORK/syn/<design>/calib.json (tests/synth.sh; run_small.sh makes
them) or --json name=path. Modes: m1lib.MODES plus E3 (= E2 + loop) and E34
(= E4 + loop). See docs/m1.md for what each mode sets.
"""
import argparse
import csv
import json
import sys
import traceback
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import m1lib as L  # noqa: E402

COLS = ["design", "fill_target", "region", "region_labs", "fill", "mode", "seed", "status", "alms", "chains", "labs",
        "hpwl", "wl", "routed", "iters", "overused", "nodes", "wns", "e3_loops", "t_place", "t_init", "t_anneal",
        "moves", "costed", "accepted", "mmoves_s", "illegal_moves", "t_route", "wall_place", "wall_route",
        "wall_sta", "t_total", "place_legal", "route_check", "start", "est_ns", "hist", "e3_hist", "pack_opt",
        "place_opt", "lab_inputs", "l0_labs", "l0_hpwl", "l0_routed", "l0_iters", "l0_overused", "l0_nodes",
        "l0_t_route", "e3_moved", "over_curve"]


def seeds(s):
    if "-" in s:
        a, b = s.split("-")
        return list(range(int(a), int(b) + 1))
    return [int(x) for x in s.split(",")]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--designs", default="calib1,calib_logic,calib_arith")
    ap.add_argument("--json", action="append", default=[], help="name=path to a netlist")
    ap.add_argument("--sdc", default=str(L.QROOT / "tests/designs/calib1/calib.sdc"))
    ap.add_argument("--fills", default="free,0.7,0.8,0.9,0.95")
    ap.add_argument("--modes", default="E1,E2,E4,E3,E34")
    ap.add_argument("--seeds", default="1-5")
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--pack-opt", default=" ".join(L.PACK_DEFAULT))
    ap.add_argument("--place-extra", default="", help="appended to every mode's place options")
    ap.add_argument("--route-opt", default="--max-iters 60")
    ap.add_argument("--e3-loops", type=int, default=6)
    ap.add_argument("--e3", default="{}", help="JSON overrides of m1lib.E3_DEFAULT")
    ap.add_argument("--lab-inputs", type=int, default=L.LAB_INPUTS)
    ap.add_argument("--tag", default="")
    ap.add_argument("--asm", action="store_true")
    ap.add_argument("-o", "--out", required=True)
    a = ap.parse_args()
    L.LAB_INPUTS = a.lab_inputs
    jsons = dict(x.split("=", 1) for x in a.json)
    designs = a.designs.split(",")
    for d in designs:
        jsons.setdefault(d, str(L.WORK / "syn" / d / "calib.json"))
    pack_opt = a.pack_opt.split()
    e3 = json.loads(a.e3)
    jobs = []
    for d in designs:
        pk = L.pack(jsons[d], pack_opt, d)
        nalm = sum(1 for line in open(pk) if line.startswith("alm "))
        for f in a.fills.split(","):
            region, nlab, fill = None, None, None
            if f != "free":
                region, nlab, fill = L.region_for_fill(nalm, float(f), (jsons[d], str(pk)))
            for mode in a.modes.split(","):
                base = {"E3": "E2", "E34": "E4"}.get(mode, mode)
                loops = a.e3_loops if mode in ("E3", "E34") else 0
                for s in seeds(a.seeds):
                    jobs.append((d, f, region, nlab, fill, mode, base, loops, s))
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    new = not out.exists()
    fh = open(out, "a", newline="")
    w = csv.DictWriter(fh, COLS, extrasaction="ignore")
    if new:
        w.writeheader()

    def one(j):
        d, f, region, nlab, fill, mode, base, loops, s = j
        od = L.WORK / "runs" / (a.tag or out.stem) / ("%s_%s_%s_s%d" % (d, f, mode, s))
        popt = L.MODES[base] + a.place_extra.split()
        try:
            r = L.run(d, jsons[d], a.sdc, pack_opt, popt, s, od, region=region, e3_loops=loops, e3=e3,
                      route_opt=a.route_opt.split(), asm=a.asm)
        except Exception:
            r = {"design": d, "seed": s, "status": "error: " + traceback.format_exc().splitlines()[-1]}
        r.update({"fill_target": f, "region_labs": nlab or r.get("region_labs"), "fill": fill, "mode": mode,
                  "lab_inputs": a.lab_inputs})
        h = r.get("e3_hist") or [{}]
        for k in ("labs", "hpwl", "routed", "iters", "overused", "nodes"):
            r["l0_" + k] = h[0].get(k)
        r["l0_t_route"] = r.get("t_route") if len(h) == 1 else None
        r["e3_moved"] = sum(x.get("moved_alms", 0) or 0 for x in h[1:])
        r["over_curve"] = " ".join(map(str, r.get("over_curve", [])))
        r["hist"] = " ".join(map(str, r.get("hist", [])))
        r["e3_hist"] = json.dumps(r.get("e3_hist", []))
        return r

    with ThreadPoolExecutor(a.jobs) as ex:
        for r in ex.map(one, jobs):
            w.writerow(r)
            fh.flush()
            print("%-12s %-5s %-4s s%-2s %-13s LABs %-4s hpwl %-6s routed %-5s it %-3s over %-4s nodes %-6s wns %-6s "
                  "e3 %s  %.0fs" % (r["design"], r["fill_target"], r["mode"], r["seed"], r.get("status"),
                                    r.get("labs"), r.get("hpwl"), r.get("routed"), r.get("iters"), r.get("overused"),
                                    r.get("nodes"), r.get("wns"), r.get("e3_loops"), r.get("t_total", 0)), flush=True)


if __name__ == "__main__":
    main()

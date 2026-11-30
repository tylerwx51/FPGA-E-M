#!/usr/bin/env python3
"""Tables for docs/m1.md from the CSVs in results/.

  experiments/m1/analyze.py exp1 results/exp1.csv
  experiments/m1/analyze.py flow results/exp2_li36.csv [more.csv ...]   per design, fill, mode

For E3/E34 runs the first route (loop 0) is the E2/E4 result: `flow` prints
E2 and E4 rows from it (worst slack only where loop 0 routed, since then the
final result is that placement).
"""
import csv
import statistics as S
import sys
from collections import defaultdict


def f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def mean(v):
    v = [x for x in v if x is not None]
    return S.mean(v) if v else None


def fmt(x, d=0):
    if x is None:
        return "–"
    return ("%%.%df" % d) % x


def exp1(path):
    rows = list(csv.DictReader(open(path)))
    g = defaultdict(list)
    for r in rows:
        g[(r["design"], r["where"], r["mode"], r["rule"])].append(r)
    print("| design | ALMs | chains | where | mode | chain rule | LABs | lower bound (ALMs/10) | chains alone: head 0 / 0,5 / any | LABs with chain ALMs | chains per chain LAB | HPWL |")
    print("|---|---:|---:|---|---|---|---:|---:|---|---:|---:|---:|")
    for k in sorted(g, key=lambda k: (k[0], k[1], k[3], k[2])):
        v = g[k]
        ok = [r for r in v if r["status"] == "ok"]
        r0 = v[0]
        labs = fmt(mean([f(r["labs"]) for r in ok]), 1) if ok else "no fit"
        if ok and len(ok) < len(v):
            labs += " (%d/%d fit)" % (len(ok), len(v))
        print("| %s | %s | %s | %s | %s | %s | %s | %s | %s / %s / %s | %s | %s | %s |" % (
            k[0], r0["alms"], r0["chains"], k[1], k[2], k[3], labs, r0["lb_alms"], r0["lb_chain_h0"],
            r0["lb_chain_h05"], r0["lb_chain_any"], fmt(mean([f(r["chain_labs"]) for r in ok]), 1),
            fmt(mean([f(r["chains_per_chain_lab"]) for r in ok]), 2), fmt(mean([f(r["hpwl"]) for r in ok]))))


def flow(paths):
    rows = []
    for p in paths:
        rows += list(csv.DictReader(open(p)))
    g = defaultdict(list)
    for r in rows:
        li = r.get("lab_inputs", "36")
        if r["mode"] in ("E3", "E34"):
            base = {"E3": "E2", "E34": "E4"}[r["mode"]]
            l0 = dict(r)
            l0["mode"] = base
            l0["labs"], l0["hpwl"], l0["routed"] = r["l0_labs"], r["l0_hpwl"], r["l0_routed"]
            l0["iters"], l0["overused"], l0["nodes"] = r["l0_iters"], r["l0_overused"], r["l0_nodes"]
            if r["l0_routed"] != "True":
                l0["wns"] = ""
                l0["status"] = "route failed" if r["status"] != "place failed" else r["status"]
            l0["t_route"] = r["l0_t_route"] or ""
            l0["e3_loops"] = "0"
            g[(r["design"], r["fill_target"], li, base)].append(l0)
        g[(r["design"], r["fill_target"], li, r["mode"])].append(r)
    order = {"E1": 0, "E1s": 1, "E1m": 2, "E2": 3, "E3": 4, "E4": 5, "E34": 6}
    print("| design | fill | LAB inputs | mode | runs placed / routed | LABs | HPWL | routing nodes | router iters | overused (failed runs) | worst slack ns (min / mean) | E3 loops | place s | route s | sta s |")
    print("|---|---|---:|---|---|---:|---:|---:|---:|---:|---|---:|---:|---:|---:|")
    for k in sorted(g, key=lambda k: (k[0], {"free": 0}.get(k[1], 1), k[1], k[2], order.get(k[3], 9))):
        v = g[k]
        placed = [r for r in v if r.get("labs")]
        routed = [r for r in v if r.get("routed") == "True"]
        failed = [r for r in placed if r.get("routed") != "True"]
        fill = mean([f(r.get("fill")) for r in v])
        wns = [f(r["wns"]) for r in routed if f(r.get("wns")) is not None]
        print("| %s | %s | %s | %s | %d / %d of %d | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |" % (
            k[0], k[1] if k[1] == "free" else "%s (%.0f%%)" % (k[1], 100 * fill if fill else 0), k[2], k[3],
            len(placed), len(routed), len(v),
            fmt(mean([f(r["labs"]) for r in placed]), 1), fmt(mean([f(r["hpwl"]) for r in placed])),
            fmt(mean([f(r["nodes"]) for r in routed])), fmt(mean([f(r["iters"]) for r in routed]), 1),
            fmt(mean([f(r["overused"]) for r in failed]), 0) if failed else "–",
            ("%.2f / %.2f" % (min(wns), mean(wns))) if wns else "–",
            fmt(mean([f(r.get("e3_loops")) for r in v]), 1),
            fmt(mean([f(r.get("t_place")) for r in placed]), 1), fmt(mean([f(r.get("t_route")) for r in placed]), 1),
            fmt(mean([f(r.get("wall_sta")) for r in routed]), 1)))


def limits(paths):
    """Experiment 3: per design, fill, LAB input limit and mode, with total
    wall time per run (all loops, sta included). E2/E4 rows of E3/E34 runs
    are their first route; E4 rows of a plain E4 run at the same limit are
    pooled with them."""
    rows = []
    for p in paths:
        rows += list(csv.DictReader(open(p)))
    g = defaultdict(list)
    for r in rows:
        li = r.get("lab_inputs", "36")
        if r["mode"] in ("E3", "E34"):
            base = {"E3": "E2", "E34": "E4"}[r["mode"]]
            ok0 = r["l0_routed"] == "True"
            g[(r["design"], r["fill_target"], li, base)].append({
                "labs": r["l0_labs"], "hpwl": r["l0_hpwl"], "routed": r["l0_routed"], "nodes": r["l0_nodes"] if ok0 else "",
                "overused": r["l0_overused"], "wns": r["wns"] if ok0 else "", "t": None, "fill": r.get("fill")})
        g[(r["design"], r["fill_target"], li, r["mode"])].append({
            "labs": r.get("labs"), "hpwl": r.get("hpwl"), "routed": r.get("routed"), "nodes": r.get("nodes"),
            "overused": r.get("overused"), "wns": r.get("wns"), "t": r.get("t_total"), "loops": r.get("e3_loops"),
            "fill": r.get("fill"), "status": r.get("status")})
    order = {"E1s": 0, "E2": 1, "E3": 2, "E4": 3, "E34": 4}
    print("| design | fill | LAB inputs | mode | placed / routed of runs | LABs | HPWL | routing nodes | overused when failed | worst slack mean (min) ns | E3 loops | s per run (all stages) |")
    print("|---|---|---:|---|---|---:|---:|---:|---:|---|---:|---:|")
    for k in sorted(g, key=lambda k: (k[0], {"free": 0}.get(k[1], 1), k[1], int(k[2]), order.get(k[3], 9))):
        v = g[k]
        placed = [r for r in v if r.get("labs")]
        routed = [r for r in v if r.get("routed") == "True"]
        failed = [r for r in placed if r.get("routed") != "True"]
        fill = mean([f(r.get("fill")) for r in v])
        wns = [f(r["wns"]) for r in routed if f(r.get("wns")) is not None]
        print("| %s | %s | %s | %s | %d / %d of %d | %s | %s | %s | %s | %s | %s | %s |" % (
            k[0], k[1] if k[1] == "free" else "%.0f%%" % (100 * fill if fill else 0), k[2], k[3], len(placed),
            len(routed), len(v), fmt(mean([f(r["labs"]) for r in placed]), 1), fmt(mean([f(r["hpwl"]) for r in placed])),
            fmt(mean([f(r["nodes"]) for r in routed])), fmt(mean([f(r["overused"]) for r in failed])) if failed else "–",
            ("%.2f (%.2f)" % (mean(wns), min(wns))) if wns else "–",
            fmt(mean([f(r.get("loops")) for r in v if r.get("loops") not in (None, "")]), 1),
            fmt(mean([f(r.get("t")) for r in v if r.get("t")]), 0)))


if __name__ == "__main__":
    if sys.argv[1] == "exp1":
        exp1(sys.argv[2])
    elif sys.argv[1] == "limits":
        limits(sys.argv[2:])
    else:
        flow(sys.argv[2:])

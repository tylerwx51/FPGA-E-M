#!/usr/bin/env python3
"""Experiment 1: the user's two examples, built literally (docs/m1.md 2).

  experiments/m1/exp1.py [--quick] -o results/exp1.csv

(a) clusters: N small independent clusters (gen_m1.py clusters), with and
    without a per-cluster clock enable.
(b) adders: N independent W-bit adders, W in 8 12 14 20 28 32, registered
    and not (gen_m1.py adders), N = 1400 / W (about 700 adder ALMs).

Each design is placed in E1 and E2 under four chain rule sets, free and in a
region that its ALMs fill to 90%; one CSV row per placement: LABs used, the
lower bounds, LABs holding chain ALMs, chains per chain LAB, HPWL.
"""
import argparse
import csv
import math
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import m1lib as L  # noqa: E402

HERE = Path(__file__).resolve().parent
CHAIN_RULES = {
    "strict": ["--chain-head", "0", "--chain-spare", "empty", "--chain-bypass", "off"],
    "fill": ["--chain-head", "0", "--chain-spare", "fill", "--chain-bypass", "off"],
    "fill+mid": ["--chain-head", "0,5", "--chain-spare", "fill", "--chain-bypass", "off"],
    "all": ["--chain-head", "0,5", "--chain-spare", "fill", "--chain-bypass", "on"],
}
COMMON = ["--timing-weight", "4", "--global", "best", "--inner", "1"]


def design(kind, n, k, var):
    name = "%s_%d_%d_%s" % (kind, n, k, var)
    d = L.WORK / "des" / name
    j = L.WORK / "syn" / name / "m1.json"
    if not j.exists():
        subprocess.run([sys.executable, str(HERE / "gen_m1.py"), kind, str(d), str(n), str(k), var], check=True)
        subprocess.run(["nix", "develop", "-c", str(L.QROOT / "tests/synth.sh"), str(d), str(j.parent), "m1"],
                       check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return name, str(j)


def pack_stats(pk):
    alms, chains = 0, []
    for line in open(pk):
        if line.startswith("alm "):
            alms += 1
        elif line.startswith("chain "):
            chains.append(len(line.split()) - 2)
    return alms, chains


def chain_lab_bounds(chains):
    """LABs the chains alone need, end to end in one column, per rule:
    head 0 only (each chain starts a new LAB), heads 0/5 (a chain starts at
    the next multiple of 5), any slot (no gap)."""
    h0 = sum(math.ceil(c / 10) for c in chains)
    pos = 0
    for c in chains:
        pos = math.ceil(pos / 5) * 5 + c
    h05 = math.ceil(pos / 10)
    anyh = math.ceil(sum(chains) / 10)
    return h0, h05, anyh


def chain_labs(place_path, pack_path):
    """LABs holding chain ALMs, and the number of chains per such LAB."""
    chain_of = {}
    for line in open(pack_path):
        t = line.split()
        if t and t[0] == "chain":
            for a in t[2:]:
                chain_of[a] = t[1]
    labs = {}
    for line in open(place_path):
        t = line.split()
        if len(t) >= 3 and t[0] == "obj" and t[1] in chain_of:
            _, x, y, z = t[2].split(".")[:4]
            labs.setdefault((x, y), set()).add(chain_of[t[1]])
    per = [len(v) for v in labs.values()]
    return len(labs), (sum(per) / len(per) if per else 0), max(per) if per else 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true", help="14-bit adders and one cluster design, seed 1")
    ap.add_argument("--seeds", default="1,2,3")
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--lab-inputs", type=int, default=L.LAB_INPUTS)
    ap.add_argument("--only", default="", help="design name prefix (adders, clusters)")
    ap.add_argument("-o", "--out", required=True)
    a = ap.parse_args()
    L.LAB_INPUTS = a.lab_inputs
    designs = []
    if a.quick:
        designs = [("adders", 100, 14, "reg"), ("clusters", 150, 4, "en")]
        seeds = [1]
    else:
        for w in (8, 12, 14, 20, 28, 32):
            for var in ("reg", "comb"):
                designs.append(("adders", round(1400 / w), w, var))
        for var in ("noen", "en"):
            designs.append(("clusters", 150, 4, var))
            designs.append(("clusters", 100, 6, var))
        seeds = [int(s) for s in a.seeds.split(",")]
    jobs = []
    designs = [d for d in designs if d[0].startswith(a.only)]
    for kind, n, k, var in designs:
        name, js = design(kind, n, k, var)
        pk = L.pack(js, L.PACK_DEFAULT, name)
        alms, chains = pack_stats(pk)
        fit = L.region_for_fill(alms, 0.9)
        for where in ("free", "fill90"):
            for mode in ("e1", "e2"):
                for rule in CHAIN_RULES:
                    if not chains and rule != "strict":
                        continue
                    for s in seeds:
                        jobs.append((name, js, pk, alms, chains, where, fit, mode, rule, s))
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    cols = ["design", "alms", "chains", "chain_alms", "where", "region", "region_labs", "mode", "rule", "seed",
            "status", "labs", "lb_alms", "lb_chain_h0", "lb_chain_h05", "lb_chain_any", "chain_labs",
            "chains_per_chain_lab", "max_chains_per_lab", "hpwl", "t_place", "hist"]
    fh = open(out, "w", newline="")
    w = csv.DictWriter(fh, cols)
    w.writeheader()

    def one(j):
        name, js, pk, alms, chains, where, fit, mode, rule, s = j
        od = L.WORK / "runs" / ("exp1_li%d" % L.LAB_INPUTS) / ("%s_%s_%s_%s_s%d" % (name, where, mode, rule, s))
        od.mkdir(parents=True, exist_ok=True)
        pl = str(od / "d.place")
        region = fit[0] if where == "fill90" else None
        r = L.place(js, pk, pl, s, ["--mode", mode] + CHAIN_RULES[rule] + COMMON, region, str(od / "log.txt"))
        h0, h05, anyh = chain_lab_bounds(chains)
        row = {"design": name, "alms": alms, "chains": len(chains), "chain_alms": sum(chains), "where": where,
               "region": region or "", "region_labs": fit[1] if region else "", "mode": mode.upper(), "rule": rule,
               "seed": s, "lb_alms": math.ceil(alms / 10), "lb_chain_h0": h0, "lb_chain_h05": h05,
               "lb_chain_any": anyh}
        if r.get("rc_place") == 0 and "labs" in r:
            cl, per, mx = chain_labs(pl, pk)
            row.update({"status": "ok", "labs": r["labs"], "hpwl": r["hpwl"], "t_place": r.get("t_place"),
                        "chain_labs": cl, "chains_per_chain_lab": "%.2f" % per, "max_chains_per_lab": mx,
                        "hist": " ".join(map(str, r.get("hist", [])))})
        else:
            row["status"] = "place failed"
        return row

    with ThreadPoolExecutor(a.jobs) as ex:
        for row in ex.map(one, jobs):
            w.writerow(row)
            fh.flush()
            print("%-24s %-6s %-3s %-9s s%s %-12s LABs %-4s (lb %s; chains alone h0 %s h05 %s any %s) chain LABs %s "
                  "(%s/LAB) hpwl %s" % (row["design"], row["where"], row["mode"], row["rule"], row["seed"],
                                       row["status"], row.get("labs"), row["lb_alms"], row["lb_chain_h0"],
                                       row["lb_chain_h05"], row["lb_chain_any"], row.get("chain_labs"),
                                       row.get("chains_per_chain_lab"), row.get("hpwl")), flush=True)


if __name__ == "__main__":
    main()

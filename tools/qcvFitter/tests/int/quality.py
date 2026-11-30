#!/usr/bin/env python3
"""Quality of qcvFitter against Quartus on the calibration designs (docs/flow.md 2).

    quality.py <qcvfitter> <e2e-root> [<fitlab>] > table.md

<e2e-root> holds the work directories of the ctest runs int_<design>_s<seed>
(tests/int/e2e.sh: <root>/<design>_s<seed>/{build.log,out/report.txt}).
Quartus's numbers: its fit report (ALMs, LABs), its timing summary (worst
setup slack), and its bitstream decoded by `unfit` (ALMs, LABs and routing
nodes in the bits; worst slack from our own `sta` on its placement and
routing).
"""
import os
import re
import subprocess
import sys
import tempfile

Q, ROOT = sys.argv[1], sys.argv[2]
FITLAB = sys.argv[3] if len(sys.argv) > 3 else "/tmp/fitlab"
HERE = os.path.dirname(os.path.abspath(__file__))
DESIGNS = os.path.join(HERE, "..", "designs")
SEEDS = (1, 2, 3)


def grab(pattern, text, cast=float, group=1):
    m = re.search(pattern, text, re.M)
    return cast(m.group(group)) if m else None


def ours(d, s):
    w = os.path.join(ROOT, f"{d}_s{s}")
    try:
        log = open(os.path.join(w, "build.log")).read()
    except OSError:
        return None
    r = {}
    r["alms"] = grab(r"^check\s+(\d+) ALMs re-read", log, int)
    r["labs"] = grab(r"^LABs\s+(\d+) used", log, int)
    r["nodes"] = grab(r"route: converged after \d+ iterations, \d+ connections, (\d+) routing nodes", log, int)
    r["iters"] = grab(r"route: converged after (\d+) iterations", log, int)
    r["wns"] = grab(r"^clk\s+[\d.]+\s+(-?[\d.]+)", log)
    r["t"] = {m.group(1): float(m.group(2)) for m in re.finditer(r"^stage (\S+)\s+rc \d+\s+([\d.]+) s", log, re.M)}
    r["t"]["yosys"] = grab(r"^rtl2rbf: yosys ([\d.]+) s", log)
    r["total"] = grab(r"^total ([\d.]+) s", log)
    return r


def quartus(d):
    out = os.path.join(FITLAB, d, "output_files")
    rbf, pin = os.path.join(out, "calib.rbf"), os.path.join(out, "calib.pin")
    if not os.path.exists(rbf):
        return None
    r = {}
    rpt = open(os.path.join(out, "calib.fit.rpt"), errors="replace").read()
    r["alms_rpt"] = grab(r"Logic utilization \(in ALMs\)\s*;\s*([\d,]+)", rpt, lambda x: int(x.replace(",", "")))
    r["labs_rpt"] = grab(r"Total LABs:\s*partially or completely used\s*;\s*([\d,]+)", rpt, lambda x: int(x.replace(",", "")))
    summ = open(os.path.join(out, "calib.sta.summary")).read()
    # Worst setup slack over the corners for clk.
    sl = [float(m.group(1)) for m in re.finditer(r"Type\s*:\s*\S.*Setup 'clk'\s*\nSlack\s*:\s*(-?[\d.]+)", summ)]
    r["wns_quartus"] = min(sl) if sl else None
    with tempfile.TemporaryDirectory() as t:
        u = subprocess.run([Q, "unfit", rbf, "-o", t + "/x", "--pin", pin], capture_output=True, text=True)
        r["labs"] = grab(r"unfit: (\d+) LABs", u.stdout, int)
        r["alms"] = grab(r"unfit: \d+ LABs, (\d+) ALMs", u.stdout, int)
        r["nodes"] = sum(1 for l in open(t + "/x.route") if re.match(r"^[A-Z]\w*\.\d+\.\d+\.\d+ ", l))
        s = subprocess.run([Q, "sta", t + "/x.json", t + "/x.pack", t + "/x.place", t + "/x.route", "--sdc",
                            os.path.join(DESIGNS, d, "calib.sdc"), "-o", t + "/x.sta", "--threads", "4"],
                           capture_output=True, text=True)
        r["wns_ours"] = grab(r"^clk\s+[\d.]+\s+(-?[\d.]+)", s.stdout)
    return r


def f(v, fmt="{}"):
    return "–" if v is None else fmt.format(v)


rows, times = [], []
for d in ("calib1", "calib_logic", "calib_arith"):
    qd = quartus(d)
    runs = [(s, ours(d, s)) for s in SEEDS]
    runs = [(s, r) for s, r in runs if r]
    for s, r in runs:
        rows.append(f"| {d} | ours, seed {s} | {f(r['alms'])} | {f(r['labs'])} | {f(r['nodes'])} | "
                    f"{f(r['wns'], '{:.3f}')} | – |")
        t = r["t"]
        times.append(f"| {d} | {s} | " + " | ".join(f(t.get(k), "{:.1f}") for k in
                     ("yosys", "prepack", "place", "clocks", "route", "sta", "asm", "drc")) +
                     f" | {f(r['total'], '{:.1f}')} | {f(r['iters'])} |")
    if qd:
        rows.append(f"| {d} | Quartus (report / bits) | {f(qd['alms_rpt'])} / {f(qd['alms'])} | "
                    f"{f(qd['labs_rpt'])} / {f(qd['labs'])} | {f(qd['nodes'])} | {f(qd['wns_ours'], '{:.3f}')} | "
                    f"{f(qd['wns_quartus'], '{:.3f}')} |")
print("| Design | Fit | ALMs | LABs | Routing nodes | Worst setup slack, our sta (ns) | Quartus's own (ns) |")
print("|---|---|---:|---:|---:|---:|---:|")
print("\n".join(rows))
print()
print("| Design | Seed | yosys | prepack | place | clocks | route | sta | asm | drc | total (build) | router iterations |")
print("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
print("\n".join(times))

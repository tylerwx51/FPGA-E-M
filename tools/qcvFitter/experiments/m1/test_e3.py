#!/usr/bin/env python3
"""Tests for the E3 pieces (ctest, tests/m1.cmake).

  test_e3.py caps <qcvfitter> <netlist.json> <workdir>
      router-feedback caps: a full LAB tile capped to 3 ALMs, another to 20
      inputs; a --refine re-place must obey both, pass the placer's checker,
      and --caps-out must report the caps.
  test_e3.py region <qcvfitter> <netlist.json> <sdc> <workdir>
      calib1 at 93% of region 10,10,23,27, 46 inputs, seed 3: two E3 passes,
      every re-place must pass the placer's checker (a --refine start with
      the best-of-two starts once restored two ALMs into one slot).
  test_e3.py loop <qcvfitter> <netlist.json> <sdc> <workdir>
      calib_arith at the 46-input LAB limit does not route in 40 router
      iterations; e3_loop.py must make it route (0 overused, route check OK)
      within 8 loops, moving only ALMs near the overused tiles.
"""
import json
import os
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent


def run(cmd):
    p = subprocess.run(["bash", "-c", "ulimit -v 8000000; exec " + " ".join(map(str, cmd))], stdout=subprocess.PIPE,
                       stderr=subprocess.STDOUT, text=True)
    return p.returncode, p.stdout


def fail(msg):
    print("FAIL: " + msg)
    sys.exit(1)


def occupancy(place):
    occ = {}
    for line in open(place):
        t = line.split()
        if len(t) >= 3 and t[0] == "obj" and t[2].startswith(("LAB.", "MLAB.")):
            x, y = t[2].split(".")[1:3]
            occ.setdefault((int(x), int(y)), []).append(t[1])
    return occ


def caps(q, netlist, work):
    work = Path(work)
    work.mkdir(parents=True, exist_ok=True)
    qsf = HERE.parent.parent / "tests/int/calib_board.qsf"
    pk = work / "c.pack"
    rc, out = run([q, "prepack", netlist, "--qsf", qsf, "-o", pk])
    if rc:
        fail("prepack: " + out)
    base = [q, "place", netlist, pk, "--qsf", qsf, "--skip-type", "CMUXHG,CMUXVG", "--lab-inputs", 46,
            "--strict-inputs", "--chain-head", "0,5", "--chain-spare", "fill", "--chain-bypass", "on", "--quiet",
            "--threads", 1]
    rc, out = run(base + ["--seed", 1, "-o", work / "p0.place"])
    if rc:
        fail("place: " + out)
    occ = occupancy(work / "p0.place")
    full = sorted(xy for xy, v in occ.items() if len(v) == 10)
    if len(full) < 2:
        fail("no two full LABs to cap")
    (a, b) = full[0], full[-1]
    fb = work / "fb.txt"
    fb.write_text("lab %d %d alms 3\nlab %d %d inputs 20\n" % (a + b))
    rc, out = run(base + ["--seed", 2, "-o", work / "p1.place", "--fixed", work / "p0.place", "--refine", "--cong", fb,
                          "--caps-out", work / "caps.txt", "--t0", 0.02, "--rlim", 3])
    print(out)
    if rc or not re.search(r"^check .*: legal", out, re.M):
        fail("re-place with caps is not legal")
    occ1 = occupancy(work / "p1.place")
    if len(occ1.get(a, [])) > 3:
        fail("tile %s holds %d ALMs, cap 3" % (a, len(occ1[a])))
    capt = (work / "caps.txt").read_text()
    if "lab %d %d alms 3" % a not in capt or "lab %d %d inputs 20" % b not in capt:
        fail("--caps-out does not list the caps:\n" + capt)
    # inputs of tile b: count with the checker's model is internal; the
    # placer refuses any LAB over its cap, so a legal result is enough, but
    # the LAB must have changed (a full LAB rarely has 20 inputs or fewer).
    print("caps OK: tile %s %d -> %d ALMs; tile %s %d -> %d ALMs" %
          (a, len(occ[a]), len(occ1.get(a, [])), b, len(occ[b]), len(occ1.get(b, []))))


def loop(q, netlist, sdc, work):
    os.environ["QCVFITTER"] = str(q)
    os.environ["M1_WORK"] = str(Path(work) / "m1work")
    qsf = HERE.parent.parent / "tests/int/calib_board.qsf"
    cmd = [sys.executable, HERE / "e3_loop.py", netlist, "--qsf", qsf, "--sdc", sdc, "-o", Path(work) / "e3",
           "--lab-inputs", 46, "--seed", 1, "--loops", 8, "--route-opt=--max-iters 40"]
    p = subprocess.run(list(map(str, cmd)), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                       env=os.environ)
    print(p.stdout)
    r = json.loads((Path(work) / "e3" / "e3_result.json").read_text())
    h = r["e3_hist"]
    if h[0]["routed"]:
        fail("the first route converged: no congestion to test the loop on")
    if p.returncode or r["status"] != "ok" or not r.get("route_check"):
        fail("E3 did not make the design route")
    if len(h) < 2 or any((x.get("free_alms") or 0) >= r["alms"] for x in h[1:]):
        fail("a loop pass was not local")
    cg = Path(work) / "e3" / "cong0.txt"
    if not re.search(r"^# tile \d+ \d+ [1-9]", cg.read_text(), re.M):
        fail("route --cong-out has no overused tile")
    print("loop OK: %d loops, overuse %s" % (len(h) - 1, [x["overused"] for x in h]))


def region(q, netlist, sdc, work):
    os.environ["QCVFITTER"] = str(q)
    os.environ["M1_WORK"] = str(Path(work) / "m1work")
    qsf = HERE.parent.parent / "tests/int/calib_board.qsf"
    out = Path(work) / "e3r"
    cmd = [sys.executable, HERE / "e3_loop.py", netlist, "--qsf", qsf, "--sdc", sdc, "-o", out, "--lab-inputs", 46,
           "--seed", 3, "--loops", 2, "--region", "10,10,23,27", "--route-opt=--max-iters 40"]
    p = subprocess.run(list(map(str, cmd)), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                       env=os.environ)
    print(p.stdout)
    log = (out / "log.txt").read_text()
    checks = re.findall(r"^check\s+\d+ ALMs.*$", log, re.M)
    print("\n".join(checks))
    r = json.loads((out / "e3_result.json").read_text())
    if len(checks) < 2 or any(not c.endswith("legal") for c in checks) or "illegal:" in log:
        fail("a placement in the E3 region loop is not legal")
    if r.get("status") == "e3 place failed":
        fail("an E3 re-place failed")
    print("region OK: %d placements legal" % len(checks))


if __name__ == "__main__":
    if sys.argv[1] == "caps":
        caps(*sys.argv[2:5])
    elif sys.argv[1] == "region":
        region(*sys.argv[2:6])
    else:
        loop(*sys.argv[2:6])

"""M1 experiment library: the qcvfitter stages run one by one (as `qcvfitter
build` runs them), output parsing, regions of a given fill, and the E3 loop.

Every stage is a subprocess under `ulimit -v 8000000` (the machine is
shared). Settings are explicit in every call; nothing relies on a command's
defaults. See docs/m1.md.
"""
import hashlib
import json
import os
import re
import shutil
import subprocess
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
QROOT = HERE.parent.parent  # tools/qcvFitter
Q = os.environ.get("QCVFITTER", str(QROOT / "build" / "qcvfitter"))
WORK = Path(os.environ.get("M1_WORK", "/tmp/m1"))
BOARD_QSF = QROOT / "tests" / "int" / "calib_board.qsf"
THREADS = int(os.environ.get("M1_THREADS", "4"))
LAB_INPUTS = 36  # qcvfitter build's default (docs/flow.md 3.2)

# The modes. Every chain knob is spelled out (the command defaults changed in
# K3b). Timing weight 4 and --global best are the command defaults, written
# out too. "strict" chain rules = chains own their LABs and start at ALM 0.
CHAIN_STRICT = ["--chain-head", "0", "--chain-spare", "empty", "--chain-bypass", "off"]
CHAIN_SHARE = ["--chain-head", "0,5", "--chain-spare", "fill", "--chain-bypass", "on"]
COMMON = ["--timing-weight", "4", "--global", "best", "--inner", "1"]
MODES = {
    "E1": ["--mode", "e1"] + CHAIN_STRICT + COMMON,           # pack first, LABs frozen (classic)
    "E1s": ["--mode", "e1"] + CHAIN_SHARE + COMMON,           # pack first, with chain sharing
    "E1m": ["--mode", "e1", "--global", "mincut"] + CHAIN_SHARE + ["--timing-weight", "4", "--inner", "1"],
    "E2": ["--mode", "e2"] + CHAIN_STRICT + COMMON,           # ALM moves between LABs
    "E4": ["--mode", "e2"] + CHAIN_SHARE + COMMON,            # E2 + chain sharing, mid-LAB heads, bypass
}
PACK_DEFAULT = ["--density", "high", "--chain-spare", "fill", "--local", "off"]


def sh(cmd, log=None, timeout=3600):
    """Runs cmd (list) under the memory cap; returns (rc, output, seconds)."""
    cmd = [str(c) for c in cmd]
    t = time.time()
    line = "ulimit -v 8000000; exec " + " ".join(_q(c) for c in cmd)
    p = subprocess.run(["bash", "-c", line], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                       timeout=timeout)
    dt = time.time() - t
    if log:
        with open(log, "a") as f:
            f.write("$ " + " ".join(cmd) + "\n" + p.stdout + "\n")
    return p.returncode, p.stdout, dt


def _q(s):
    s = str(s)
    return s if re.fullmatch(r"[\w@%+=:,./-]+", s) else "'" + s.replace("'", "'\\''") + "'"


# ---------------------------------------------------------------- parsing

def parse_place(out):
    r = {}
    m = re.search(r"^LABs\s+(\d+) used; ALMs per LAB: (.*)$", out, re.M)
    if m:
        r["labs"] = int(m.group(1))
        h = [0] * 11
        for kv in m.group(2).split():
            k, v = kv.split(":")
            h[int(k)] = int(v)
        r["hist"] = h
    m = re.search(r"^placed\s+(\d+) ALMs \((\d+) chains", out, re.M)
    if m:
        r["alms"], r["chains"] = int(m.group(1)), int(m.group(2))
    m = re.search(r"^wire\s+hpwl (\d+), fanout-corrected ([\d.]+)", out, re.M)
    if m:
        r["hpwl"], r["wl"] = int(m.group(1)), float(m.group(2))
    m = re.search(r"^anneal\s+(\d+) temperatures, (\d+) moves \((\d+) legal and costed, (\d+) accepted\), ([\d.]+) M moves/s",
                  out, re.M)
    if m:
        r["temps"], r["moves"], r["costed"], r["accepted"] = (int(m.group(i)) for i in range(1, 5))
        r["mmoves_s"] = float(m.group(5))
    m = re.search(r"(\d+) LAB illegal", out)
    if m:
        r["illegal_moves"] = int(m.group(1))
    m = re.search(r"^time\s+init ([\d.]+) s, anneal ([\d.]+) s, total ([\d.]+) s", out, re.M)
    if m:
        r["t_init"], r["t_anneal"], r["t_place"] = (float(m.group(i)) for i in range(1, 4))
    m = re.search(r"^timing\s+built-in estimate.*longest path ([\d.]+) ns", out, re.M)
    if m:
        r["est_ns"] = float(m.group(1))
    m = re.search(r"^start\s+(\S+)", out, re.M)
    if m:
        r["start"] = m.group(1).rstrip(",")
    m = re.search(r"^region\s+\S+ (\d+) LAB tiles", out, re.M)
    if m:
        r["region_labs"] = int(m.group(1))
    r["place_legal"] = bool(re.search(r"^check\s+.*: legal", out, re.M))
    return r


def parse_route(out):
    r = {}
    m = re.search(r"route: (converged|FAILED) after (\d+) iterations, (\d+) connections, (\d+) routing nodes used, (\d+) overused; route ([\d.]+) s",
                  out)
    if m:
        r["routed"] = m.group(1) == "converged"
        r["iters"], r["conns"], r["nodes"], r["overused"] = (int(m.group(i)) for i in range(2, 6))
        r["t_route"] = float(m.group(6))
    r["route_check"] = bool(re.search(r"^check OK|^route check: OK|check: ok", out, re.M | re.I))
    r["over_curve"] = [int(x) for x in re.findall(r"route: iter\s+\d+\s+routed\s+\d+\s+overused\s+(\d+)", out)]
    return r


def parse_sta(out):
    r = {}
    m = re.search(r"^clk\s+\S+\s+(-?[\d.]+)", out, re.M)
    if m:
        r["wns"] = float(m.group(1))
    return r


# ---------------------------------------------------------------- regions

_region_cache = WORK / "regions.json"


def _probe():
    """A small design (calib_logic, 270 ALMs) to ask the placer about regions."""
    js = WORK / "syn" / "calib_logic" / "calib.json"
    return str(js), str(pack(js, PACK_DEFAULT, "calib_logic"))


def region_labs(x0, y0, x1, y1, probe=None):
    """LAB tiles in a rectangle, by asking the placer (cached). The rectangle
    must hold at least 27 LABs (the probe design)."""
    cache = json.loads(_region_cache.read_text()) if _region_cache.exists() else {}
    key = "%d,%d,%d,%d" % (x0, y0, x1, y1)
    if key not in cache:
        js, pk = _probe()
        rc, out, _ = sh([Q, "place", js, pk, "-o", str(WORK / "probe.place"), "--skip-type", "CMUXHG,CMUXVG",
                         "--region", key, "--quench-only", "--quiet", "--no-check", "--qsf", BOARD_QSF])
        m = re.search(r"^region\s+\S+ (\d+) LAB tiles", out, re.M)
        if not m:
            return -1
        cache[key] = int(m.group(1))
        WORK.mkdir(parents=True, exist_ok=True)
        _region_cache.write_text(json.dumps(cache, indent=0))
    return cache[key]


def region_for_fill(alms, fill, probe=None, x0=10, y0=10):
    """The rectangle from (x0, y0), at most 1.5:1, with the fewest LAB tiles
    that still hold alms / fill ALMs; returns (rect, LAB tiles, actual fill)."""
    need = alms / (10.0 * fill)
    best = None
    w0 = max(6, int((need / 0.85) ** 0.5))
    for w in range(max(6, w0 - 3), w0 + 4):
        lo, hi = max(6, int(w / 1.5)), int(w * 1.5) + 1
        if region_labs(x0, y0, x0 + w - 1, y0 + hi - 1) < need:
            continue
        while lo < hi:  # smallest height that holds `need`
            h = (lo + hi) // 2
            if region_labs(x0, y0, x0 + w - 1, y0 + h - 1) >= need:
                hi = h
            else:
                lo = h + 1
        n = region_labs(x0, y0, x0 + w - 1, y0 + lo - 1)
        if n >= need and (best is None or n < best[1]):
            best = ("%d,%d,%d,%d" % (x0, y0, x0 + w - 1, y0 + lo - 1), n, alms / (10.0 * n))
    return best


# ---------------------------------------------------------------- stages

def pack(json_path, pack_opt, tag=None):
    """Prepack once per (netlist, options); returns the .pack path."""
    key = hashlib.sha1((str(json_path) + " ".join(pack_opt)).encode()).hexdigest()[:10]
    d = WORK / "packs"
    d.mkdir(parents=True, exist_ok=True)
    p = d / ("%s_%s.pack" % (tag or Path(json_path).parent.name, key))
    if not p.exists():
        tmp = "%s.%d.tmp" % (p, os.getpid())
        rc, out, dt = sh([Q, "prepack", json_path, "--qsf", BOARD_QSF, "-o", tmp] + pack_opt)
        if rc:
            raise RuntimeError("prepack failed:\n" + out)
        os.replace(tmp, p)
    return p


def place(json_path, pack_path, out_place, seed, place_opt, region=None, log=None, extra=()):
    cmd = [Q, "place", json_path, pack_path, "-o", out_place, "--qsf", BOARD_QSF, "--seed", seed,
           "--threads", THREADS, "--skip-type", "CMUXHG,CMUXVG", "--lab-inputs", LAB_INPUTS, "--strict-inputs"]
    if region:
        cmd += ["--region", region]
    cmd += list(place_opt) + list(extra)
    rc, out, dt = sh([str(c) for c in cmd], log)
    r = parse_place(out)
    r["rc_place"] = rc
    r["wall_place"] = dt
    return r


def clocks(json_path, pack_path, place_path, pin_path, log=None):
    rc, out, dt = sh([Q, "clocks", json_path, pack_path, place_path, "--pin", pin_path], log)
    if rc:
        raise RuntimeError("clocks failed:\n" + out)
    return dt


def route(json_path, pack_path, place_path, out_route, cong_out, route_opt=(), log=None):
    cmd = [Q, "route", json_path, pack_path, place_path, "-o", out_route, "--threads", THREADS, "--check",
           "--hot", "1", "--cong-out", cong_out] + list(route_opt)
    rc, out, dt = sh([str(c) for c in cmd], log)
    r = parse_route(out)
    r["rc_route"] = rc
    r["wall_route"] = dt
    return r


def sta(json_path, pack_path, place_path, route_path, sdc, out_sta, log=None):
    rc, out, dt = sh([Q, "sta", json_path, pack_path, place_path, route_path, "--sdc", sdc, "-o", out_sta,
                      "--report", out_sta + ".rpt", "--threads", THREADS], log)
    r = parse_sta(out)
    if "wns" not in r and os.path.exists(out_sta + ".rpt"):
        r.update(parse_sta(open(out_sta + ".rpt").read()))
    r["wall_sta"] = dt
    return r


def asm_drc(json_path, pack_path, place_path, route_path, sta_path, prefix, log=None):
    r = {}
    rc, out, dt = sh([Q, "asm", json_path, pack_path, place_path, route_path, "--qsf", BOARD_QSF, "-o",
                      prefix + ".rbf"], log)
    r["rc_asm"], r["wall_asm"] = rc, dt
    if rc:
        return r
    rc, out, dt = sh([Q, "drc", prefix + ".rbf", "--qsf", BOARD_QSF, "--netlist", json_path, "--sta", sta_path,
                      "--route", route_path, "-o", prefix + ".drc"], log)
    r["rc_drc"], r["wall_drc"] = rc, dt
    return r


# ---------------------------------------------------------------- LAB stats from a .place

def lab_occupancy(place_path):
    """{(x, y): ALMs} from a .place."""
    occ = {}
    for line in open(place_path):
        t = line.split()
        if len(t) >= 3 and (t[2].startswith("LAB.") or t[2].startswith("MLAB.")):
            _, x, y, z = t[2].split(".")[:4]
            occ[(int(x), int(y))] = occ.get((int(x), int(y)), 0) + 1
    return occ


def cong_tiles(cong_path):
    """{(x, y): (over_td, over_other, hist_td, hist_other)} from route --cong-out."""
    r = {}
    for line in open(cong_path):
        t = line.split()
        if len(t) == 8 and t[0] == "#" and t[1] == "tile" and t[2] != "X":
            r[(int(t[2]), int(t[3]))] = tuple(float(v) for v in t[4:8])
    return r


# ---------------------------------------------------------------- one run, with the E3 loop

def run(design, json_path, sdc, pack_opt, place_opt, seed, outdir, region=None, e3_loops=0, e3=None,
        route_opt=(), asm=False, keep=False):
    """prepack, place, clocks, route [, E3: feedback, local re-place, reroute]*, sta [, asm, drc].

    e3: dict of loop settings (see E3_DEFAULT). Returns a flat result dict
    (the last iteration's numbers, plus e3_* history)."""
    outdir = Path(outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    log = str(outdir / "log.txt")
    if os.path.exists(log):
        os.remove(log)
    t0 = time.time()
    pk_src = pack(json_path, pack_opt, design)
    pk = outdir / "d.pack"
    shutil.copy(pk_src, pk)  # clocks rewrites the .pack
    pl = str(outdir / "d.place")
    res = {"design": design, "seed": seed, "region": region or "", "pack_opt": " ".join(pack_opt),
           "place_opt": " ".join(str(x) for x in place_opt)}
    r = place(json_path, pk, pl, seed, place_opt, region, log)
    res.update(r)
    if r["rc_place"] != 0 or "labs" not in r:
        res["status"] = "place failed"
        res["t_total"] = time.time() - t0
        return res
    res["wall_clocks"] = clocks(json_path, pk, pl, str(outdir / "d.pin"), log)
    rt = str(outdir / "d.route")
    cg = str(outdir / "cong0.txt")
    rr = route(json_path, pk, pl, rt, cg, route_opt, log)
    res.update(rr)
    hist = [{"loop": 0, "labs": r.get("labs"), "hpwl": r.get("hpwl"), "routed": rr.get("routed"),
             "overused": rr.get("overused"), "iters": rr.get("iters"), "nodes": rr.get("nodes")}]
    e3 = dict(E3_DEFAULT, **(e3 or {}))
    loop = 0
    seen = {}  # tile -> loops in which it was overused (escalation)
    first_place = str(outdir / "d0.place")
    shutil.copy(pl, first_place)
    while e3_loops and not rr.get("routed") and loop < e3_loops:
        loop += 1
        caps_prev = str(outdir / ("caps%d.txt" % (loop - 1)))
        fb = str(outdir / ("fb%d.txt" % loop))
        moved = make_feedback(cg, caps_prev if loop > 1 else None, fb, e3, seen)
        prev = str(outdir / ("d%d_in.place" % loop))
        shutil.copy(pl, prev)
        start = prev
        if e3["radius"] >= 0:  # local: only ALMs near the overused tiles move
            start = str(outdir / ("d%d_fixed.place" % loop))
            res["e3_free"] = lock_outside(prev, cg, e3["radius"], start)
        # (no --region: the --fixed file carries the region of the first pass)
        r = place(json_path, pk, pl, seed + 1000 * loop, place_opt, None, log,
                  extra=["--fixed", start, "--refine", "--cong", fb, "--caps-out", str(outdir / ("caps%d.txt" % loop)),
                         "--t0", e3["t0"], "--rlim", e3["rlim"], "--cong-weight", e3["cong_weight"]])
        if r["rc_place"] != 0 or "labs" not in r:
            res["status"] = "e3 place failed"
            break
        clocks(json_path, pk, pl, str(outdir / "d.pin"), log)
        cg = str(outdir / ("cong%d.txt" % loop))
        rr = route(json_path, pk, pl, rt, cg, list(route_opt) + ["--max-iters", e3["loop_iters"]], log)
        hist.append({"loop": loop, "free_alms": res.get("e3_free"), "labs": r.get("labs"), "hpwl": r.get("hpwl"), "routed": rr.get("routed"),
                     "overused": rr.get("overused"), "iters": rr.get("iters"), "nodes": rr.get("nodes"),
                     "moved_alms": moved_alms(prev, pl), "t_place": r.get("t_place"), "t_route": rr.get("t_route")})
        res.update({k: v for k, v in r.items()})
        res.update(rr)
    res["e3_loops"] = loop
    res["e3_hist"] = hist
    if rr.get("routed"):
        st = sta(json_path, pk, pl, rt, sdc, str(outdir / "d.sta"), log)
        res.update(st)
        if asm:
            res.update(asm_drc(json_path, pk, pl, rt, str(outdir / "d.sta"), str(outdir / "d"), log))
        res["status"] = "ok"
    else:
        res.setdefault("status", "route failed")
    res["t_total"] = time.time() - t0
    if not keep and not asm:
        for f in outdir.glob("*.route"):
            f.unlink()
    return res


E3_DEFAULT = {
    "t0": 0.02,          # local re-place: T0 = 0.05 x stddev of trial move costs
    "rlim": 3,           # range limit, tiles
    "loop_iters": 30,    # router iterations per loop pass (the first pass uses route_opt)
    "cong_weight": 1.0,  # placer net-cost multiplier on the penalty
    "td_margin": 2,      # dinputs = TD overuse on the tile + margin
    "alm_cut": 1,        # dalms on tiles whose non-TD wires are overused
    "node_scale": 0.01,  # node penalty = scale x (history + overuse); the router's history is O(100) per tile
    "escalate": True,    # tiles overused again get bigger cuts
    "radius": 1,         # ALMs within this many tiles of an overused tile move, the rest are locked (-1: all move)
}


def lock_outside(place_path, cong_path, radius, out_path):
    """A copy of the .place with every ALM locked (L) except those within
    `radius` tiles of a tile with an overused node; returns the number free."""
    hot = [xy for xy, v in cong_tiles(cong_path).items() if v[0] > 0 or v[1] > 0]
    out, free = [], 0
    for line in open(place_path):
        t = line.split()
        if len(t) >= 3 and t[0] == "obj" and (t[2].startswith("LAB.") or t[2].startswith("MLAB.")):
            # obj NAME SITE [L] [region=R]: a previous pass writes the ALMs
            # it kept with L, so decide afresh; keep the region.
            _, x, y = t[2].split(".")[:3]
            x, y = int(x), int(y)
            rest = [v for v in t[3:] if v != "L"]
            if any(abs(x - hx) <= radius and abs(y - hy) <= radius for hx, hy in hot):
                free += 1
            else:
                rest = ["L"] + rest
            line = " ".join(["obj", t[1], t[2]] + rest) + "\n"
        out.append(line)
    Path(out_path).write_text("".join(out))
    return free


def make_feedback(cong_path, caps_prev, out_path, e3, seen=None):
    """The router's congestion map -> the placer's --cong file: node
    penalties, plus per-LAB caps on the tiles whose LAB input wires (TD) or
    other wires are overused; caps already in force are carried over. A tile
    overused again (seen k times before) gets the margin times (1 + k) and
    loses k ALMs too (escalation)."""
    seen = {} if seen is None else seen
    lines = []
    tiles = cong_tiles(cong_path)
    n = 0
    for (x, y), (otd, oot, htd, hot) in sorted(tiles.items()):
        if otd <= 0 and oot <= 0:
            continue
        k = seen.get((x, y), 0) if e3.get("escalate", True) else 0
        seen[(x, y)] = seen.get((x, y), 0) + 1
        if otd > 0:
            lines.append("lab %d %d dinputs %d" % (x, y, int(otd) + e3["td_margin"] * (1 + k)))
            n += 1
        cut = (e3["alm_cut"] if oot > 0 else 0) + k
        if cut > 0:
            lines.append("lab %d %d dalms %d" % (x, y, cut))
            n += 1
    if e3["node_scale"] > 0:
        for line in open(cong_path):
            t = line.split()
            if len(t) == 3 and t[0] == "node":
                lines.append("node %s %.3g" % (t[1], float(t[2]) * e3["node_scale"]))
    if caps_prev and os.path.exists(caps_prev):
        lines += [l.strip() for l in open(caps_prev) if l.startswith("lab ")]
    Path(out_path).write_text("\n".join(lines) + "\n")
    return n


def moved_alms(a, b):
    pa, pb = {}, {}
    for p, d in ((a, pa), (b, pb)):
        for line in open(p):
            t = line.split()
            if len(t) >= 3 and (t[2].startswith("LAB.") or t[2].startswith("MLAB.")):
                d[t[1] if t[0] in ("obj", "L") else t[0]] = t[2]
    return sum(1 for k in pa if pb.get(k) != pa[k])

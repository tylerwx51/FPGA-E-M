"""G4 inventory: one record per fdtd2d commit, from the commit tree and the
synth.sh / d1.sh outputs.

usage: python3 inventory.py <work-dir> <sha>...  > inventory.json

<work-dir> holds commits/<sha>/hw/fdtd2d (git archive), out/<sha> (synth.sh,
FLOW=baseline), outfix/<sha> (FLOW=fixed), <sha>.gen.rc, test-<sha>.rc.
Git questions are asked of the repository this script lives in.
"""
import collections
import json
import os
import re
import subprocess
import sys

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../../.."))
VENDOR = ("altera_pll", "sld_virtual_jtag", "altsource_probe")
OTHER_IP = ("altsyncram", "altshift_taps", "altdpram", "scfifo", "dcfifo", "altmult_add",
            "altmult_accum", "altera_mult_add", "altddio_out", "altddio_in", "altiobuf",
            "altclkctrl", "altlvds_tx", "altgx")
DEVICE_HALVES = 83820


def git(*a):
    return subprocess.run(["git", "-C", REPO] + list(a), capture_output=True, text=True).stdout


def read(p):
    try:
        return open(p).read()
    except OSError:
        return None


def strip_comments(s):
    s = re.sub(r"/\*.*?\*/", "", s, flags=re.S)
    return re.sub(r"//[^\n]*", "", s)


# ---------------------------------------------------------------- sources
def vendor_ip(proj):
    out = []
    for fn in sorted(os.listdir(os.path.join(proj, "rtl"))):
        s = strip_comments(read(os.path.join(proj, "rtl", fn)))
        for m in re.finditer(r"\b(%s)\s*#\s*\((.*?)\)\s*(\w+)\s*\(" % "|".join(VENDOR), s, re.S):
            params = dict(re.findall(r"\.(\w+)\s*\(\s*(\"[^\"]*\"|[^)]*?)\s*\)", m.group(2)))
            params = {k: v.strip('"') for k, v in params.items()}
            out.append({"module": m.group(1), "instance": m.group(3), "file": fn, "params": params})
        for m in re.finditer(r"\bsoc_system\s+(\w+)\s*\((.*?)\);", s, re.S):
            ports = re.findall(r"\.(\w+)\s*\(\s*([^)]*?)\s*\)", m.group(2))
            out.append({"module": "soc_system", "instance": m.group(1), "file": fn,
                        "ports_connected": [p for p, v in ports if v],
                        "ports_open": [p for p, v in ports if not v],
                        "ports_tied": {p: v for p, v in ports if re.match(r"^\d+'[bhd]", v)}})
        for ip in OTHER_IP:
            if re.search(r"\b%s\b" % ip, s):
                out.append({"module": ip, "file": fn})
    return out


def qsf_info(proj):
    s = read(os.path.join(proj, "fdtd2d.qsf"))
    lines = [l for l in s.splitlines() if l.strip() and not l.strip().startswith("#")]
    pins = {}
    for l in lines:
        m = re.match(r"\s*set_location_assignment\s+(PIN_\w+)\s+-to\s+(\S+)", l)
        if m:
            pins[m.group(2)] = m.group(1)
    iostd = []
    other = collections.Counter()
    glob = []
    for l in lines:
        m = re.match(r'\s*set_instance_assignment\s+-name\s+(\w+)\s+("[^"]*"|\S+)\s+-to\s+(\S+)', l)
        if m:
            if m.group(1) == "IO_STANDARD":
                iostd.append((m.group(2).strip('"'), m.group(3)))
            else:
                other[m.group(1)] += 1
            continue
        m = re.match(r'\s*set_global_assignment\s+-name\s+(\w+)\s+(.*)', l)
        if m and not m.group(1).endswith("_FILE"):
            glob.append(f"{m.group(1)}={m.group(2).strip()}")
    groups = collections.Counter(re.sub(r"\[\d+\]", "[]", p) for p in pins)
    std_by = collections.Counter()
    for st, tgt in iostd:
        std_by[st] += 1
    return {"pins": len(pins), "pin_groups": dict(sorted(groups.items())), "io_standard_assignments": dict(std_by),
            "io_standard_targets": sorted({f"{st}: {re.sub(r'\[\d+\]', '[]', t)}" for st, t in iostd}),
            "other_instance_assignments": dict(other), "globals": glob,
            "hps_ddr_pins": len({t for st, t in iostd if t.startswith("HPS_")})}


def sdc_info(proj):
    s = read(os.path.join(proj, "fdtd2d.sdc"))
    return [l.strip() for l in s.splitlines() if l.strip() and not l.strip().startswith("#")]


def make_targets(proj):
    s = read(os.path.join(proj, "Makefile"))
    return sorted(set(re.findall(r"^([a-z][\w-]*)\s*:(?!=)", s, re.M)))


def checks(proj, sha, work):
    sim = sorted(os.listdir(os.path.join(proj, "sim")))
    rs = read(os.path.join(proj, "scripts", "read_status.tcl")) or ""
    m = re.search(r"Reads the (\d+)-bit status probe", rs)
    stp = [l.split(":", 1)[1] for l in git("grep", "-l", "quartus_stp", sha, "--",
                                            "hw/fdtd2d", "tools/fdtd2d-server").split()]
    server = git("ls-tree", "--name-only", sha, "tools/fdtd2d-server/").split()
    hj = git("show", f"{sha}:tools/fdtd2d-server/host_jtag.tcl")
    trc = read(os.path.join(work, f"test-{sha}.rc"))
    tlr = read(os.path.join(work, f"testlive-{sha}.rc"))
    return {
        "sim_files": sim,
        "make_targets": make_targets(proj),
        "status_probe_bits": int(m.group(1)) if m else None,
        "status_reads": "altsource_probe instance 0 (read twice 1 s apart; optional source write = turbo)"
                        if "read_probe_data" in rs else rs[:80],
        "compare_py": os.path.exists(os.path.join(proj, "scripts", "compare.py")),
        "live_view_snap": os.path.exists(os.path.join(proj, "rtl", "snap.sv")),
        "fdtd2d_server": bool(server),
        "host_jtag_vjtag_nodes": sorted(set(re.findall(r"-instance_index\s+\$(\w+)", hj))),
        "quartus_stp_callers": [p for p in stp if not p.endswith((".md", ".html"))],
        "make_test": trc.strip() if trc else None,
        "make_test_live": tlr.strip() if tlr else None,
    }


def soc_tracking(sha):
    files = git("ls-tree", "-r", "--name-only", sha, "hw/fdtd2d").split()
    tracked = [f for f in files if "soc_system" in f or f.endswith(".qsys")]
    gi = git("show", f"{sha}:hw/fdtd2d/.gitignore").split()
    return {"tracked": tracked, "gitignored": [g for g in gi if "soc_system" in g or "qsys" in g],
            "generator": "hw/hps_ddr/make_soc.tcl" if git("ls-tree", sha, "hw/hps_ddr/make_soc.tcl").strip() else None}


# ---------------------------------------------------------------- netlists
def counts(netlist):
    if not os.path.exists(netlist):
        return None
    d = json.load(open(netlist))
    top = max(d["modules"].values(), key=lambda m: len(m.get("cells", {})))
    c = collections.Counter(x["type"] for x in top["cells"].values())
    lut = sum(c[f"MISTRAL_ALUT{i}"] for i in range(2, 7))
    r = {"LUT": lut, "ARITH": c["MISTRAL_ALUT_ARITH"], "NOT": c["MISTRAL_NOT"], "FF": c["MISTRAL_FF"],
         "MLAB": c["MISTRAL_MLAB"], "M10K": c["MISTRAL_M10K"], "MUL18X18": c["MISTRAL_MUL18X18"],
         "MUL27X27": c["MISTRAL_MUL27X27"], "IO": c["MISTRAL_IO"] + c["MISTRAL_IB"] + c["MISTRAL_OB"],
         "vendor_cells": {k: v for k, v in c.items() if not k.startswith(("MISTRAL", "$"))}}
    r["ALUT_halves"] = lut + r["ARITH"] + r["MLAB"]
    r["halves_pct"] = round(100.0 * r["ALUT_halves"] / DEVICE_HALVES, 1)
    # DSP blocks: a 27x27 takes a block, two 18x18 share one
    r["DSP_blocks_min"] = r["MUL27X27"] + (r["MUL18X18"] + 1) // 2
    return r, top


def norm(path):
    path = re.sub(r"\[\d+\]", "[*]", path)
    return re.sub(r"\.\d+\.\d+\.\d+$", "", path)


def owner(path):
    """Instance path of a mapped cell: leading identifier components, stopping
    at Yosys-made fragments (numbers, *_MISTRAL_* driver names) and 'mem'."""
    keep = []
    for c in norm(path).split("."):
        c = re.sub(r"_MISTRAL_.*$", "", c)
        if not re.match(r"^[A-Za-z_]\w*(\[\*\])?$", c) or c == "mem":
            break
        keep.append(c)
    return ".".join(keep) or "?"


def ram_blocks(top):
    g = collections.defaultdict(list)
    for n, c in top["cells"].items():
        if c["type"] in ("MISTRAL_M10K", "MISTRAL_MLAB"):
            p = c.get("parameters", {})
            ab = int(p["CFG_ABITS"], 2) if "CFG_ABITS" in p else len(c["connections"]["A1ADDR"])
            db = int(p["CFG_DBITS"], 2) if "CFG_DBITS" in p else len(c["connections"]["B1DATA"])
            init = p.get("INIT", "")
            g[(c["type"], owner(n), "1" in init)].append((ab, db))
    out = []
    for (t, n, init), v in sorted(g.items()):
        shapes = collections.Counter(f"{1 << a}x{b}" for a, b in v)
        out.append({"kind": t.replace("MISTRAL_", ""), "path": n, "blocks": len(v),
                    "block_cfg": dict(shapes), "init": init})
    return out


def dsp_use(top):
    drv = {}
    loads = collections.defaultdict(list)
    for n, c in top["cells"].items():
        pd = c.get("port_directions", {})
        for p, bits in c["connections"].items():
            for b in bits:
                if isinstance(b, int):
                    if pd.get(p) == "output":
                        drv[b] = (c["type"], p)
                    else:
                        loads[b].append((c["type"], p))
    g = collections.defaultdict(list)
    for n, c in top["cells"].items():
        if c["type"] not in ("MISTRAL_MUL18X18", "MISTRAL_MUL27X27"):
            continue
        cc = c["connections"]
        def width(bits):
            return len({b for b in bits if isinstance(b, int)})
        def regd(bits):
            v = [b for b in bits if isinstance(b, int)]
            return bool(v) and all(drv.get(b, ("", ""))[0] == "MISTRAL_FF" for b in v)
        used = [b for b in cc["Y"] if isinstance(b, int) and loads.get(b)]
        y_ff = sum(1 for b in used if all(t == "MISTRAL_FF" and p == "DATAIN" for t, p in loads[b]))
        key = owner(n)
        g[(c["type"], key)].append((width(cc["A"]), width(cc["B"]), regd(cc["A"]), regd(cc["B"]),
                                    len(used), y_ff))
    out = []
    for (t, k), v in sorted(g.items()):
        out.append({"kind": t.replace("MISTRAL_", ""), "path": k, "count": len(v),
                    "operand_bits": sorted({f"{a}x{b}" for a, b, *_ in v}),
                    "inputs_registered": f"{sum(1 for x in v if x[2] and x[3])}/{len(v)}",
                    "output_bits_used": sorted({x[4] for x in v}),
                    "output_to_ff_only": f"{sum(1 for x in v if x[4] and x[5] == x[4])}/{len(v)}"})
    return out


def rtl_memories(elab):
    """$mem_v2 cells after `proc; memory_collect` (flattened by slang): RTL arrays
    and case-statement ROMs (proc_rom)."""
    if not os.path.exists(elab):
        return None
    d = json.load(open(elab))
    top = max(d["modules"].values(), key=lambda m: len(m.get("cells", {})))
    g = collections.defaultdict(list)
    for n, c in top["cells"].items():
        if c["type"] != "$mem_v2":
            continue
        p = c["parameters"]
        i = lambda k: int(p[k], 2)
        memid = p.get("MEMID", n)
        rom = "proc_rom" in memid
        name = norm(c.get("attributes", {}).get("hdlname", memid).replace(" ", ".")) if not rom else \
            "case ROM @ " + re.sub(r"\.\d+-.*$", "", c.get("attributes", {}).get("src", "?"))
        init = p.get("INIT", "")
        g[(name, i("SIZE"), i("WIDTH"), i("RD_PORTS"), i("WR_PORTS"),
           p["RD_CLK_ENABLE"].count("1"), bool(init.replace("x", "").strip()), rom)].append(1)
    out = []
    for (name, size, width, rp, wp, rclk, init, rom), v in sorted(g.items()):
        if rp > 2 or wp > 2 or size <= 1:   # register arrays memory -nomap also collects
            continue
        out.append({"name": name, "copies": len(v), "depth": size, "width": width,
                    "rd_ports": rp, "sync_rd_ports": rclk, "wr_ports": wp, "init": init, "case_rom": rom})
    return out


def synth_meta(o):
    t = read(os.path.join(o, "synth.time")) or ""
    m = re.search(r"wall=([\d.]+)s maxrss=(\d+)kB", t)
    notes = read(os.path.join(o, "notes.txt")) or ""
    log = read(os.path.join(o, "yosys.log")) or ""
    errs = re.findall(r"^ERROR:.*$", log, re.M)
    warn = sorted(set(re.findall(r"^Warning: (Resizing cell port .*)$", log, re.M)))
    return {"wall_s": float(m.group(1)) if m else None, "maxrss_MB": int(m.group(2)) // 1024 if m else None,
            "notes": [l for l in notes.splitlines() if l.strip()], "errors": errs, "port_resizes": warn}


def record(work, sha):
    proj = os.path.join(work, "commits", sha, "hw", "fdtd2d")
    o_b = os.path.join(work, "out", sha)
    o_f = os.path.join(work, "outfix", sha)
    files = (read(os.path.join(o_b, "files.txt")) or "").split()
    subj = git("log", "-1", "--format=%ad %s", "--date=short", sha).strip()
    r = {"sha": sha, "subject": subj, "top": files[0] if files else None, "rtl": files[1:],
         "make_gen_rc": (read(os.path.join(work, f"{sha}.gen.rc")) or "?").strip(),
         "gen_files": sorted(os.listdir(os.path.join(proj, "gen"))) if os.path.isdir(os.path.join(proj, "gen")) else [],
         "vendor_ip": vendor_ip(proj), "qsf": qsf_info(proj), "sdc": sdc_info(proj),
         "checks": checks(proj, sha, work), "soc_system": soc_tracking(sha)}
    for tag, o in (("baseline", o_b), ("fixed", o_f)):
        c = counts(os.path.join(o, "fdtd2d.json"))
        r[f"synth_{tag}"] = synth_meta(o)
        if c:
            cnt, top = c
            r[f"synth_{tag}"]["counts"] = cnt
            if tag == "fixed":
                r["ram_blocks"] = ram_blocks(top)
                r["dsp"] = dsp_use(top)
    r["rtl_memories"] = rtl_memories(os.path.join(o_b, "elab.json"))
    d1 = os.path.join(o_f if os.path.exists(os.path.join(o_f, "d1.json")) else o_b, "d1.json")
    if os.path.exists(d1):
        r["d1"] = json.load(open(d1))
    return r


def main():
    work = sys.argv[1]
    json.dump([record(work, s) for s in sys.argv[2:]], sys.stdout, indent=1)
    print()


if __name__ == "__main__":
    main()

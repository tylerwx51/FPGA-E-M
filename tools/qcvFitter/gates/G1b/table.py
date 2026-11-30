"""G1b table: one row per commit, before (G4 fixed flow) and after (synth/run.sh).

usage: python3 table.py <work-dir> <sha>...

Reads <work>/before/<sha>/fdtd2d.json and <work>/after/<sha>/fdtd2d.json
(summary.py does the counting), checks the acceptance limits and the vendor
cells against the commit's RTL, and adds the simcheck result where
<work>/sim-<sha>.txt exists.
"""
import glob
import json
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SUMMARY = os.path.join(HERE, "../../synth/summary.py")
W, shas = sys.argv[1], sys.argv[2:]
LIM = {"halves": 71000, "m10k": 553, "dsp": 112, "mlab_labs": 600}


def summ(path):
    if not os.path.exists(path):
        return None
    out = subprocess.run([sys.executable, SUMMARY, path], capture_output=True, text=True).stdout
    m = re.search(r"^summary: (.*)$", out, flags=re.M)
    return json.loads(m.group(1)) if m else None


def rtl_vendor(sha):
    """Vendor instances in the commit's RTL: [(module, instance, ir width / widths)]."""
    rtl = os.path.join(W, "commits", sha, "hw/fdtd2d/rtl")
    out = []
    for fn in sorted(os.listdir(rtl)):
        s = open(os.path.join(rtl, fn)).read()
        for m in re.finditer(r"\b(altera_pll|sld_virtual_jtag|altsource_probe)\s*#\s*\((.*?)\)\s*(\w+)\s*\(", s, re.S):
            p = dict(re.findall(r"\.(\w+)\s*\(\s*\"?([^\")]*)\"?\s*\)", m.group(2)))
            out.append((m.group(1), m.group(3), p))
        for m in re.finditer(r"\bsoc_system\s+(\w+)\s*\(", s):
            out.append(("soc_system", m.group(1), {}))
    return out


def vendor_check(sha, s):
    if not s:
        return "-", False
    have = {v["cell"]: v for v in s["vendor"]}
    ok, parts = True, []
    for mod, inst, p in rtl_vendor(sha):
        v = have.get(inst)
        if not v:
            ok = False
            parts.append("%s MISSING" % inst)
            continue
        if mod == "altera_pll":
            w = v["ports"].get("outclk", 0)
            ok &= w == int(p.get("number_of_clocks", 1))
            parts.append("PLL outclk %d" % w)
        elif mod == "sld_virtual_jtag":
            w = v["ports"].get("ir_in", 0)
            ok &= w == int(p.get("sld_ir_width", 1)) and v["ports"].get("ir_out", 0) == w
            parts.append("vJTAG %s ir %d" % (inst, w))
        elif mod == "altsource_probe":
            pw, sw = v["ports"].get("probe", 0), v["ports"].get("source", 0)
            ok &= pw > 1 and sw == int(p.get("source_width", 1))
            parts.append("SP %d/%d" % (pw, sw))
        else:
            parts.append("HPS %d ports" % len(v["ports"]))
    return ", ".join(parts), ok


def sim(sha):
    """make targets that passed or failed, from <work>/sim-<sha>*.txt (simcheck.sh output;
    a commit's targets may be split over several runs)."""
    r = {}
    for fn in sorted(glob.glob(os.path.join(W, "sim-%s*.txt" % sha))):
        for t, res in re.findall(r"^make (\S+): (PASS|FAIL)", open(fn).read(), flags=re.M):
            r[t] = res
    return ", ".join("%s %s" % kv for kv in sorted(r.items())) or "not run"


def fmt(b, a, k):
    if not a:
        return "-"
    bad = a[k] > LIM[k] if k in LIM else False
    s = "%s → **%s**" % ("{:,}".format(b[k]) if b else "?", "{:,}".format(a[k]))
    return s + (" ✗" if bad else "")


print("| commit | ALUT halves (≤71,000) | M10K (≤553) | DSP blocks (≤112) | MLAB LABs (≤600) | "
      "QCV_M10K | FF | vendor cells (after) | fits | netlist sim |")
print("|---|---|---|---|---|---|---|---|---|---|")
allfit = True
for sha in shas:
    b = summ(os.path.join(W, "before", sha, "fdtd2d.json"))
    a = summ(os.path.join(W, "after", sha, "fdtd2d.json"))
    vend, vok = vendor_check(sha, a)
    fits = bool(a) and all(a[k] <= LIM[k] for k in LIM) and vok
    allfit &= fits
    print("| %s | %s | %s | %s | %s | %s | %s | %s%s | %s | %s |" % (
        sha, fmt(b, a, "halves"), fmt(b, a, "m10k"), fmt(b, a, "dsp"), fmt(b, a, "mlab_labs"),
        a["m10k_dc_tdp"] if a else "-", fmt(b, a, "ff"), vend, "" if vok else " ✗",
        "yes" if fits else "**no**", sim(sha)))
print()
print("Before: gates/G4/synth.sh FLOW=fixed (stock synth_intel_alm with the vendor-stub fix). "
      "After: tools/qcvFitter/synth/run.sh. ALUT halves = LUT + MISTRAL_ALUT_ARITH + MISTRAL_MLAB cells. "
      "DSP blocks = ceil(MUL18X18/2) + MUL27X27 + ceil(MUL9X9/3). MLAB LABs: 20 cells behind one "
      "write port and read address per LAB. QCV_M10K: M10K blocks in the new dual-clock / true-dual-port "
      "configurations (included in the M10K column).")
print()
print("All ten inside the limits: %s" % ("yes" if allfit else "NO"))

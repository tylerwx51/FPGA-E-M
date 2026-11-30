"""Resource summary of a synthesized fdtd2d netlist (run.sh output).

usage: python3 summary.py <netlist.json> [top]

Prints the acceptance numbers and one JSON line (prefix "summary: ") that
gates/G1b/run_all.sh collects:
  halves  ALUT halves = LUT cells + MISTRAL_ALUT_ARITH + MISTRAL_MLAB cells
  mlab_labs  MLAB LABs: a LAB as memory holds 32 x 20 behind one write port
          (clock, enable, address) and one read address
  m10k    M10K blocks: MISTRAL_M10K + QCV_M10K cells (one block each)
  dsp     blocks: ceil(MUL18X18 / 2) + MUL27X27 + ceil(MUL9X9 / 3)
  vendor  each black-box vendor cell with the width of every connected port
"""
import collections
import json
import sys

d = json.load(open(sys.argv[1]))
mods = d["modules"]
top = sys.argv[2] if len(sys.argv) > 2 else next(
    n for n, m in mods.items() if m.get("attributes", {}).get("top") in (1, "1", "00000000000000000000000000000001"))


def expand(mod, path, out):
    """Cells of mod with instances of kept modules (hierarchical mode, hier.py) expanded."""
    for cn, c in mods[mod]["cells"].items():
        t = c["type"]
        if t in mods and "cells" in mods[t] and not mods[t].get("attributes", {}).get("blackbox"):
            expand(t, path + cn + ".", out)
        else:
            out.append((path, path + cn, c))


flat = []
expand(top, "", flat)
cells = {name: c for _, name, c in flat}
n = collections.Counter(c["type"] for c in cells.values())

lut = sum(n["MISTRAL_ALUT%d" % i] for i in range(2, 7))
arith, mlab = n["MISTRAL_ALUT_ARITH"], n["MISTRAL_MLAB"]
groups = collections.Counter()
for path, _, c in flat:
    if c["type"] == "MISTRAL_MLAB":
        cn = c["connections"]
        groups[(path, tuple(cn["CLK1"]), tuple(cn["A1EN"]), tuple(cn["A1ADDR"]), tuple(cn["B1ADDR"]))] += 1
labs = sum(-(-v // 20) for v in groups.values())
m10k = n["MISTRAL_M10K"] + n["QCV_M10K"]
dsp = -(-n["MISTRAL_MUL18X18"] // 2) + n["MISTRAL_MUL27X27"] + -(-n["MISTRAL_MUL9X9"] // 3)

vendor = []
for name, c in sorted(cells.items()):
    t = c["type"]
    if t.startswith("$paramod") or t in ("altera_pll", "sld_virtual_jtag", "altsource_probe", "soc_system"):
        base = t.split("\\")[1] if t.startswith("$paramod") else t
        vendor.append({"cell": name, "type": base,
                       "ports": {p: len(b) for p, b in sorted(c["connections"].items())}})

s = {"halves": lut + arith + mlab, "lut": lut, "arith": arith, "mlab_cells": mlab, "mlab_labs": labs,
     "m10k": m10k, "m10k_dc_tdp": n["QCV_M10K"], "dsp": dsp, "mul18": n["MISTRAL_MUL18X18"],
     "mul27": n["MISTRAL_MUL27X27"], "mul9": n["MISTRAL_MUL9X9"], "ff": n["MISTRAL_FF"],
     "not": n["MISTRAL_NOT"], "vendor": vendor}
print("ALUT halves %d (LUT %d + arith %d + MLAB %d) of 83,820; limit 71,000" % (s["halves"], lut, arith, mlab))
print("M10K %d (QCV_M10K %d) of 553; DSP blocks %d of 112 (%d x18 + %d x27 + %d x9); MLAB %d LABs (limit 600); FF %d"
      % (m10k, n["QCV_M10K"], dsp, s["mul18"], s["mul27"], s["mul9"], labs, s["ff"]))
for v in vendor:
    print("  vendor %-14s %-18s %s" % (v["type"], v["cell"], " ".join("%s:%d" % kv for kv in v["ports"].items())))
print("summary: " + json.dumps(s))

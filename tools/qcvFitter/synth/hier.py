#!/usr/bin/env python3
"""Hierarchical synthesis mode (D1, docs/modules.md): which modules stay units.

  hier.py plan <elab.json> <top> <out-prefix>
      Reads the design as elaborated with `read_slang --keep-hierarchy` and
      `proc` (one module per instance), groups instances of the same source
      module by content, decides which modules to keep, and writes
        <out-prefix>.ys    Yosys commands: one module per kept variant,
                           instances retargeted to it, keep_hierarchy set
        <out-prefix>.json  the decision, per source module and variant
        <out-prefix>.txt   the same as a table (also printed)
  hier.py ties <in.json> <out.json>
      After synthesis: constant or unconnected input bits of kept-module
      instances get a driver cell (MISTRAL_ALUT2, LUT 0000 or 1111) per
      instance and polarity, so every instance of a module is the same
      netlist with real nets on all of its ports.
  hier.py report <netlist.json> [flat.json]
      Totals per module and boundary nets (count and fanout) per instance.

Keep rule (env, all optional):
  QCV_HIER_KEEP  source module names always kept (space separated)
  QCV_HIER_FLAT  source module names never kept
  QCV_HIER_MIN   size threshold in output bits of the elaborated cells,
                 summed over the subtree (default 1000)
A variant of a source module is kept automatically when it is instantiated at
least twice and is at least QCV_HIER_MIN bits; QCV_HIER_KEEP keeps every
variant of the named modules. A module is never kept (QCV_HIER_KEEP fails) when its subtree holds an I/O
pad, a clock buffer or vendor/JTAG IP, or when it has an inout port: those
stay at the top. A variant is one distinct elaborated body (one parameter
set, or several that elaborate identically). Kept modules may nest.
"""
import collections
import hashlib
import json
import os
import re
import sys

AUTO = re.compile(r"\$(\d+)(?=[_.\[$]|$)")
# Never inside a kept module (stay at the top, docs/modules.md 2).
VENDOR = {"soc_system", "altera_pll", "qcv_sld_node", "cyclonev_jtag", "sld_virtual_jtag", "altsource_probe",
          "qcv_sld_hub", "MISTRAL_IB", "MISTRAL_OB", "MISTRAL_IO", "MISTRAL_CLKBUF"}


def truthy(v):
    """A Yosys JSON attribute value (int or bit string) that is set."""
    return v is not None and str(v).strip("0 ") != ""


def is_def(mods, t):
    """t names a module definition in the JSON (not a black box / library cell)."""
    m = mods.get(t)
    return m is not None and "cells" in m and not truthy(m.get("attributes", {}).get("blackbox"))


def base(t):
    """Source module of a slang-uniquified module name: 'mac$d1_top.u_m16_0' -> 'mac'."""
    if t.startswith("$"):
        return t
    return t.split("$", 1)[0]


class Design:
    def __init__(self, path, top):
        self.d = json.load(open(path))
        self.mods = self.d["modules"]
        self.top = top
        self.memo = {}
        self.sizes = {}
        self.vend = {}

    def is_bb(self, name):
        return not is_def(self.mods, name)

    def canon(self, name):
        """Content hash: names with auto numbers renumbered by rank, submodules by their own hash."""
        if name in self.memo:
            return self.memo[name]
        m = self.mods[name]
        cells, nets = m.get("cells", {}), m.get("netnames", {})
        # Ranks per name family (the text since the previous '$'): Yosys's
        # counters are global, so "$procmux$21" in one instance is
        # "$procmux$19" in an identical one; one rank over all numbers keeps
        # them apart when other families' numbers interleave (D2).
        def fam(k, mo):
            return k[k.rfind("$", 0, mo.start()) + 1:mo.start()]

        nums = {}
        for k in list(cells) + list(nets):
            for mo in AUTO.finditer(k):
                nums.setdefault(fam(k, mo), set()).add(int(mo.group(1)))
        rank = {f: {v: i for i, v in enumerate(sorted(ns))} for f, ns in nums.items()}

        def rn(k):
            return AUTO.sub(lambda mo: "$%d" % rank[fam(k, mo)][int(mo.group(1))], k)

        bitname = {}
        for wn, w in sorted(((rn(k), v) for k, v in nets.items()), key=lambda e: e[0]):
            for i, b in enumerate(w["bits"]):
                if isinstance(b, int) and b not in bitname:
                    bitname[b] = "%s[%d]" % (wn, i)

        def sig(bits):
            return [b if isinstance(b, str) else bitname.get(b, "?") for b in bits]

        parts = []
        for pn, p in sorted(m.get("ports", {}).items()):
            parts.append(("port", pn, p["direction"], sig(p["bits"])))
        for cn, c in sorted(((rn(k), v) for k, v in cells.items()), key=lambda e: e[0]):
            t = c["type"]
            sub = self.canon(t) if (t in self.mods and not self.is_bb(t)) else base(t)
            parts.append(("cell", cn, sub, sorted(c.get("parameters", {}).items()),
                          sorted((k, sig(v)) for k, v in c["connections"].items())))
        h = hashlib.sha256(json.dumps(parts, sort_keys=True).encode()).hexdigest()[:16]
        self.memo[name] = h
        return h

    def size(self, name):
        """Output bits of the cells in the subtree (submodule instances counted by their own size)."""
        if name in self.sizes:
            return self.sizes[name]
        m = self.mods[name]
        n = 0
        for c in m.get("cells", {}).values():
            t = c["type"]
            if t in self.mods and not self.is_bb(t):
                n += self.size(t)
                continue
            dirs = c.get("port_directions", {})
            for p, bits in c["connections"].items():
                if dirs.get(p) == "output":
                    n += len(bits)
        self.sizes[name] = n
        return n

    def vendor(self, name):
        """Name of vendor IP / pad / JTAG cell type in the subtree, or ''."""
        if name in self.vend:
            return self.vend[name]
        r = ""
        for c in self.mods[name].get("cells", {}).values():
            t = c["type"]
            if base(t) in VENDOR:
                r = base(t)
            elif t in self.mods and not self.is_bb(t):
                r = self.vendor(t)
            if r:
                break
        self.vend[name] = r
        return r

    def inout(self, name):
        return any(p["direction"] == "inout" for p in self.mods[name].get("ports", {}).values())

    def instances(self):
        """(path, module) for every non-blackbox instance under the top, depth first."""
        out = []

        def walk(mod, path):
            for cn, c in sorted(self.mods[mod].get("cells", {}).items()):
                t = c["type"]
                if t in self.mods and not self.is_bb(t):
                    p = cn if not path else path + "." + cn
                    out.append((p, t))
                    walk(t, p)
        walk(self.top, "")
        return out


def words(env):
    return set(os.environ.get(env, "").split())


def plan(elab, top, prefix):
    D = Design(elab, top)
    keep_names, flat_names = words("QCV_HIER_KEEP"), words("QCV_HIER_FLAT")
    vmin = int(os.environ.get("QCV_HIER_MIN", "1000"))
    insts = D.instances()
    by_base = collections.OrderedDict()
    for path, mod in insts:
        b = base(mod)
        h = D.canon(mod)
        by_base.setdefault(b, collections.OrderedDict()).setdefault(h, []).append((path, mod))
    for k in keep_names - set(by_base):
        sys.exit("hier.py: QCV_HIER_KEEP names %s, which is not instantiated under %s" % (k, top))
    decisions = []
    kept = {}
    for b, variants in by_base.items():
        n = sum(len(v) for v in variants.values())
        vend = next((D.vendor(v[0][1]) for v in variants.values() if D.vendor(v[0][1])), "")
        io = any(D.inout(v[0][1]) for v in variants.values())
        block = ""
        if vend:
            block = "holds %s (stays at the top)" % vend
        elif io:
            block = "has an inout port"
        elif b in flat_names:
            block = "QCV_HIER_FLAT"
        if b in keep_names and block:
            sys.exit("hier.py: QCV_HIER_KEEP names %s, which cannot be kept: %s" % (b, block))
        vs = []
        for h, members in variants.items():
            sz = D.size(members[0][1])
            if block:
                keep, why = False, block
            elif b in keep_names:
                keep, why = True, "QCV_HIER_KEEP"
            elif len(members) < 2:
                keep, why = False, "one instance"
            elif sz < vmin:
                keep, why = False, "size %d < QCV_HIER_MIN %d" % (sz, vmin)
            else:
                keep, why = True, "%d instances, size %d >= %d" % (len(members), sz, vmin)
            name = b if len(variants) == 1 else "%s$h%s" % (b, h[:8])
            vs.append({"hash": h, "module": name if keep else None, "keep": keep, "why": why, "size": sz,
                       "instances": [p for p, _ in members]})
            if keep:
                kept[h] = (name, sorted({m for _, m in members}))
        decisions.append({"source": b, "instances": n, "variants": vs})

    # Yosys commands: rename one member of each kept variant to its module name, retarget
    # the instances of every member to it, protect it from flatten.
    ys = ["# D1 hierarchical mode, generated by synth/hier.py plan"]
    for h, (name, members) in sorted(kept.items(), key=lambda e: e[1][0]):
        if name in D.mods and name not in members:
            sys.exit("hier.py: module name %s is taken" % name)
        if name not in members:
            ys.append("rename %s %s" % (members[0], name))
            ys.append("chtype -map %s %s" % (members[0], name))
        for m in members[1:] if name not in members else [x for x in members if x != name]:
            ys.append("chtype -map %s %s" % (m, name))
        ys.append("setattr -mod -set keep_hierarchy 1 %s" % name)
    ys.append("hierarchy -top %s" % top)
    open(prefix + ".ys", "w").write("\n".join(ys) + "\n")
    json.dump({"top": top, "min": vmin, "modules": decisions}, open(prefix + ".json", "w"), indent=1)
    lines = ["%-24s %4s %5s  %s" % ("source module", "inst", "vars", "variant: kept as / instances / size / why")]
    for d in decisions:
        lines.append("%-24s %4d %5d" % (d["source"], d["instances"], len(d["variants"])))
        for v in d["variants"]:
            lines.append("    %-22s %4d %7d  %s" % (v["module"] or "(flattened)", len(v["instances"]), v["size"],
                                                   v["why"] + ("" if len(v["instances"]) > 1 else
                                                               " (" + v["instances"][0] + ")")))
    open(prefix + ".txt", "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


def kept_modules(d):
    return {n for n, m in d["modules"].items()
            if is_def(d["modules"], n) and truthy(m.get("attributes", {}).get("keep_hierarchy"))}


def tie_cell(v, bit):
    return {"hide_name": 0, "type": "MISTRAL_ALUT2",
            "parameters": {"LUT": "1111" if v else "0000"},
            "attributes": {"qcv_tie": "00000000000000000000000000000001"},
            "port_directions": {"A": "input", "B": "input", "Q": "output"},
            "connections": {"A": ["0"], "B": ["0"], "Q": [bit]}}


def max_bit(m):
    top_bit = 1
    for w in list(m.get("netnames", {}).values()) + list(m.get("ports", {}).values()):
        for b in w["bits"]:
            if isinstance(b, int):
                top_bit = max(top_bit, b)
    for c in m.get("cells", {}).values():
        for bits in c["connections"].values():
            for b in bits:
                if isinstance(b, int):
                    top_bit = max(top_bit, b)
    return top_bit


def runs(consts):
    """["0=0", "1=0", "2=1"] -> "[1:0]=0 [2]=1" (bit ranges with one value)."""
    out, i = [], 0
    items = [(int(c.split("=")[0]), c.split("=")[1]) for c in consts]
    while i < len(items):
        j = i
        while j + 1 < len(items) and items[j + 1][0] == items[j][0] + 1 and items[j + 1][1] == items[i][1]:
            j += 1
        lo, hi = items[i][0], items[j][0]
        out.append(("[%d:%d]" % (hi, lo) if hi != lo else "[%d]" % lo) + "=" + items[i][1])
        i = j + 1
    return " ".join(out)


def ties(src, dst):
    """Constant or open input bits at kept instances, and constant output bits of
    kept modules, get a driver cell, so a kept module's ports are real nets on
    both sides (docs/modules.md 3)."""
    d = json.load(open(src))
    mods = d["modules"]
    kept = kept_modules(d)
    notes = []
    # 1. inside kept modules: output port bits that are constants
    for mn in sorted(kept):
        m = mods[mn]
        top_bit = max_bit(m)
        tie = {}
        for pn, p in sorted(m["ports"].items()):
            if p["direction"] != "output":
                continue
            for i, b in enumerate(p["bits"]):
                if isinstance(b, int):
                    continue
                v = 1 if b == "1" else 0
                if v not in tie:
                    top_bit += 1
                    tie[v] = top_bit
                    m["cells"]["$qcv_tie%d" % v] = tie_cell(v, top_bit)
                p["bits"][i] = tie[v]
                notes.append("%s: output %s[%d] is constant %s inside the module" % (mn, pn, i, b))
            if pn in m.get("netnames", {}):
                m["netnames"][pn]["bits"] = p["bits"]
    # 2. at kept instances: constant, x/z or open input bits
    for mn, m in mods.items():
        if "cells" not in m:
            continue
        top_bit = max_bit(m)
        new_cells = {}
        for cn, c in sorted(m["cells"].items()):
            if c["type"] not in kept:
                continue
            ports = mods[c["type"]]["ports"]
            tie = {}
            for pn, p in sorted(ports.items()):
                if p["direction"] != "input":
                    continue
                bits = c["connections"].get(pn, [])
                bits = bits + ["x"] * (len(p["bits"]) - len(bits))
                consts = []
                for i, b in enumerate(bits):
                    if isinstance(b, int):
                        continue
                    consts.append("%d=%s" % (i, b))
                    v = 1 if b == "1" else 0  # x, z and unconnected tie low
                    if v not in tie:
                        top_bit += 1
                        tie[v] = top_bit
                        tn = "%s$qcv_tie%d" % (cn, v)
                        new_cells[tn] = tie_cell(v, top_bit)
                        m["netnames"][tn + "_q"] = {"hide_name": 0, "bits": [top_bit], "attributes": {}}
                    bits[i] = tie[v]
                if consts:
                    notes.append("%s: instance %s input %s: %s" % (mn, cn, pn, runs(consts)))
                c["connections"][pn] = bits
        m["cells"].update(new_cells)
    json.dump(d, open(dst, "w"), indent=None)
    for n in notes:
        print("ties: " + n)
    if not notes:
        print("ties: none needed")


# ---- report

HALF = {"MISTRAL_ALUT2", "MISTRAL_ALUT3", "MISTRAL_ALUT4", "MISTRAL_ALUT5", "MISTRAL_ALUT6", "MISTRAL_ALUT_ARITH",
        "MISTRAL_MLAB"}  # as summary.py


def totals(d, name, memo):
    if name in memo:
        return memo[name]
    m = d["modules"][name]
    t = collections.Counter()
    for c in m.get("cells", {}).values():
        ty = c["type"]
        if is_def(d["modules"], ty) and ty != name:
            t.update(totals(d, ty, memo))
            continue
        t[ty] += 1
    memo[name] = t
    return t


def summarize(t):
    halves = sum(v for k, v in t.items() if k in HALF)
    m10k = t["MISTRAL_M10K"] + t["QCV_M10K"]
    mlab = t["MISTRAL_MLAB"]
    dsp = t["MISTRAL_MUL27X27"] + (t["MISTRAL_MUL18X18"] + t["MISTRAL_MUL9X9"] + 1) // 2
    return {"alut_halves": halves, "lut": sum(v for k, v in t.items() if k.startswith("MISTRAL_ALUT") and k != "MISTRAL_ALUT_ARITH"),
            "arith": t["MISTRAL_ALUT_ARITH"], "ff": t["MISTRAL_FF"], "m10k": m10k, "mlab_cells": mlab,
            "mlab_labs_min": (mlab + 19) // 20, "mul18": t["MISTRAL_MUL18X18"], "mul27": t["MISTRAL_MUL27X27"],
            "mul9": t["MISTRAL_MUL9X9"], "dsp_min": dsp}


def report(path, flat=None):
    d = json.load(open(path))
    mods = d["modules"]
    top = next(n for n, m in mods.items() if truthy(m.get("attributes", {}).get("top")))
    kept = kept_modules(d)
    memo = {}
    out = {"top": top, "total": summarize(totals(d, top, memo)), "modules": {}}
    tm = mods[top]
    # fanout of each top net bit: sinks among top cells (input pins) + kept-instance inputs
    sinks = collections.Counter()
    for c in tm["cells"].values():
        dirs = c.get("port_directions") or {}
        ports = mods[c["type"]]["ports"] if c["type"] in kept else None
        for p, bits in c["connections"].items():
            dr = ports[p]["direction"] if ports else dirs.get(p)
            if dr != "output":
                for b in bits:
                    if isinstance(b, int):
                        sinks[b] += 1
    for pn, p in tm["ports"].items():
        if p["direction"] != "input":
            for b in p["bits"]:
                if isinstance(b, int):
                    sinks[b] += 1
    for k in sorted(kept):
        insts = [(cn, c) for cn, c in tm["cells"].items() if c["type"] == k]
        ports = mods[k]["ports"]
        per = []
        for cn, c in insts:
            nin = nout = 0
            fo = []
            ext_in = set()
            for pn, bits in c["connections"].items():
                for b in bits:
                    if not isinstance(b, int):
                        continue
                    if ports[pn]["direction"] == "input":
                        ext_in.add(b)
                    else:
                        nout += 1
                        fo.append(sinks[b])
            nin = len(ext_in)
            # fanout of the nets entering: how many sinks they have elsewhere (outside this instance)
            fin = [sinks[b] - sum(1 for pn, bits in c["connections"].items()
                                  if ports[pn]["direction"] == "input" for x in bits if x == b) for b in ext_in]
            per.append({"inst": cn, "in_nets": nin, "out_nets": nout,
                        "in_fanout_outside_max": max(fin) if fin else 0,
                        "in_fanout_outside_mean": round(sum(fin) / len(fin), 2) if fin else 0,
                        "out_fanout_max": max(fo) if fo else 0,
                        "out_fanout_mean": round(sum(fo) / len(fo), 2) if fo else 0})
        out["modules"][k] = {"instances": len(insts), "per_instance": summarize(totals(d, k, memo)),
                             "port_bits": sum(len(p["bits"]) for p in ports.values()), "boundary": per}
    inst_sum = collections.Counter()
    for k, v in out["modules"].items():
        for f, x in v["per_instance"].items():
            inst_sum[f] += x * v["instances"]
    out["rest"] = {f: out["total"][f] - inst_sum[f] for f in out["total"]}
    if flat:
        fd = json.load(open(flat))
        ftop = next(n for n, m in fd["modules"].items() if truthy(m.get("attributes", {}).get("top")))
        out["flat_total"] = summarize(totals(fd, ftop, {}))
    json.dump(out, sys.stdout, indent=1)
    print()


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[:1] == ["plan"] and len(a) == 4:
        plan(a[1], a[2], a[3])
    elif a[:1] == ["ties"] and len(a) == 3:
        ties(a[1], a[2])
    elif a[:1] == ["report"] and len(a) in (2, 3):
        report(a[1], a[2] if len(a) == 3 else None)
    else:
        sys.exit(__doc__)

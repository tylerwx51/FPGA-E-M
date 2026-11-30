"""D1 check: do the fdtd_engine instances elaborate to one netlist?

usage: python3 d1.py <kh.json> [<synth netlist.json>]

kh.json is `read_slang --keep-hierarchy` + `hierarchy` output (see d1.sh).
yosys-slang uniquifies every instance into its own module
(fdtd_engine$fdtd2d_top.u_core.g_eng[N].u_eng), so variants are counted by
content: each module is canonicalised (cells sorted by name; submodule types
with the instance-path suffix stripped; parameters; connections as
(wire name, bit) or constants; port list) and hashed, recursively including
its submodules. Then the fdtd_core cells of type fdtd_engine$* are checked for
constant bits on their input ports, which would make flattened copies differ
after constant propagation.

If a synthesized flat netlist is given, per-engine cell-type counts are
compared as well (cells grouped by the g_eng[N] in their hdlname).
"""
import collections
import hashlib
import json
import re
import sys


AUTO = re.compile(r"\$(\d+)(?=_|$)")


def base(t):
    return t.split("$", 1)[0] if not t.startswith("$") else t


def canon(mods, name, memo):
    if name in memo:
        return memo[name]
    m = mods[name]
    # auto names ($procmux$24635, $procmux$24636_CMP) are numbered globally;
    # (plus slang's per-module $1, $2 ...); replace each number by its rank
    nums = sorted({int(x) for k in list(m["cells"]) + list(m["netnames"])
                   for x in AUTO.findall(k)})
    rank = {v: i for i, v in enumerate(nums)}
    rn = lambda k: AUTO.sub(lambda mo: "$%d" % rank[int(mo.group(1))], k)
    m = {"ports": m["ports"], "memories": m.get("memories", {}),
         "cells": {rn(k): v for k, v in m["cells"].items()},
         "netnames": {rn(k): v for k, v in m["netnames"].items()}}
    bitname = {}
    for wn, w in sorted(m["netnames"].items()):
        for i, b in enumerate(w["bits"]):
            if isinstance(b, int) and b not in bitname:
                bitname[b] = f"{wn}[{i}]"

    def sig(bits):
        return [b if isinstance(b, str) else bitname.get(b, "?") for b in bits]

    parts = []
    for pn, p in sorted(m["ports"].items()):
        parts.append(("port", pn, p["direction"], len(p["bits"])))
    for cn, c in sorted(m["cells"].items()):
        t = c["type"]
        sub = canon(mods, t, memo) if t in mods else base(t)
        parts.append(("cell", cn, base(t), sub,
                      sorted(c.get("parameters", {}).items()),
                      sorted((k, sig(v)) for k, v in c["connections"].items())))
    for mn, mm in sorted(m.get("memories", {}).items()):
        parts.append(("mem", mn, mm.get("width"), mm.get("size")))
    h = hashlib.sha256(json.dumps(parts, sort_keys=True).encode()).hexdigest()[:16]
    memo[name] = h
    return h


def main():
    d = json.load(open(sys.argv[1]))
    mods = d["modules"]
    memo = {}
    eng = sorted((n for n in mods if n.startswith("fdtd_engine")),
                 key=lambda n: int(re.search(r"g_eng\[(\d+)\]", n).group(1)))
    hashes = collections.OrderedDict((n, canon(mods, n, memo)) for n in eng)
    groups = collections.defaultdict(list)
    for n, h in hashes.items():
        groups[h].append(int(re.search(r"g_eng\[(\d+)\]", n).group(1)))
    out = {"engine_modules": len(eng), "distinct_bodies": len(groups),
           "groups": {h: v for h, v in groups.items()}}

    # parameter values the engines were elaborated with (slang keeps none on
    # the uniquified module; read them from the source-level parameter list)
    core = [n for n in mods if n.startswith("fdtd_core")]
    consts = {}
    if core:
        cm = mods[core[0]]
        for cn, c in cm["cells"].items():
            if not c["type"].startswith("fdtd_engine"):
                continue
            g = int(re.search(r"g_eng\[(\d+)\]", c["type"]).group(1))
            pd = mods[c["type"]]["ports"]
            cc = {}
            for pn, bits in c["connections"].items():
                if pd[pn]["direction"] != "input":
                    continue
                k = [i for i, b in enumerate(bits) if isinstance(b, str)]
                if k:
                    cc[pn] = {"const_bits": len(k), "of": len(bits),
                              "value": "".join(str(bits[i]) for i in reversed(k))}
            if c.get("parameters"):
                cc["_parameters"] = c["parameters"]
            consts[g] = cc
    out["instance_constant_inputs"] = {g: v for g, v in sorted(consts.items()) if v}
    out["instances_checked"] = len(consts)

    if len(sys.argv) > 2:
        n = json.load(open(sys.argv[2]))
        top = n["modules"][[k for k in n["modules"] if not n["modules"][k].get("attributes", {}).get("blackbox")
                            and "cells" in n["modules"][k] and len(n["modules"][k]["cells"]) > 1000][0]]
        per = collections.defaultdict(collections.Counter)
        for cn, c in top["cells"].items():
            hn = c.get("attributes", {}).get("hdlname", cn)
            mm = re.search(r"g_eng\[(\d+)\]", hn)
            if mm:
                per[int(mm.group(1))][c["type"]] += 1
        sig = collections.defaultdict(list)
        for g, c in sorted(per.items()):
            sig[json.dumps(sorted(c.items()))].append(g)
        out["synth_per_engine_count_classes"] = [
            {"engines": v, "cells": dict(json.loads(k))} for k, v in sig.items()]
    json.dump(out, sys.stdout, indent=1)
    print()


if __name__ == "__main__":
    main()

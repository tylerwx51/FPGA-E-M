#!/usr/bin/env python3
"""Variants of a hierarchical netlist for test_d1 (D1 module hash).

  variants.py <in.json> <module> <permuted.json> <mutated.json>

permuted: the same netlist with the modules, cells and netnames of every
module written in reverse order (ports keep their order; they are the
module's interface). Every hash must stay the same.
mutated:  one LUT bit of one cell of <module> flipped. That module's hash
and the design hash must change; the other modules' hashes must not.
"""
import json
import sys

src, mod, perm, mut = sys.argv[1:5]
d = json.load(open(src))


def rev(o):
    return dict(reversed(list(o.items())))


p = {"creator": d.get("creator", ""), "modules": {}}
for name, m in reversed(list(d["modules"].items())):
    m2 = dict(m)
    for k in ("cells", "netnames"):
        if k in m2:
            m2[k] = rev(m2[k])
    p["modules"][name] = m2
json.dump(p, open(perm, "w"))

m = d["modules"][mod]
for cn in sorted(m["cells"]):
    c = m["cells"][cn]
    key = "LUT" if "LUT" in c.get("parameters", {}) else "LUT0" if "LUT0" in c.get("parameters", {}) else None
    if key:
        v = c["parameters"][key]
        c["parameters"][key] = v[:-1] + ("1" if v[-1] == "0" else "0")
        print("mutated %s.%s %s: %s -> %s" % (mod, cn, key, v, c["parameters"][key]))
        break
else:
    sys.exit("no LUT cell in " + mod)
json.dump(d, open(mut, "w"))

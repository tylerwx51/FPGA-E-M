#!/usr/bin/env python3
"""F2b test fixture: sample M10K cells from the Yosys flow's netlists.

  extract.py <out.json> <commit>=<netlist.json>...

For each netlist, every MISTRAL_M10K / QCV_M10K cell is classed by its type,
parameters other than INIT, whether INIT has a 1, and the pattern of its
connections (each bit a net or which constant). The first cell of each class
(over all netlists) is kept, its nets renamed per cell, and written to one
small Yosys JSON netlist with the library modules it needs. A read data net
that something reads in the source netlist becomes a top-level output, so that
the reader sees it as read there too (it decides whether a constant write bit
needs a pin). Counts per
commit and class go into the top module's attribute "f2b_counts".
"""
import json
import sys


def main():
    out = sys.argv[1]
    keep, counts, libs = {}, {}, {}
    for arg in sys.argv[2:]:
        sha, path = arg.split("=", 1)
        d = json.load(open(path))
        mods = d["modules"]
        top = [m for m in mods.values() if m.get("attributes", {}).get("top")][0]
        read = set()
        for c in top["cells"].values():
            dirs = c.get("port_directions", {})
            for k, v in c["connections"].items():
                if dirs.get(k) != "output":
                    read.update(b for b in v if isinstance(b, int))
        for prt in top["ports"].values():
            if prt["direction"] != "input":
                read.update(b for b in prt["bits"] if isinstance(b, int))
        for name in ("QCV_M10K", "MISTRAL_M10K"):
            if name in mods:
                libs.setdefault(name, mods[name])
        for n, c in top["cells"].items():
            if c["type"] not in ("QCV_M10K", "MISTRAL_M10K"):
                continue
            p = c["parameters"]
            params = tuple(sorted((k, v) for k, v in p.items() if k != "INIT"))
            init1 = "1" in p.get("INIT", "")
            pat = tuple(sorted((k, tuple("n" if isinstance(b, int) else b for b in v)) for k, v in c["connections"].items()))
            key = (c["type"], params, init1, pat)
            counts.setdefault(sha, {}).setdefault(repr(key), 0)
            counts[sha][repr(key)] += 1
            if key not in keep:
                dirs = c.get("port_directions", {})
                rd = {k: [isinstance(b, int) and b in read for b in v]
                      for k, v in c["connections"].items() if dirs.get(k) == "output"}
                keep[key] = (sha, n, c, rd)
    cells, netnames, ports = {}, {}, {}
    nid = [10]
    for i, (key, (sha, n, c, rd)) in enumerate(sorted(keep.items(), key=lambda e: (e[1][0], e[1][1]))):
        local = {}
        conns = {}
        for k, v in c["connections"].items():
            bits = []
            for b in v:
                if isinstance(b, int):
                    if b not in local:
                        local[b] = nid[0]
                        nid[0] += 1
                    bits.append(local[b])
                else:
                    bits.append(b)
            conns[k] = bits
        cname = f"{sha}.{n}"
        cells[cname] = {"hide_name": 0, "type": c["type"], "parameters": c["parameters"],
                        "attributes": {}, "port_directions": c.get("port_directions", {}), "connections": conns}
        for k, bits in conns.items():
            for j, b in enumerate(bits):
                if isinstance(b, int):
                    netnames[f"c{i}.{k}[{j}]"] = {"hide_name": 0, "bits": [b], "attributes": {}}
                    if k in rd and rd[k][j]:
                        ports[f"c{i}_{k}_{j}"] = {"direction": "output", "bits": [b]}
    total = {sha: sum(v.values()) for sha, v in counts.items()}
    top = {"attributes": {"top": "00000000000000000000000000000001", "f2b_counts": json.dumps(total)},
           "ports": ports, "cells": cells, "netnames": netnames}
    mods = {"flow_m10k_cells": top}
    mods.update(libs)
    json.dump({"creator": "tests/f2b/extract.py", "modules": mods}, open(out, "w"), indent=1, sort_keys=True)
    print(f"{len(cells)} sample cells from {len(sys.argv) - 2} netlists; M10K cells per commit: {total}")


if __name__ == "__main__":
    main()

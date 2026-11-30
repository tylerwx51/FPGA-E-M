#!/usr/bin/env python3
"""bitsim: where the fields live in a qcvFitter bitstream (commits without the HPS).

    m10k_fields.py map <netlist.json> <fit prefix> <commit.json> <out map.json>
    m10k_fields.py assemble <map.json> <run dir>

8703173 keeps Ez, Hx and Hy in on-chip RAM (u_core.u_ez/u_hx/u_hy: WORDS
words of WIDTH bits). Yosys splits each memory into MISTRAL_M10K cells
(`<memory>.mem.<i>.0.0`, every one the memory's full depth); the read data
of cell lane j is the net bit `<memory>.<read_data>[k]`, so the cell holds bit
k of every word. The fit's .pack names the block of each cell and its .place
the site; `qcvfitter unfit` names a decoded block M10K_<x>_<y> and keeps the
cell's lanes and address bits (asm(unfit(x)) = x, docs/m10k.md). So logical
bit k of word w of a field is lane j of word w of block M10K_<x>_<y>.

`map` writes that table (it refuses a cell whose depth is not the memory's,
or a lane it cannot name, or a bit that no lane holds); `assemble` turns the
per-block dumps of a run (bs_dump: <run>/m10k/<cell>.hex) into
<run>/build/sim_<field>.hex, as hw/fdtd2d/sim/sim_top.sv's $writememh writes
them (word 0 first, one word per line).
"""
import json
import os
import re
import sys


def bits_of(netnames, name):
    v = netnames.get(name)
    return v["bits"] if v else None


def make_map(netlist, prefix, cfg_path, out):
    cfg = json.load(open(cfg_path))
    f = cfg["fields"]
    words, width, rd = f["words"], f["width"], f["read_data"]
    nl = json.load(open(netlist))
    (top,) = [n for n, m in nl["modules"].items() if m.get("attributes", {}).get("top")] or list(nl["modules"])[:1]
    mod = nl["modules"][top]
    # pack: block -> ram cell; place: block -> site
    ram_block = {}
    for line in open(prefix + ".pack"):
        t = line.split()
        if len(t) >= 4 and t[0] == "block" and t[2] == "M10K":
            for r in t[3:]:
                if r.startswith("ram="):
                    ram_block[r[4:]] = t[1]
    site = {}
    for line in open(prefix + ".place"):
        t = line.split()
        if len(t) >= 3 and t[0] == "obj":
            site[t[1]] = t[2]
    res = {"words": words, "width": width, "fields": {}, "cells": []}
    errors = []
    for name in ("ez", "hx", "hy"):
        mem = f[name]
        rbits = bits_of(mod["netnames"], mem + "." + rd)
        if rbits is None or len(rbits) != width:
            errors.append(f"{name}: no {width}-bit net {mem}.{rd} in the netlist")
            continue
        pos = {b: i for i, b in enumerate(rbits)}
        lanes = [None] * width
        pat = re.compile(re.escape(mem) + r"\.mem\.\d+\.0\.0$")
        for cn, c in mod["cells"].items():
            if c["type"] != "MISTRAL_M10K" or not pat.match(cn):
                continue
            p = c["parameters"]
            ab, db = int(p["CFG_ABITS"], 2), int(p["CFG_DBITS"], 2)
            if 1 << ab != words:
                errors.append(f"{cn}: {1 << ab} words, the memory has {words}")
                continue
            blk = ram_block.get(cn)
            st = site.get(blk or "")
            m = re.match(r"M10K\.(\d+)\.(\d+)\.0$", st or "")
            if not m:
                errors.append(f"{cn}: no M10K site in the fit ({blk}, {st})")
                continue
            dec = f"M10K_{m.group(1)}_{m.group(2)}"
            res["cells"].append(dec)
            for j, b in enumerate(c["connections"]["B1DATA"]):
                k = pos.get(b)
                if k is None:
                    errors.append(f"{cn}: read lane {j} is not a bit of {mem}.{rd}")
                    continue
                if lanes[k] is not None:
                    errors.append(f"{name}: bit {k} on two lanes")
                lanes[k] = [dec, j, db]
        miss = [k for k in range(width) if lanes[k] is None]
        if miss:
            errors.append(f"{name}: {len(miss)} bits on no M10K lane (first {miss[0]})")
        res["fields"][name] = lanes
    if errors:
        for e in errors[:20]:
            print("m10k_fields: " + e, file=sys.stderr)
        sys.exit(1)
    res["cells"] = sorted(set(res["cells"]))
    json.dump(res, open(out, "w"))
    print(f"m10k_fields: {len(res['cells'])} M10K blocks hold the fields ({', '.join(res['fields'])})")


def assemble(map_path, run):
    fm = json.load(open(map_path))
    words, width = fm["words"], fm["width"]
    data = {}
    for cell in fm["cells"]:
        vals = [int(l, 16) for l in open(os.path.join(run, "m10k", cell + ".hex")) if l.strip()]
        if len(vals) != words:
            sys.exit(f"m10k_fields: {cell}: {len(vals)} words dumped, expected {words}")
        data[cell] = vals
    os.makedirs(os.path.join(run, "build"), exist_ok=True)
    for name, lanes in fm["fields"].items():
        out = []
        for w in range(words):
            v = 0
            for k, (cell, j, _) in enumerate(lanes):
                v |= ((data[cell][w] >> j) & 1) << k
            out.append(f"{v:0{(width + 3) // 4}x}")
        open(os.path.join(run, "build", f"sim_{name}.hex"), "w").write("\n".join(out) + "\n")
    print(f"m10k_fields: build/sim_{{{','.join(fm['fields'])}}}.hex from {len(fm['cells'])} M10K blocks")


def main():
    if len(sys.argv) == 6 and sys.argv[1] == "map":
        make_map(*sys.argv[2:6])
    elif len(sys.argv) == 4 and sys.argv[1] == "assemble":
        assemble(sys.argv[2], sys.argv[3])
    else:
        print(__doc__, file=sys.stderr)
        sys.exit(2)


if __name__ == "__main__":
    main()

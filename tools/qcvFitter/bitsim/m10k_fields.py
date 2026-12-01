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


# Read-data ports per cell type: the lane order of the block's contents.
READ_PORTS = {"MISTRAL_M10K": ("B1DATA",), "QCV_M10K": ("B_DATA", "A_RDATA")}


def cell_read_bits(c):
    """The cell's read-data bits (one list per lane), from the port that is connected."""
    for port in READ_PORTS[c["type"]]:
        bits = c["connections"].get(port)
        if bits and any(isinstance(b, int) for b in bits):
            return port, bits
    return None, None


def make_map(netlist, prefix, cfg_path, out):
    """Which lane of which block holds bit k of each field.

    The cells are found by their names (`<memory>.mem.<i>.0.0`, Yosys's
    memory_libmap; area passes such as qcv_m10k_outreg change what is around
    the cells, not the cells' names). Bit order, by preference:
      1. a named net of exactly `width` bits whose bits are the cells'
         read-data bits (the memory's `read_data` net, or any other net, e.g.
         the parent's after the output register moved into the block);
      2. the cells' own lane order: lane j of cell i is bit i * DBITS + j
         (memory_libmap's width slices). Used only when no such net exists;
         where both exist they are compared and must agree.
    """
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
    # bit -> named nets of exactly `width` bits that carry it (candidates for rule 1)
    wide = {}
    for n, v in mod["netnames"].items():
        if len(v["bits"]) == width and all(isinstance(b, int) for b in v["bits"]):
            wide[n] = v["bits"]
    res = {"words": words, "width": width, "fields": {}, "cells": [], "order": {}}
    errors = []
    for name in ("ez", "hx", "hy"):
        mem = f[name]
        pat = re.compile(re.escape(mem) + r"\.mem\.(\d+)\.0\.0$")
        cells = []  # (index, cell name, cell)
        for cn, c in mod["cells"].items():
            m = pat.match(cn)
            if m and c["type"] in READ_PORTS:
                cells.append((int(m.group(1)), cn, c))
        cells.sort()
        if not cells:
            errors.append(f"{name}: no M10K cell named {mem}.mem.<i>.0.0 in the netlist")
            continue
        # rule 2: lane order
        by_order = {}
        off = 0
        order_ok = [i for i, _, _ in cells] == list(range(len(cells)))
        lane_bits = {}  # (cell, lane) -> netlist bit
        for i, cn, c in cells:
            p = c["parameters"]
            ab = int(p.get("CFG_ABITS", p.get("ABITS", "0")), 2)
            db = int(p.get("CFG_DBITS", p.get("DBITS", "0")), 2)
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
            port, bits = cell_read_bits(c)
            if bits is None:
                errors.append(f"{cn}: no connected read-data port")
                continue
            if len(bits) != db:
                errors.append(f"{cn}: {port} has {len(bits)} lanes, DBITS {db}")
                continue
            res["cells"].append(dec)
            for j, b in enumerate(bits):
                lane_bits[(dec, j)] = b
                by_order[off + j] = [dec, j, db]
            off += db
        order_ok = order_ok and off == width
        # rule 1: a named net
        rbset = set(b for b in lane_bits.values() if isinstance(b, int))
        named = [n for n, bits in wide.items() if set(bits) == rbset]
        pref = [mem + "." + rd] + [n for n in named if n.startswith(mem + ".")]
        named.sort(key=lambda n: (pref.index(n) if n in pref else len(pref), n))
        lanes = None
        if named:
            pos = {b: k for k, b in enumerate(wide[named[0]])}
            dbits = {dec: db for dec, _, db in by_order.values()}
            lanes = [None] * width
            for (dec, j), b in lane_bits.items():
                k = pos.get(b)
                if k is not None:
                    if lanes[k] is not None:
                        errors.append(f"{name}: bit {k} of {named[0]} on two lanes")
                    lanes[k] = [dec, j, dbits[dec]]
            how = f"named net {named[0]}"
            if order_ok:
                same = all(lanes[k] == by_order.get(k) for k in range(width))
                if not same:
                    errors.append(f"{name}: lane order disagrees with {named[0]}")
                how += ", agrees with the lane order" if same else ""
        elif order_ok:
            lanes = [by_order[k] for k in range(width)]
            how = "lane order (no named net carries the read data)"
        else:
            errors.append(f"{name}: no {width}-bit net carries the read data of {len(cells)} cells, "
                          f"and their lanes do not cover bits 0..{width - 1}")
            continue
        miss = [k for k in range(width) if lanes[k] is None]
        if miss:
            errors.append(f"{name}: {len(miss)} bits on no M10K lane (first {miss[0]})")
        res["fields"][name] = lanes
        res["order"][name] = how
        print(f"m10k_fields: {name}: {len(cells)} cells, bit order from {how}")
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

#!/usr/bin/env python3
"""B1 acceptance: the M10K cells unfit decoded from a Quartus bitstream
against Quartus's own fit report and the known memory contents.

  report_check.py <unfit.json> <fit.rpt> <gen dir>

For every memory of the report's "Fitter RAM Summary" that uses M10K blocks:
every listed location is a decoded cell (not opaque); mode (simple dual port
or ROM), clock mode, depth (address bits in use and the block's depth),
widths (data lanes in use, summed over memories that share blocks), output
registers and mixed-port read-during-write mode agree. For every memory whose
initialisation file is in <gen dir> (.hex), the decoded contents carry it
word for word: each data lane in use reads, at the words the block's address
reaches, one bit column of the file, and every bit of the file is carried.
Prints one line per check and exits 1 on any mismatch.
"""
import collections
import json
import math
import os
import re
import sys


def load_cells(path):
    d = json.load(open(path))
    m = [v for v in d["modules"].values() if v.get("attributes", {}).get("top")][0]
    cells = {}
    for n, c in m["cells"].items():
        if c["type"] in ("QCV_M10K", "MISTRAL_M10K"):
            cells[n] = c
        elif c["type"] == "QCV_OPAQUE_M10K":
            cells[n] = None
    return cells


def pint(v):
    return int(v.strip(), 2)


def ptext(v):
    return v.strip()


def is_net(b):
    return isinstance(b, int)


def cell_info(c):
    """Semantic view of a decoded cell (docs/m10k.md section 3)."""
    p, k = c["parameters"], c["connections"]
    if c["type"] == "MISTRAL_M10K":
        db = pint(p["CFG_DBITS"])
        we = k["A1EN"][0]
        # A1EN constant: writes when (A1EN ^ (dbits != 40)); a ROM never writes
        rom = (not is_net(we)) and not ((we == "1") ^ (db != 40))
        i = dict(rom=rom, dbits=db, outreg=False, rdclk=0, rdw_old=not rom, clk0=k["CLK1"][0], clk1=None,
                 raddr=k["B1ADDR"], rdata=k["B1DATA"], waddr=[] if rom else k["A1ADDR"], wdata=[] if rom else k["A1DATA"],
                 init=p.get("INIT", ""))
    else:
        rom = ptext(p["MODE"]) == "ROM"
        i = dict(rom=rom, dbits=pint(p["DBITS"]), outreg=pint(p["OUTREG"]) == 1, rdclk=pint(p["RDCLK"]),
                 rdw_old=ptext(p["RDW"]) == "OLD", clk0=k["CLK0"][0], clk1=k.get("CLK1", [None])[0],
                 raddr=k["B_ADDR"], rdata=k["B_DATA"], waddr=k.get("A_ADDR", []), wdata=k.get("A_DATA", []),
                 init=p["INIT"])
    return i


def words_of(info):
    s = info["init"].strip()
    db = info["dbits"]
    bits = [int(ch == "1") for ch in reversed(s)]
    n = len(bits) // db
    return [sum(bits[a * db + j] << j for j in range(db)) for a in range(n)]


def parse_report(path):
    rows, hdr, on = [], None, False
    for line in open(path, errors="replace"):
        if line.startswith("; Fitter RAM Summary"):
            on = True
            continue
        if not on:
            continue
        if not line.startswith(";"):
            if hdr and rows and not line.startswith("+"):
                break
            continue
        f = [x.strip() for x in line.strip().strip(";").split(";")]
        if f[0] == "Name":
            hdr = f
            continue
        if hdr and len(f) == len(hdr):
            rows.append(dict(zip(hdr, f)))
    return [r for r in rows if r["Type"] == "M10K block"]


def main():
    cells = load_cells(sys.argv[1])
    mems = parse_report(sys.argv[2])
    gen = sys.argv[3]
    bad = []
    nblocks = set()

    def check(ok, what):
        if not ok:
            bad.append(what)
        return ok

    owner = collections.defaultdict(list)
    for m in mems:
        m["locs"] = []
        for loc in m["Location"].split(","):
            x, y = re.match(r"M10K_X(\d+)_Y(\d+)_N0", loc.strip()).groups()
            m["locs"].append(f"M10K_{x}_{y}")
            owner[m["locs"][-1]].append(m)
        m["short"] = "|".join(p.split(":")[-1] for p in m["Name"].split("|")[:-2])

    stats = collections.Counter()
    for m in mems:
        nm = m["short"]
        rom = m["Mode"] == "ROM"
        check(m["Mode"] in ("ROM", "Simple Dual Port"), f"{nm}: mode {m['Mode']} not expected")
        D = int(m["Port A Depth"]) if rom else int(m["Port B Depth"])
        need = max(1, math.ceil(math.log2(D)))
        for loc in m["locs"]:
            nblocks.add(loc)
            c = cells.get(loc, "missing")
            if not check(c not in (None, "missing"), f"{nm}: {loc} is {'opaque' if c is None else 'not in the netlist'}"):
                continue
            i = cell_info(c)
            ok = check(i["rom"] == rom, f"{nm}: {loc} mode {'ROM' if i['rom'] else 'SDP'}, report {m['Mode']}")
            dual = i["rdclk"] == 1 and i["clk1"] != i["clk0"]
            ok &= check(dual == (m["Clock Mode"] == "Dual Clocks"), f"{nm}: {loc} clock mode")
            hw = {40: 256, 20: 512, 10: 1024, 5: 2048, 2: 4096}[i["dbits"]]
            ok &= check(hw >= D, f"{nm}: {loc} block depth {hw} < {D}")
            ra = sum(is_net(b) for b in i["raddr"])
            ok &= check(ra == need, f"{nm}: {loc} {ra} read address bits, depth {D} needs {need}")
            used = [j for j, b in enumerate(i["raddr"]) if is_net(b)]
            ok &= check(used == list(range(ra)), f"{nm}: {loc} read address bits not the low ones: {used}")
            if not rom:
                wa = sum(is_net(b) for b in i["waddr"])
                ok &= check(wa == need, f"{nm}: {loc} {wa} write address bits")
            oreg = m["Port A Output Registers"] if rom else m["Port B Output Registers"]
            ok &= check(i["outreg"] == (oreg == "yes"), f"{nm}: {loc} output register {i['outreg']}, report {oreg}")
            ok &= check(m["Port A Input Registers"] == "yes", f"{nm}: input registers")
            if not rom:
                rdw = m["Mixed Width RDW Mode"]
                ok &= check(i["rdw_old"] == (rdw == "Old data"), f"{nm}: {loc} RDW {i['rdw_old']}, report {rdw}")
            stats["block checks passed" if ok else "block checks failed"] += 1

    # Widths: data lanes in use, summed over each group of memories that share blocks.
    seen = set()
    for m in mems:
        if id(m) in seen:
            continue
        group, todo = [], [m]
        while todo:
            x = todo.pop()
            if id(x) in seen:
                continue
            seen.add(id(x))
            group.append(x)
            for loc in x["locs"]:
                todo.extend(owner[loc])
        locs = sorted({l for x in group for l in x["locs"]})
        cs = [cell_info(cells[l]) for l in locs if cells.get(l)]
        rom = group[0]["Mode"] == "ROM"
        wr = sum(int(x["Port A Width"]) for x in group)
        rd = wr if rom else sum(int(x["Port B Width"]) for x in group)
        lanes = sum(sum(is_net(b) for b in i["rdata"]) for i in cs)
        name = " + ".join(x["short"] for x in group[:2]) + (" + ..." if len(group) > 2 else "")
        check(lanes == rd, f"{name}: {lanes} read data lanes, report {rd}")
        if not rom:
            wl = sum(len({b for b in i["wdata"] if is_net(b)}) for i in cs)
            check(wl == wr, f"{name}: {wl} write data bits, report {wr}")
        stats["width groups"] += 1

    print(f"report: {len(mems)} memories in M10K blocks, {len(nblocks)} block locations; "
          f"decoded cells in the netlist: {sum(1 for c in cells.values() if c)}, opaque: {sum(1 for c in cells.values() if c is None)}")
    print(f"blocks: {stats['block checks passed']} agree, {stats['block checks failed']} differ; width groups {stats['width groups']}")
    extra = set(n for n, c in cells.items() if c) - nblocks
    check(not extra, f"decoded blocks the report does not list: {sorted(extra)[:5]}")

    # Contents.
    for m in mems:
        mif = m["MIF"]
        if mif == "None":
            continue
        hexf = os.path.join(gen, os.path.basename(mif)[:-4] + ".hex")
        if not os.path.exists(hexf):
            print(f"contents: {m['short']}: {hexf} absent, not checked")
            continue
        data = [int(l, 16) for l in open(hexf) if l.strip()]
        W = int(m["Port A Width"])
        D = len(data)
        cols = [tuple((x >> b) & 1 for x in data) for b in range(W)]
        carried = set()
        lanes = 0
        for loc in m["locs"]:
            i = cell_info(cells[loc])
            words = words_of(i)
            ra = sum(is_net(b) for b in i["raddr"])
            ab = len(i["raddr"])
            fixed = ((1 << ab) - 1) & ~((1 << ra) - 1)  # unrouted address pins read 1
            for j, b in enumerate(i["rdata"]):
                if not is_net(b):
                    continue
                lanes += 1
                col = tuple((words[fixed | a] >> j) & 1 for a in range(D))
                hits = [k for k in range(W) if cols[k] == col]
                if check(hits, f"contents: {m['short']}: {loc} lane {j} matches no bit of {os.path.basename(hexf)}"):
                    carried.update(hits)
        ok = check(len(carried) == W, f"contents: {m['short']}: {W - len(carried)} bits of {os.path.basename(hexf)} not carried")
        print(f"contents: {m['short']} ({os.path.basename(hexf)}, {D} x {W}): {len(m['locs'])} blocks, {lanes} lanes, "
              f"{len(carried)}/{W} bits carried -> {'match' if ok else 'MISMATCH'}")

    for b in bad[:40]:
        print("MISMATCH:", b)
    print(f"report check: {len(bad)} mismatches -> {'PASS' if not bad else 'FAIL'}")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""B1 acceptance: the M10K cells unfit decoded from a Quartus bitstream
against Quartus's own fit report and the known memory contents.

  report_check.py <unfit.json> <fit.rpt> <init dirs>

<init dirs>: one or more directories, separated by ':', searched for each
memory's initialisation file by its base name (.hex first, then .mif).

For every memory of the report's "Fitter RAM Summary" that uses M10K blocks:
every listed location is a decoded cell (not opaque); mode (simple dual port,
true dual port or ROM), clock mode, depth (address bits in use and the block's depth),
widths (data lanes in use, summed over memories that share blocks), output
registers and mixed-port read-during-write mode agree. For every memory whose
initialisation file is in <gen dir> (.hex), the decoded contents carry it
word for word: each data lane in use reads, at the words the block's address
reaches, one bit column of the file, and every bit of the file is carried. A memory deeper than its blocks (a ROM split by address over
blocks) is checked slice by slice. The report truncates long location lists;
blocks it does not name are counted, and must be no more than it leaves out.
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
        mode = ptext(p["MODE"])
        rom = mode == "ROM"
        i = dict(rom=rom, dbits=pint(p["DBITS"]), outreg=pint(p["OUTREG"]) == 1, rdclk=pint(p["RDCLK"]),
                 rdw_old=ptext(p["RDW"]) == "OLD", clk0=k["CLK0"][0], clk1=k.get("CLK1", [None])[0],
                 raddr=k["B_ADDR"], rdata=k["B_DATA"], waddr=k.get("A_ADDR", []), wdata=k.get("A_DATA", []),
                 init=p["INIT"])
    i["tdp"] = c["type"] == "QCV_M10K" and ptext(c["parameters"]["MODE"]) == "TDP"
    i["a_rdata"] = c["connections"].get("A_RDATA", []) if i["tdp"] else []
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
    # "AUTO" rows are memories Quartus placed in M10K blocks on its own (8-lane fit: a ROM)
    return [r for r in rows if r["Type"] == "M10K block" or (r["Type"] == "AUTO" and "M10K_X" in r["Location"])]


def read_init(dirs, mif):
    """Words of a memory's initialisation file (base name of the report's MIF), or None."""
    base = os.path.basename(mif)[:-4]
    for d in dirs:
        f = os.path.join(d, base + ".hex")
        if os.path.exists(f):
            return f, [int(l, 16) for l in open(f) if l.strip()]
    for d in dirs:
        f = os.path.join(d, base + ".mif")
        if not os.path.exists(f):
            continue
        radix, words, on = 16, {}, False
        for l in open(f):
            l = l.split("--")[0].strip()
            if l.startswith("DATA_RADIX"):
                radix = {"BIN": 2, "HEX": 16, "UNS": 10, "DEC": 10}[l.split("=")[1].strip(" ;")]
            elif l == "CONTENT BEGIN":
                on = True
            elif on and ":" in l:
                a, v = l.rstrip(";").split(":")
                a = a.strip()
                lo, hi = (a[1:-1].split("..") if a.startswith("[") else (a, a))
                for x in range(int(lo), int(hi) + 1):
                    words[x] = int(v.strip(), radix)
        return f, [words.get(a, 0) for a in range(max(words) + 1 if words else 0)]
    return None, None


def main():
    cells = load_cells(sys.argv[1])
    mems = parse_report(sys.argv[2])
    dirs = sys.argv[3].split(":")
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
            r = re.fullmatch(r"M10K_X(\d+)_Y(\d+)_N0", loc.strip())
            if not r:
                continue  # the report cuts long lists mid-name
            x, y = r.groups()
            m["locs"].append(f"M10K_{x}_{y}")
            owner[m["locs"][-1]].append(m)
        m["unlisted"] = int(m["M10K blocks"]) - len(m["locs"])
        m["short"] = "|".join(p.split(":")[-1] for p in m["Name"].split("|")[:-2])

    stats = collections.Counter()
    for m in mems:
        nm = m["short"]
        rom = m["Mode"] == "ROM"
        tdp = m["Mode"] == "True Dual Port"
        check(m["Mode"] in ("ROM", "Simple Dual Port", "True Dual Port"), f"{nm}: mode {m['Mode']} not expected")
        D = int(m["Port A Depth"]) if rom else int(m["Port B Depth"])
        need = max(1, math.ceil(math.log2(D)))
        for loc in m["locs"]:
            nblocks.add(loc)
            c = cells.get(loc, "missing")
            if not check(c not in (None, "missing"), f"{nm}: {loc} is {'opaque' if c is None else 'not in the netlist'}"):
                continue
            i = cell_info(c)
            ok = check(i["rom"] == rom and i["tdp"] == tdp,
                       f"{nm}: {loc} mode {'ROM' if i['rom'] else 'TDP' if i['tdp'] else 'SDP'}, report {m['Mode']}")
            dual = i["rdclk"] == 1 and i["clk1"] != i["clk0"]
            ok &= check(dual == (m["Clock Mode"] == "Dual Clocks"), f"{nm}: {loc} clock mode")
            hw = {40: 256, 20: 512, 10: 1024, 5: 2048, 2: 4096, 1: 8192}[i["dbits"]]
            ra = sum(is_net(b) for b in i["raddr"])
            split = D > hw  # split by address over blocks (block select in logic): the block takes all its address bits
            if split:
                ok &= check(ra == len(i["raddr"]), f"{nm}: {loc} {ra} address bits of a memory deeper than {hw}")
            else:
                ok &= check(hw >= D, f"{nm}: {loc} block depth {hw} < {D}")
                ok &= check(ra == need, f"{nm}: {loc} {ra} read address bits, depth {D} needs {need}")
            used = [j for j, b in enumerate(i["raddr"]) if is_net(b)]
            ok &= check(used == list(range(ra)), f"{nm}: {loc} read address bits not the low ones: {used}")
            if not rom:
                wa = sum(is_net(b) for b in i["waddr"])
                ok &= check(wa == (len(i["waddr"]) if split else need), f"{nm}: {loc} {wa} write address bits")
            oreg = m["Port A Output Registers"] if rom else m["Port B Output Registers"]
            ok &= check(i["outreg"] == (oreg == "yes"), f"{nm}: {loc} output register {i['outreg']}, report {oreg}")
            if tdp:
                ok &= check(i["outreg"] == (m["Port A Output Registers"] == "yes"), f"{nm}: {loc} port A output register")
                ok &= check(m["Port A RDW Mode"] == "New data", f"{nm}: same-port RDW {m['Port A RDW Mode']}")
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
        if any(x["unlisted"] for x in group):
            print(f"{name}: location list truncated by the report, widths not checked")
            stats["width groups"] += 1
            continue
        if cs and int(group[0]["Port A Depth"]) > 2 ** len(cs[0]["raddr"]):
            sl = int(group[0]["Port A Depth"]) // 2 ** len(cs[0]["raddr"])  # one lane per address slice
            rd, wr = rd * sl, wr * sl  # write lanes counted per block, as the read lanes
        check(lanes == rd, f"{name}: {lanes} read data lanes, report {rd}")
        if group[0]["Mode"] == "True Dual Port":
            al = sum(sum(is_net(b) for b in i["a_rdata"]) for i in cs)
            check(al == wr, f"{name}: {al} port A read data lanes, report {wr}")
        if not rom:
            wl = sum(len({b for b in i["wdata"] if is_net(b)}) for i in cs)
            check(wl == wr, f"{name}: {wl} write data bits, report {wr}")
        stats["width groups"] += 1

    print(f"report: {len(mems)} memories in M10K blocks, {len(nblocks)} block locations; "
          f"decoded cells in the netlist: {sum(1 for c in cells.values() if c)}, opaque: {sum(1 for c in cells.values() if c is None)}")
    print(f"blocks: {stats['block checks passed']} agree, {stats['block checks failed']} differ; width groups {stats['width groups']}")
    extra = set(n for n, c in cells.items() if c) - nblocks
    unlisted = sum(m["unlisted"] for m in mems)
    if unlisted:
        print(f"report location lists truncated: {unlisted} blocks not named; decoded blocks it does not name: {len(extra)}")
    check(len(extra) <= unlisted, f"decoded blocks the report does not list: {sorted(extra)[:5]}")

    # Contents.
    for m in mems:
        mif = m["MIF"]
        if mif == "None":
            continue
        hexf, data = read_init(dirs, mif)
        if data is None:
            print(f"contents: {m['short']}: {os.path.basename(mif)} not found in {dirs}, not checked")
            continue
        W = int(m["Port A Width"])
        D = len(data)
        carried = set()
        lanes = 0
        nslice = 1
        for loc in m["locs"]:
            i = cell_info(cells[loc])
            words = words_of(i)
            ra = sum(is_net(b) for b in i["raddr"])
            ab = len(i["raddr"])
            fixed = ((1 << ab) - 1) & ~((1 << ra) - 1)  # unrouted address pins read 1
            bd = min(D, 1 << ra)
            nslice = max(nslice, D // bd)
            cols = {(k, s): tuple((data[s * bd + a] >> k) & 1 for a in range(bd)) for k in range(W) for s in range(D // bd)}
            for j, b in enumerate(i["rdata"]):
                if not is_net(b):
                    continue
                lanes += 1
                col = tuple((words[fixed | a] >> j) & 1 for a in range(bd))
                hits = [k for k, v in cols.items() if v == col]
                if check(hits, f"contents: {m['short']}: {loc} lane {j} matches no bit of {os.path.basename(hexf)}"):
                    carried.update(hits)
        need = W * nslice
        if m["unlisted"]:
            ok = check(len(carried) >= need * len(m["locs"]) // int(m["M10K blocks"]) - 2 * W,
                       f"contents: {m['short']}: too few bits carried")
        else:
            ok = check(len(carried) == need, f"contents: {m['short']}: {need - len(carried)} bit slices of {os.path.basename(hexf)} not carried")
        print(f"contents: {m['short']} ({os.path.basename(hexf)}, {D} x {W}): {len(m['locs'])} blocks listed, {lanes} lanes, "
              f"{len(carried)}/{need} bit slices carried{' (location list truncated)' if m['unlisted'] else ''} -> {'match' if ok else 'MISMATCH'}")

    for b in bad[:40]:
        print("MISMATCH:", b)
    print(f"report check: {len(bad)} mismatches -> {'PASS' if not bad else 'FAIL'}")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()

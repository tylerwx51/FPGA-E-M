#!/usr/bin/env python3
"""B2: the memory LABs unfit decoded against Quartus's fit report, and their
structure against the RTL (docs/mlab.md section 6).

usage: report_check.py <unfit prefix> <fdtd2d.fit.rpt>

Checks:
  report    every MLAB memory of the "Fitter RAM Summary": mode, clock mode,
            depth, width (summed over its LABs), output registers, MLAB count
            and locations agree with the decoded LABs; every decoded memory
            LAB belongs to exactly one memory.
  engines   the 32 copies of each engine memory decode to the same structure
            (LAB count, bits per LAB, read registers, constant address bits).
  counters  in the FIFOs, write and read addresses are binary counters whose
            bit k depends on bits 0..k: address bit order A B C D F0 / F1 of
            ALMs 2 3 7 6 1 is LSB first; bit 4 is constant (16 words).
  bank      in the engines' tables, address bit 4 is the material bank on both
            ports (raddr = {mat_bank, id}, waddr[4] = ~s_bank or ld_a2[4]):
            the cones of write bit 4 and read bit 4 share a register that no
            other address bit's cone has.
  pairing   kh tables: every write-data net reaches, through its half's read
            data, the same multiplier operand bit in every copy (E0 writes
            the top half, E1 the bottom).
Prints "b2 report: PASS" when all hold.
"""
import collections
import json
import re
import sys


def load_netlist(path):
    j = json.load(open(path))
    mods = j["modules"]
    top = None
    for m in mods.values():
        if m.get("attributes", {}).get("top"):
            top = m
    if top is None:
        top = next(iter(mods.values()))
    cells = top["cells"]
    drv, sinks = {}, collections.defaultdict(list)
    for cn, c in cells.items():
        for p, bits in c["connections"].items():
            d = c["port_directions"].get(p)
            for i, b in enumerate(bits):
                if not isinstance(b, int):
                    continue
                if d == "output":
                    drv[b] = (cn, p, i)
                else:
                    sinks[b].append((cn, p, i))
    return cells, drv, sinks


def main():
    prefix, rpt = sys.argv[1], sys.argv[2]
    cells, drv, sinks = load_netlist(prefix + ".json")
    fails = []

    # Decoded memory LABs: cells a<x>_<y>_<alm>.t|b.mlab
    labs = collections.defaultdict(lambda: {"bits": [], "rreg": 0})
    for cn, c in cells.items():
        if c["type"] != "MISTRAL_MLAB":
            continue
        m = re.match(r"a(\d+)_(\d+)_(\d+)\.([tb])\.mlab$", cn)
        if not m:
            fails.append("cell name " + cn)
            continue
        x, y, a, h = int(m[1]), int(m[2]), int(m[3]), m[4]
        L = labs[(x, y)]
        cc = c["connections"]
        L["bits"].append((a, h, cc))
        if ("a%d_%d_%d.%s.%s" % (x, y, a, h, "ff0" if h == "t" else "ff1")) in cells:
            L["rreg"] += 1
    # Per LAB structure.
    def lab_info(L):
        cc0 = L["bits"][0][2]
        wa = cc0["A1ADDR"]
        depth = 32
        if wa[4] == "1" and all(b[2]["B1ADDR"][4] == "1" for b in L["bits"]):
            depth = 16
        clocks = set(str(b[2]["CLK1"]) for b in L["bits"])
        ra = set(str(b[2]["B1ADDR"]) for b in L["bits"])
        const_bits = tuple(i for i in range(5) if wa[i] == "1")
        return dict(width=len(L["bits"]), depth=depth, clocks=clocks, raddrs=ra, rreg=L["rreg"],
                    const=const_bits, waddr=tuple(str(v) for v in wa), we=str(cc0["A1EN"]))
    info = {k: lab_info(v) for k, v in labs.items()}

    def dkey(net):
        if not isinstance(net, int) or net not in drv:
            return None
        cn = drv[net][0]
        c = cells[cn]
        if c["type"] != "MISTRAL_FF":
            return None
        cc = c["connections"]
        return tuple(str(cc[p]) for p in ("DATAIN", "ENA", "SCLR", "SLOAD", "SDATA"))

    # ---- report ----
    text = open(rpt, errors="replace").read()
    start = text.index("; Fitter RAM Summary")
    hdr = None
    mems = []
    for line in text[start:].splitlines()[1:]:
        if line.startswith("+") or not line.startswith(";"):
            if mems and line.strip() == "":
                break
            continue
        f = [s.strip() for s in line.strip().strip(";").split(";")]
        if hdr is None:
            hdr = f
            continue
        if len(f) != len(hdr):
            continue
        r = dict(zip(hdr, f))
        if r["Type"] == "MLAB":
            mems.append(r)
    seen = collections.Counter()
    nmem = 0
    for r in mems:
        nmem += 1
        locs = [tuple(map(int, re.match(r"LAB_X(\d+)_Y(\d+)_N0", s).groups())) for s in r["Location"].split(", ")]
        name = r["Name"].split("|")[-3] if "|" in r["Name"] else r["Name"]
        where = r["Name"][:90]
        for l in locs:
            seen[l] += 1
            if l not in info:
                fails.append("%s: LAB %s not decoded as memory" % (where, l))
        if any(l not in info for l in locs):
            continue
        width = sum(info[l]["width"] for l in locs)
        if str(width) != r["Port A Width"] or r["Port A Width"] != r["Port B Width"]:
            fails.append("%s: width %d, report %s/%s" % (where, width, r["Port A Width"], r["Port B Width"]))
        for l in locs:
            I = info[l]
            if str(I["depth"]) != r["Port A Depth"] or r["Port A Depth"] != r["Port B Depth"]:
                fails.append("%s: LAB %s depth %d, report %s" % (where, l, I["depth"], r["Port A Depth"]))
            if len(I["clocks"]) != 1:
                fails.append("%s: LAB %s has %d clocks" % (where, l, len(I["clocks"])))
            if len(I["raddrs"]) != 1:
                fails.append("%s: LAB %s has %d read addresses" % (where, l, len(I["raddrs"])))
            regs = "yes" if I["rreg"] else "no"
            if regs != r["Port B Output Registers"] or (I["rreg"] and I["rreg"] != I["width"]):
                fails.append("%s: LAB %s read registers %d of %d, report %s" %
                             (where, l, I["rreg"], I["width"], r["Port B Output Registers"]))
            if r["Port A Input Registers"] != "yes":
                fails.append("%s: input registers %s" % (where, r["Port A Input Registers"]))
        if r["Mode"] != "Simple Dual Port" or r["Clock Mode"] != "Single Clock":
            fails.append("%s: mode %s / %s" % (where, r["Mode"], r["Clock Mode"]))
        if int(r["MLABs"]) != len(locs):
            fails.append("%s: MLABs %s, %d locations" % (where, r["MLABs"], len(locs)))
        # all LABs of a memory share the write port and clock (Quartus may
        # feed them from duplicated registers: compare drivers by their D input)
        wps = set()
        for l in locs:
            cc = labs[l]["bits"][0][2]
            wps.add((tuple(dkey(n) or n for n in cc["A1ADDR"]), dkey(cc["A1EN"][0]) or str(cc["A1EN"]),
                     tuple(info[l]["clocks"])))
        if len(wps) != 1:
            fails.append("%s: LABs with different write ports" % where)
    for l in info:
        if seen[l] != 1:
            fails.append("decoded memory LAB %s is in %d report memories" % (l, seen[l]))
    print("report: %d MLAB memories, %d LABs listed, %d decoded memory LABs, %d bits" %
          (nmem, sum(seen.values()), len(info), sum(i["width"] for i in info.values())))

    # ---- engines: same structure across the 32 copies ----
    groups = collections.defaultdict(list)
    for r in mems:
        m = re.search(r"g_eng\[(\d+)\]\.u_eng\|(lut_ram:[^|]+)", r["Name"])
        if not m:
            continue
        locs = [tuple(map(int, re.match(r"LAB_X(\d+)_Y(\d+)_N0", s).groups())) for s in r["Location"].split(", ")]
        sig = tuple(sorted((info[l]["width"], info[l]["depth"], info[l]["rreg"], info[l]["const"]) for l in locs if l in info))
        groups[m[2]].append((int(m[1]), sig))
    for k, v in sorted(groups.items()):
        sigs = collections.Counter(s for _, s in v)
        print("engines: %-14s %2d copies, structures %s" % (k, len(v), dict(sigs)))
        if len(v) != 32 or len(sigs) != 1:
            fails.append("engine memory %s: %d copies, %d structures" % (k, len(v), len(sigs)))

    # ---- counters (FIFOs) ----
    def cone_ffs(net, depth=4):
        """Registers (by D key) in the combinational cone of a register's D input."""
        if not isinstance(net, int) or net not in drv or cells[drv[net][0]]["type"] != "MISTRAL_FF":
            return set()
        d = cells[drv[net][0]]["connections"]["DATAIN"][0]
        seen_n, out, st = set(), set(), [(d, 0)]
        while st:
            n, dep = st.pop()
            if n in seen_n or not isinstance(n, int) or n not in drv:
                continue
            seen_n.add(n)
            dc = cells[drv[n][0]]
            if dc["type"] == "MISTRAL_FF":
                out.add(dkey(n))
                continue
            if dep > depth:
                continue
            for pp, bb in dc["connections"].items():
                if dc["port_directions"].get(pp) == "input":
                    for b in bb:
                        st.append((b, dep + 1))
        return out

    nfifo = 0
    fifo_labs = [l for l, I in info.items() if I["depth"] == 16]
    for l in fifo_labs:
        cc = labs[l]["bits"][0][2]
        for port in ("A1ADDR", "B1ADDR"):
            nets = cc[port][:4]
            keys = [dkey(n) for n in nets]
            if None in keys:
                fails.append("FIFO LAB %s: %s bit not driven by a register" % (l, port))
                continue
            ok = True
            for k in range(4):
                cf = cone_ffs(nets[k])
                deps = [j for j in range(4) if keys[j] in cf]
                # bit k's next value depends on lower bits; the register
                # feeding bit 0 of a retimed pointer may be a copy (empty cone).
                if any(j > k for j in deps):
                    ok = False
            # at least bits 1..3 must show the triangle 0..k (or 1..k with a retimed bit 0)
            tri = all(set(j for j in range(4) if keys[j] in cone_ffs(nets[k])) >= set(range(1, k + 1))
                      for k in range(1, 4))
            if not ok or not tri:
                fails.append("FIFO LAB %s: %s is not an LSB-first counter" % (l, port))
            else:
                nfifo += 1
    print("counters: %d of %d FIFO address ports are LSB-first binary counters, bit 4 constant" %
          (nfifo, 2 * len(fifo_labs)))
    if nfifo != 2 * len(fifo_labs) or not fifo_labs:
        fails.append("counters")

    # ---- bank bit (engines and x_cls: 32 words) ----
    def anc_ffs(net, depth=6):
        """Registers reachable backwards from a net through registers and LUTs."""
        out, seen_n, st = set(), set(), [(net, 0)]
        while st:
            n, dep = st.pop()
            if n in seen_n or not isinstance(n, int) or n not in drv or dep > depth:
                continue
            seen_n.add(n)
            c = cells[drv[n][0]]
            if c["type"] == "MISTRAL_FF":
                out.add(drv[n][0])
            for pp, bb in c["connections"].items():
                if c["port_directions"].get(pp) == "input" and pp not in ("CLK", "ENA", "SCLR", "SLOAD", "ACLR"):
                    for b in bb:
                        st.append((b, dep + 1))
        return out
    full = [l for l, I in info.items() if I["depth"] == 32]
    bank_ok = 0
    cache = {}
    def anc(n):
        if n not in cache:
            cache[n] = anc_ffs(n)
        return cache[n]
    for l in full:
        cc = labs[l]["bits"][0][2]
        wa, ra = cc["A1ADDR"], cc["B1ADDR"]
        common4 = anc(wa[4][0] if isinstance(wa[4], list) else wa[4]) & anc(ra[4])
        others = set()
        for i in range(4):
            others |= anc(wa[i]) | anc(ra[i])
        if common4 - others:
            bank_ok += 1
        else:
            fails.append("LAB %s: no register shared only by write and read address bit 4" % (l,))
    print("bank: %d of %d 32-word LABs have address bit 4 = the bank on both ports" % (bank_ok, len(full)))

    # ---- data pairing (kh tables feed multipliers) ----
    def mul_bits(net, depth=4):
        out, seen_n, st = set(), set(), [(net, 0)]
        while st:
            n, dep = st.pop()
            if n in seen_n or dep > depth:
                continue
            seen_n.add(n)
            for (cn, p, i) in sinks.get(n, []):
                c = cells[cn]
                if c["type"].startswith("MISTRAL_MUL") or c["type"].startswith("QCV_DSP"):
                    out.add((c["type"], p, i))
                elif c["type"] in ("MISTRAL_FF",) or c["type"].startswith("MISTRAL_ALUT"):
                    if c["type"] == "MISTRAL_FF" and p != "DATAIN":
                        continue
                    for q in ("Q",):
                        if q in c["connections"]:
                            st.append((c["connections"][q][0], dep + 1))
        return out
    by_w = collections.defaultdict(set)
    nb = 0
    for r in mems:
        if "lut_ram:g_kh" not in r["Name"]:
            continue
        locs = [tuple(map(int, re.match(r"LAB_X(\d+)_Y(\d+)_N0", s).groups())) for s in r["Location"].split(", ")]
        for l in locs:
            for (a, h, cc) in labs[l]["bits"]:
                mb = mul_bits(cc["B1DATA"][0])
                if mb:
                    by_w[str(cc["A1DATA"])].add(frozenset(mb))
                    nb += 1
    bad = [w for w, s in by_w.items() if len(s) != 1]
    print("pairing: %d kh bits reach a multiplier; %d write-data nets, %d with more than one operand bit" %
          (nb, len(by_w), len(bad)))
    if nb == 0 or bad:
        fails.append("pairing")

    for f in fails[:40]:
        print("FAIL", f)
    print("b2 report: %s" % ("PASS" if not fails else "FAIL (%d)" % len(fails)))
    return 0 if not fails else 1


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Next-state equations of the registers in a cut_tck.py netlist (development
aid for B5: it is how the decoded Quartus hub was read, docs/jtag.md).

    regeq.py <cut.json> [--only REGEX] [--max-support N]

For every MISTRAL_FF: its support (other registers, tms, tdi) and a
sum-of-products for its next state (enable, clears and load folded in), plus
the asynchronous clear condition. Register names are the decoded cell names.
"""
import itertools
import json
import re
import sys


def main():
    path = sys.argv[1]
    only = re.compile(sys.argv[sys.argv.index("--only") + 1]) if "--only" in sys.argv else None
    maxs = int(sys.argv[sys.argv.index("--max-support") + 1]) if "--max-support" in sys.argv else 10
    alias = {}
    if "--alias" in sys.argv:
        for kv in sys.argv[sys.argv.index("--alias") + 1].split(","):
            k, v = kv.split("=")
            alias[k] = v
    split = sys.argv[sys.argv.index("--split") + 1].split(",") if "--split" in sys.argv else []
    nets = [int(x) for x in sys.argv[sys.argv.index("--net") + 1].split(",")] if "--net" in sys.argv else []
    fix = {}
    if "--fix" in sys.argv:
        for kv in sys.argv[sys.argv.index("--fix") + 1].split(","):
            k, v = kv.split("=")
            fix[k] = int(v)
    mods = json.load(open(path))["modules"]
    m = next(iter(mods.values()))
    cells = m["cells"]
    port_of = {}
    for pn, p in m["ports"].items():
        for b in p["bits"]:
            port_of[b] = pn
    driver = {}
    for cn, c in cells.items():
        for p, bits in c["connections"].items():
            if c["port_directions"][p] == "output":
                for b in bits:
                    if isinstance(b, int):
                        driver[b] = (cn, p)
    ffq = {}
    for cn, c in cells.items():
        if c["type"] == "MISTRAL_FF":
            ffq[c["connections"]["Q"][0]] = cn

    def leaf_name(b):
        if b in ffq:
            return alias.get(ffq[b], ffq[b])
        if b in port_of:
            return port_of[b]
        return f"n{b}"

    def support(b, acc, seen):
        if isinstance(b, str) or b in seen:
            return
        seen.add(b)
        if b in ffq or b in port_of or b not in driver:
            if leaf_name(b) not in fix:
                acc.add(b)
            return
        cn, _ = driver[b]
        c = cells[cn]
        for p, bits in c["connections"].items():
            if c["port_directions"][p] == "input":
                for x in bits:
                    support(x, acc, seen)

    def evaluate(b, var, full, memo):
        if isinstance(b, str):
            return full if b == "1" else 0
        if b in var:
            return var[b]
        if (b in ffq or b in port_of or b not in driver) and leaf_name(b) in fix:
            return full if fix[leaf_name(b)] else 0
        if b in memo:
            return memo[b]
        cn, port = driver[b]
        c = cells[cn]
        ins = {p: evaluate(bits[0], var, full, memo) for p, bits in c["connections"].items()
               if c["port_directions"][p] == "input"}
        t = c["type"]
        if t.startswith("MISTRAL_ALUT") and t != "MISTRAL_ALUT_ARITH":
            lut = c["parameters"]["LUT"]
            lut = int(lut, 2) if set(lut) <= {"0", "1"} else int(lut)
            order = [p for p in "ABCDEF" if p in ins]
            r = 0
            for idx in range(1 << len(order)):
                if (lut >> idx) & 1:
                    term = full
                    for k, p in enumerate(order):
                        term &= ins[p] if (idx >> k) & 1 else full ^ ins[p]
                    r |= term
        elif t == "MISTRAL_NOT":
            r = full ^ ins["A"]
        elif t == "MISTRAL_CLKBUF":
            r = ins["A"]
        elif t == "MISTRAL_ALUT_ARITH":
            def lut4(name, d):
                v = c["parameters"][name]
                v = int(v, 2) if set(v) <= {"0", "1"} else int(v)
                r = 0
                for idx in range(16):
                    if (v >> idx) & 1:
                        term = full
                        for k, x in enumerate([ins["A"], ins["B"], ins["C"], d]):
                            term &= x if (idx >> k) & 1 else full ^ x
                        r |= term
                return r
            q0 = lut4("LUT0", ins["D0"])
            nq1 = full ^ lut4("LUT1", ins["D1"])
            ci = ins["CI"]
            r = q0 ^ nq1 ^ ci if port == "SO" else (q0 & nq1) | (q0 & ci) | (nq1 & ci)
        else:
            raise SystemExit(f"cannot evaluate {t}")
        memo[b] = r
        return r

    def sop(mask, names):
        n = len(names)
        ones = [i for i in range(1 << n) if (mask >> i) & 1]
        if not ones:
            return "0"
        if len(ones) == 1 << n:
            return "1"
        # Quine-McCluskey prime implicants, then a greedy cover.
        terms = {(i, 0) for i in ones}
        primes = set()
        while terms:
            nxt = set()
            used = set()
            tl = sorted(terms)
            for a, b in itertools.combinations(tl, 2):
                if a[1] == b[1]:
                    d = a[0] ^ b[0]
                    if d and not d & (d - 1) and not d & a[1]:
                        nxt.add((a[0] & ~d, a[1] | d))
                        used.add(a)
                        used.add(b)
            primes |= terms - used
            terms = nxt
        cover = []
        left = set(ones)
        while left:
            best = max(primes, key=lambda p: sum(1 for i in left if (i & ~p[1]) == p[0]))
            cover.append(best)
            left -= {i for i in left if (i & ~best[1]) == best[0]}
        out = []
        for v, dc in cover:
            lits = [("" if (v >> k) & 1 else "!") + names[k] for k in range(n) if not (dc >> k) & 1]
            out.append("&".join(lits))
        return " | ".join(out)

    def cof(mask, k, val, n):
        # cofactor of variable k, result over the remaining n-1 variables
        out = 0
        j = 0
        for i in range(1 << n):
            if ((i >> k) & 1) == val:
                rest = (i & ((1 << k) - 1)) | ((i >> (k + 1)) << k)
                if (mask >> i) & 1:
                    out |= 1 << rest
        return out

    def show(mask, names, depth=0):
        n = len(names)
        for sv in split:
            if sv in names and n > 6:
                k = names.index(sv)
                rest = names[:k] + names[k + 1:]
                m0, m1 = cof(mask, k, 0, n), cof(mask, k, 1, n)
                if m0 == m1:
                    return show(m0, rest, depth)
                return f"({sv} ? {show(m1, rest, depth + 1)} : {show(m0, rest, depth + 1)})"
        # drop variables the function does not depend on
        for k in range(n - 1, -1, -1):
            if cof(mask, k, 0, n) == cof(mask, k, 1, n):
                return show(cof(mask, k, 0, n), names[:k] + names[k + 1:], depth)
        if n > 10:
            return "<" + str(n) + " vars: " + " ".join(names) + ">"
        return sop(mask, names)

    for b in nets:
        acc = set()
        support(b, acc, set())
        acc = sorted(acc, key=leaf_name)
        names = [leaf_name(x) for x in acc]
        full = (1 << (1 << len(acc))) - 1
        var = {}
        for k, x in enumerate(acc):
            m_ = 0
            for i in range(1 << len(acc)):
                if (i >> k) & 1:
                    m_ |= 1 << i
            var[x] = m_
        print(f"net {b} = {show(evaluate(b, var, full, {}), names)}")
    if nets:
        return

    for q, cn in sorted(ffq.items(), key=lambda x: x[1]):
        if only and not only.search(cn):
            continue
        c = cells[cn]["connections"]
        acc = set()
        for p in ("DATAIN", "ENA", "SCLR", "SLOAD", "SDATA"):
            support(c[p][0], acc, set())
        acc.add(q)
        acc = sorted(acc, key=leaf_name)
        names = [leaf_name(b) for b in acc]
        clk = c["CLK"][0]
        clkname = "tck" if clk in port_of else ("~tck" if clk in driver and cells[driver[clk][0]]["type"] == "MISTRAL_NOT" else leaf_name(clk))
        if len(acc) > maxs:
            print(f"{cn} [{clkname}] support {len(acc)}: {' '.join(names)}")
            continue
        full = (1 << (1 << len(acc))) - 1
        var = {}
        for k, b in enumerate(acc):
            m_ = 0
            for i in range(1 << len(acc)):
                if (i >> k) & 1:
                    m_ |= 1 << i
            var[b] = m_
        memo = {}
        ev = lambda net: evaluate(net, var, full, memo)
        ena, sclr, sload = ev(c["ENA"][0]), ev(c["SCLR"][0]), ev(c["SLOAD"][0])
        d, sd = ev(c["DATAIN"][0]), ev(c["SDATA"][0])
        qv = var[q]
        nxt = (ena & ((full ^ sclr) & ((sload & sd) | ((full ^ sload) & d)))) | ((full ^ ena) & qv)
        line = f"{alias.get(cn, cn)} [{clkname}] = {show(nxt, names)}"
        if c["ACLR"] != ["1"]:
            acc2 = set()
            support(c["ACLR"][0], acc2, set())
            acc2 = sorted(acc2, key=leaf_name)
            n2 = [leaf_name(b) for b in acc2]
            if len(acc2) <= maxs:
                full2 = (1 << (1 << len(acc2))) - 1
                var2 = {}
                for k, b in enumerate(acc2):
                    m_ = 0
                    for i in range(1 << len(acc2)):
                        if (i >> k) & 1:
                            m_ |= 1 << i
                    var2[b] = m_
                a = evaluate(c["ACLR"][0], var2, full2, {})
                line += f"   clear when {sop(full2 ^ a, n2)}"
        print(line)


if __name__ == "__main__":
    main()

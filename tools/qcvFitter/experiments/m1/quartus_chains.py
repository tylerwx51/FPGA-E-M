#!/usr/bin/env python3
"""How Quartus packs carry chains: from `qcvfitter unfit` of its bitstream.

  experiments/m1/quartus_chains.py <unfit prefix>   (reads <prefix>.json, <prefix>.pack)

Chains are followed along adder CO -> CI nets of the decoded netlist; decoded
cell names carry the site (a<x>_<y>_<z>...). Prints chain lengths (ALMs),
head slots, the number of chains per LAB that holds chain ALMs, and how many
of those LABs also hold non-chain ALMs.
"""
import json
import re
import sys
from collections import Counter, defaultdict


def main():
    pre = sys.argv[1]
    m = list(json.load(open(pre + ".json"))["modules"].values())[0]
    cells = m["cells"]
    site = {}
    for n in cells:
        g = re.match(r"a(\d+)_(\d+)_(\d+)", n)
        if g:
            site[n] = tuple(int(x) for x in g.groups())
    arith = {n: c for n, c in cells.items() if c["type"] == "MISTRAL_ALUT_ARITH"}
    co = {}
    for n, c in arith.items():
        co.setdefault(c["connections"]["CO"][0], []).append(n)
    nxt, has_prev = {}, set()
    for n, c in arith.items():
        ci = c["connections"]["CI"][0]
        if isinstance(ci, int) and ci in co:
            p = co[ci][0]
            nxt[p] = n
            has_prev.add(n)
    chains = []
    for n in arith:
        if n in has_prev:
            continue
        ch = [n]
        while ch[-1] in nxt:
            ch.append(nxt[ch[-1]])
        chains.append(ch)
    alm_of = lambda n: site[n]
    lens, heads = Counter(), Counter()
    lab_chains = defaultdict(set)
    chain_alms = set()
    for i, ch in enumerate(chains):
        alms = []
        for n in ch:
            a = alm_of(n)
            if not alms or alms[-1] != a:
                alms.append(a)
        lens[len(alms)] += 1
        heads[alms[0][2]] += 1
        for a in alms:
            lab_chains[a[:2]].add(i)
            chain_alms.add(a)
    used = defaultdict(set)
    for line in open(pre + ".pack"):
        t = line.split()
        if t and t[0] == "alm":
            g = re.match(r"a(\d+)_(\d+)_(\d+)", t[1])
            if g:
                x, y, z = (int(v) for v in g.groups())
                used[(x, y)].add(z)
    mixed = sum(1 for lab in lab_chains if any((lab + (z,)) not in chain_alms for z in used[lab]))
    per = Counter(len(v) for v in lab_chains.values())
    print("%s: %d chains, %d LABs with chain ALMs (%d of them also hold other ALMs), %d LABs used" %
          (pre, len(chains), len(lab_chains), mixed, len(used)))
    print("  chain length (ALMs): " + " ".join("%d:%d" % kv for kv in sorted(lens.items())))
    print("  head slot: " + " ".join("%d:%d" % kv for kv in sorted(heads.items())))
    print("  chains per chain LAB: " + " ".join("%d:%d" % kv for kv in sorted(per.items())))


if __name__ == "__main__":
    main()

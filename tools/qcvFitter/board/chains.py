#!/usr/bin/env python3
"""Where a build put its carry chains (docs/board.md): for every chain of the
.pack, its length in ALMs, the head's LAB slot, and whether it crosses a LAB
through the bypass (ALM 9 -> ALM 5 of the next LAB, or 4 -> 0 skipped).

usage: chains.py <name.pack> <name.place>
"""
import sys
from collections import Counter

pos = {}
for line in open(sys.argv[2]):
    p = line.split()
    if len(p) == 3 and p[0] == "obj":
        pos[p[1]] = p[2]
heads, lens, bypass, cross = Counter(), [], 0, 0
for line in open(sys.argv[1]):
    if not line.startswith("chain "):
        continue
    parts = line.rstrip("\n").split(" ", 1)[1]
    # "<name>$chain <alm1>$alm <alm2>$alm ..." : ALM objects end in $alm
    toks = parts.split("$alm")
    names = []
    first = toks[0].split("$chain ", 1)
    names.append(first[1] if len(first) > 1 else first[0])
    names += [t.strip() for t in toks[1:] if t.strip()]
    locs = [pos.get(n + "$alm") for n in names]
    locs = [l for l in locs if l]
    if not locs:
        continue
    slots = [(l.rsplit(".", 1)[0], int(l.rsplit(".", 1)[1])) for l in locs]
    heads[slots[0][1]] += 1
    lens.append(len(slots))
    for (t0, s0), (t1, s1) in zip(slots, slots[1:]):
        if t0 != t1:
            cross += 1
            if s0 == 9 and s1 == 5:
                bypass += 1
        elif s0 == 4 and s1 == 5:
            pass
print("chains %d, lengths %s" % (len(lens), sorted(lens)))
print("head slot -> count: %s" % dict(sorted(heads.items())))
print("LAB crossings %d, of them into ALM 5 (bypass of ALMs 0-4) %d" % (cross, bypass))

#!/usr/bin/env python3
"""Copies unfit stage files without the LAB logic (alm/chain/lab objects),
so a design whose LABs asm cannot encode yet (ddr_test's async clears) can
still be assembled: everything but class a (fabric logic) must come back.
  strip_labs.py <in prefix> <out prefix>"""
import shutil, sys
src, dst = sys.argv[1:3]
alms = set()
with open(src + ".pack") as f, open(dst + ".pack", "w") as o:
    for l in f:
        t = l.split()
        if t and t[0] == "alm":
            alms.add(t[1])
        if t and t[0] in ("alm", "chain", "lab"):
            continue
        o.write(l)
with open(src + ".place") as f, open(dst + ".place", "w") as o:
    for l in f:
        t = l.split()
        if len(t) > 1 and t[0] == "obj" and t[1] in alms:
            continue
        o.write(l)
for ext in (".json", ".route", ".bits", ".shell"):
    try:
        shutil.copy(src + ext, dst + ext)
    except FileNotFoundError:
        pass
print(f"{len(alms)} ALMs left out")

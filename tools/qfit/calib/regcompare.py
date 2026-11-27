#!/usr/bin/env python3
"""Compare every register of a calibration design: RTL (VCD) against the
decoded bitstream (qfit sim dumpff=...).

usage: regcompare.py <back-annotated calib.qsf> <rtl.vcd> <ff dump>
Registers are matched by the names in Quartus's back-annotation
(FF_X<x>_Y<y>_N<3*(2*alm+half)+1+ff> -> name). Prints, per register, the
first cycle it differs, sorted by that cycle: the earliest ones point at
the decode error, later ones are usually its consequences.
"""
import re
import sys
from collections import defaultdict


def parse_vcd(path):
    ids = {}  # vcd id -> list of (name, bit)
    scope = []
    vals = defaultdict(dict)  # (name, bit) -> {time: v}
    t = 0
    for line in open(path):
        tok = line.split()
        if not tok:
            continue
        if tok[0] == "$scope":
            scope.append(tok[2])
        elif tok[0] == "$upscope":
            scope.pop()
        elif tok[0] == "$var":
            width, ident, name = int(tok[2]), tok[3], tok[4]
            if len(scope) != 2:  # only signals directly in the top module
                continue
            lo = 0
            if len(tok) > 6 and tok[5].startswith("["):
                rng = tok[5].strip("[]").split(":")
                lo = int(rng[-1])
            ids.setdefault(ident, []).append((name, width, lo))
        elif line[0] == "#":
            t = int(line[1:])
        elif line[0] in "01" and len(tok) == 1:
            for name, w, lo in ids.get(line[1:].strip(), []):
                vals[(name, lo)][t] = int(line[0])
        elif line[0] == "b":
            bits, ident = tok[0][1:], tok[1]
            for name, w, lo in ids.get(ident, []):
                bits_p = bits.rjust(w, "0")
                for k in range(w):
                    vals[(name, lo + k)][t] = int(bits_p[w - 1 - k])
    return vals


def value_at(series, t):
    best, bt = 0, -1
    for tt, v in series.items():
        if bt < tt <= t:
            best, bt = v, tt
    return best


def main():
    qsf, vcd, dump = sys.argv[1:4]
    site_name = {}
    for l in open(qsf):
        m = re.search(r"FF_X(\d+)_Y(\d+)_N(\d+)\s+-to\s+\"?([^\"\s]+)", l)
        if m:
            x, y, n = int(m[1]), int(m[2]), int(m[3])
            j, ff = (n - 1) // 3, (n - 1) % 3
            site_name[(x, y, j // 2, j % 2, ff)] = m[4]
    lines = open(dump).read().split("\n")
    sites = [tuple(map(int, s.split(","))) for s in lines[0].split()]
    rows = [l for l in lines[1:] if l]
    vals = parse_vcd(vcd)
    first_bad = []
    unmatched = inverted = 0
    for col, s in enumerate(sites):
        name = site_name.get(s)
        if not name:
            unmatched += 1
            continue
        m = re.fullmatch(r"([A-Za-z_]\w*)(?:\[(\d+)\])?(~\w+)?", name)
        if not m:
            unmatched += 1
            continue
        key = (m[1], int(m[2] or 0))
        if key not in vals:
            unmatched += 1
            continue
        series = vals[key]
        rtl = [value_at(series, 10 * c + 1) for c in range(len(rows))]
        dec = [int(row[col]) for row in rows]
        # Quartus stores registers that power up 1 inverted (NOT-gate
        # push-back): a register that is the complement throughout matches.
        if dec == [1 - r for r in rtl]:
            inverted += 1
            continue
        for c in range(len(rows)):
            if dec[c] != rtl[c]:
                first_bad.append((c, name, s, rtl[c], dec[c]))
                break
    first_bad.sort()
    print("registers compared %d, unmatched %d, stored inverted %d, differing %d" %
          (len(sites) - unmatched, unmatched, inverted, len(first_bad)))
    for c, name, s, rv, dv in first_bad[:25]:
        print("cycle %4d  %-12s site x%d y%d alm%d %s ff%d  rtl %d decoded %d" %
              (c, name, s[0], s[1], s[2], "top" if s[3] == 0 else "bot", s[4], rv, dv))


if __name__ == "__main__":
    main()

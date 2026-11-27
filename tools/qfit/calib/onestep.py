#!/usr/bin/env python3
"""One-step check of the decoder: each register's next state from the RTL's
current state.

  onestep.py force <calib.v> <back-annotated qsf> <rtl.vcd> <ff header file> <cycles> > force.txt
  onestep.py check <calib.v> <back-annotated qsf> <rtl.vcd> <ff dump>

`force` writes, per cycle, the RTL state before that cycle's edge for every
decoded register (complemented for registers Quartus stores inverted: those
whose RTL initial value is 1). Run `qfit sim ... force=force.txt dumpff=...`,
then `check` reports every register whose captured value differs from the
RTL after the edge: each one is a local decode error, not a consequence of
an earlier one.
"""
import re
import sys
from collections import Counter

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from regcompare import parse_vcd, value_at  # noqa: E402


def load(calib_v, qsf, vcd, dump_header):
    inits = {}
    for m in re.finditer(r"reg (?:\[(\d+):0\] )?(\w+) = (\d+)'d(\d+);", open(calib_v).read()):
        w = int(m[1]) + 1 if m[1] else 1
        inits[m[2]] = (w, int(m[4]))
    for m in re.finditer(r"reg \[31:0\] (lfsr) = 32'h([0-9a-f]+);", open(calib_v).read()):
        inits[m[1]] = (32, int(m[2], 16))
    site_name = {}
    for l in open(qsf):
        m = re.search(r"FF_X(\d+)_Y(\d+)_N(\d+)\s+-to\s+\"?([^\"\s]+)", l)
        if m:
            x, y, n = int(m[1]), int(m[2]), int(m[3])
            j = (n - 1) // 3
            site_name[(x, y, j // 2, j % 2, (n - 1) % 3)] = m[4]
    sites = [tuple(map(int, s.split(","))) for s in open(dump_header).readline().split()]
    vals = parse_vcd(vcd)
    cols = []
    for s in sites:
        name = site_name.get(s)
        m = re.fullmatch(r"([A-Za-z_]\w*)(?:\[(\d+)\])?(~DUPLICATE)?", name or "")
        if not m or (m[1], int(m[2] or 0)) not in vals or m[1] not in inits:
            cols.append(None)
            continue
        base, bit = m[1], int(m[2] or 0)
        inv = (inits[base][1] >> bit) & 1
        cols.append((name, s, vals[(base, bit)], inv, (inits[base][1] >> bit) & 1))
    return cols


def rtl_before(col, c):
    """RTL value before edge c (initial value for c == 0)."""
    _, _, series, _, init = col
    return init if c == 0 else value_at(series, 10 * (c - 1) + 1)


def main():
    mode = sys.argv[1]
    cols = load(*sys.argv[2:6])
    if mode == "force":
        for c in range(int(sys.argv[6])):
            print("".join("-" if col is None else str(rtl_before(col, c) ^ col[3]) for col in cols))
        return 0
    rows = [l for l in open(sys.argv[5]).read().split("\n")[1:] if l]
    bad = Counter()
    examples = {}
    checked = 0
    for k, col in enumerate(cols):
        if col is None:
            continue
        checked += 1
        name, s, series, inv, _ = col
        for c, row in enumerate(rows):
            want = value_at(series, 10 * c + 1) ^ inv
            if int(row[k]) != want:
                bad[name] += 1
                examples.setdefault(name, (c, s, want))
    print("registers checked %d, with local errors %d, unforced columns %d" %
          (checked, len(bad), sum(col is None for col in cols)))
    for name, n in bad.most_common(30):
        c, s, want = examples[name]
        print("%-16s wrong %3d/%d cycles, first %d  site x%d y%d alm%d %s ff%d  want %d" %
              (name, n, len(rows), c, s[0], s[1], s[2], "top" if s[3] == 0 else "bot", s[4], want))
    return 0


if __name__ == "__main__":
    sys.exit(main())

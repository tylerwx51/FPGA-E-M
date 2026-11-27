#!/usr/bin/env python3
"""Compare the RTL trace (tb_calib) with the decoded-bitstream trace (qfit sim).

usage: compare.py <calib.pin> <rtl.trace> <qfit.trace>
Pins are matched to q_out bits through Quartus's .pin report. Prints the
first mismatching cycle and per-bit mismatch counts.
"""
import re
import sys


def main():
    pin_file, rtl_file, dec_file = sys.argv[1:4]
    pin_of = {}
    for line in open(pin_file, errors="replace"):
        f = [x.strip() for x in line.split(":")]
        if len(f) > 2:
            m = re.fullmatch(r"q_out\[(\d+)\]", f[0])
            if m:
                pin_of[f[1]] = int(m.group(1))
    rtl = [l.strip() for l in open(rtl_file) if l.strip()]
    dec = open(dec_file).read().split("\n")
    names = dec[0].split()
    rows = [l.split()[0] for l in dec[1:] if l.strip()]
    bit_of_col = [pin_of.get(n) for n in names]
    if None in bit_of_col:
        print("unmapped pins:", [n for n, b in zip(names, bit_of_col) if b is None])
    n = min(len(rtl), len(rows))
    bad = [0] * 16
    first = None
    for c in range(n):
        for col, b in enumerate(bit_of_col):
            if b is None:
                continue
            r = rtl[c][15 - b]
            if rows[c][col] != r:
                bad[b] += 1
                if first is None:
                    first = (c, b)
    total = sum(bad)
    print("cycles %d  mismatching bit-cycles %d  first %s" % (n, total, first))
    print("per q_out bit:", " ".join("%d:%d" % (b, bad[b]) for b in range(16)))
    return 0 if total == 0 else 1


if __name__ == "__main__":
    sys.exit(main())

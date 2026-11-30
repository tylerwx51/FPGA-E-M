# board/designs/brd_m10k_dc: QCV_M10K written on 50 MHz, read on 74.25 MHz
# (expected: the RTL, rtlsim.sh with RAMs at zero).
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import brdfields as bf

NODES = ["Source/Probe #0"]
FIELDS = ([("magic", 16), ("npassA", 16), ("npassB", 16), ("nbadA", 8), ("nbadB", 8)]
          + [("A_1024x10_round%d" % k, 32) for k in (3, 2, 1, 0)]
          + [("B_256x40_round%d" % k, 32) for k in (3, 2, 1, 0)])
SIGS = [f for f, w in FIELDS if "round" in f]


def props(r, allv, near):
    sim = bf.decode_x(bf.expected("brd_m10k_dc"), FIELDS)
    a = bf.decode(r.get("probe_a0"), FIELDS)
    b = bf.decode(r.get("probe_b0"), FIELDS)
    p = [("magic", b["magic"] == 0xB005, "%x" % (b["magic"] or 0), "b005")]
    for k in ("npassA", "npassB"):
        p.append(("%s advances" % k, a[k] != b[k], "%s -> %s" % (a[k], b[k]), "changes"))
    for k in ("nbadA", "nbadB"):
        p.append((k, b[k] == sim[k], b[k], sim[k]))
    for f in SIGS:
        p.append(("%s = simulation" % f, b[f] == sim[f], "%x" % b[f], "%x" % sim[f] if sim[f] is not None else "X"))
    return p

# board/designs/brd_pll: PLL lock and output frequencies. Expected values are
# arithmetic (the RTL simulation's PLL model is ideal): 2^24 * 74.25 / 50 =
# 24,914,165.76 edges of each output per window, +-2 for the synchronisers.
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import brdfields as bf

NODES = ["Source/Probe #0"]
FIELDS = [("magic", 16), ("nwin", 16), ("locked", 1), ("lost", 7), ("f0", 32), ("f1", 32), ("skew", 16), ("pad", 8)]
EXP = 2 ** 24 * 74.25 / 50


def props(r, allv, near):
    a = bf.decode(r.get("probe_a0"), FIELDS)
    b = bf.decode(r.get("probe_b0"), FIELDS)
    p = []
    p.append(("magic", b["magic"] == 0xB002, "%x" % (b["magic"] or 0), "b002"))
    p.append(("windows advance (2 s apart)", a["nwin"] != b["nwin"], "%s -> %s" % (a["nwin"], b["nwin"]), "changes"))
    p.append(("PLL locked", b["locked"] == 1, b["locked"], 1))
    p.append(("lock lost since configuration", b["lost"] == 0, b["lost"], 0))
    for k in ("f0", "f1"):
        for s, v in (("a", a), ("b", b)):
            p.append(("output %s edges per 2^24 clk50 (%s)" % (k[1], s), v[k] is not None and abs(v[k] - EXP) <= 2,
                      v[k], "%.2f +-2" % EXP))
    ok = a["skew"] is not None and b["skew"] is not None and min((a["skew"] - b["skew"]) % 65536, (b["skew"] - a["skew"]) % 65536) <= 2
    p.append(("edge count output 1 - output 0 stable", ok, "%s, %s" % (a["skew"], b["skew"]), "equal +-2"))
    return p

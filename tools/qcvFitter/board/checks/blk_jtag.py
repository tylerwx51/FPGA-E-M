# Expected values for tests/designs/blk_jtag (from its RTL):
# probe = {16'hF2A0, src, 28'h1234567, cnt}, cnt += src + 1 at 50 MHz.
NODES = ["Source/Probe #0"]
F = 50e6


def props(r, allv, near):
    p = []
    inst = " ".join(allv.get("sp_instance", []))
    p.append(("source/probe instance 0: 4 / 80 / STAT", "0 4 80 STAT" in inst, inst or "none", "0 4 80 STAT"))
    p.append(("probe constants", r.get("const") == "F2A0 1234567", r.get("const"), "F2A0 1234567"))
    p.append(("source initial value", r.get("src0") == "0", r.get("src0"), "0"))
    p.append(("count rate, source 0 (/s)", near(r.get("rate0"), F, 0.02), r.get("rate0"), "%.0f +-2%%" % F))
    for v in "5AF0":
        n = int(v, 16)
        p.append(("source %s read back (source side)" % v, (r.get("src_rd_" + v) or "").upper().lstrip("0") == v.lstrip("0"),
                  r.get("src_rd_" + v), v))
        p.append(("source %s seen by the probe" % v, r.get("src_probe_" + v) == v, r.get("src_probe_" + v), v))
        p.append(("count rate, source %s (/s)" % v, near(r.get("rate_" + v), F * (n + 1), 0.02), r.get("rate_" + v),
                  "%.0f +-2%%" % (F * (n + 1))))
    return p

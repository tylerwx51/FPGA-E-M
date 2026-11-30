"""Probe fields of the BRD self-test designs, and the comparison with the
RTL simulation (checks/<design>.expected, written by rtlsim.sh)."""
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def decode(hexv, fields):
    """fields: [(name, width)] from the probe's MSB down."""
    v = int(hexv, 16) if hexv and "x" not in hexv.lower() else None
    total = sum(w for _, w in fields)
    out, pos = {}, total
    for name, w in fields:
        pos -= w
        out[name] = None if v is None else (v >> pos) & ((1 << w) - 1)
    return out


def expected(design, inst="u_status"):
    """Field values of the simulated probe; X digits make a field None."""
    for line in open(os.path.join(HERE, design + ".expected")):
        p = line.split()
        if len(p) == 3 and p[0] == "probe" and p[1] == inst:
            return p[2]
    raise SystemExit("no expected probe for %s %s" % (design, inst))


def decode_x(binv, fields):
    """Fields of a simulated probe printed in binary (rtlsim.sh, %b); a field
    with any x or z bit is None."""
    total = sum(w for _, w in fields)
    assert len(binv) == total, (len(binv), total)
    out, pos = {}, 0
    for name, w in fields:
        s = binv[pos:pos + w]
        out[name] = None if any(c not in "01" for c in s) else int(s, 2)
        pos += w
    return out


def compare(design, r, fields, exact, inst=0, extra=None):
    """Properties: magic, windows advancing, nbad as simulated, every field in
    `exact` equal to the simulation."""
    sim = decode_x(expected(design, "u_status" if inst == 0 else inst), fields)
    a = decode(r.get("probe_a%d" % inst if isinstance(inst, int) else inst), fields)
    b = decode(r.get("probe_b%d" % inst if isinstance(inst, int) else inst), fields)
    p = []
    p.append(("magic", b["magic"] == sim["magic"], "%x" % (b["magic"] or 0), "%x" % sim["magic"]))
    adv = a["nwin"] is not None and b["nwin"] is not None and b["nwin"] != a["nwin"]
    p.append(("windows advance (2 s apart)", adv, "%s -> %s" % (a["nwin"], b["nwin"]), "changes"))
    # nbad counts windows that differ from the one before; the RTL (RAMs
    # started at zero, as after configuration) says how many start-up windows do.
    p.append(("windows differing from the previous (nbad)", b["nbad"] == sim["nbad"], b["nbad"], sim["nbad"]))
    for f in exact:
        p.append(("%s = simulation" % f, b[f] == sim[f], "%x" % b[f] if b[f] is not None else None,
                  "%x" % sim[f] if sim[f] is not None else "X"))
    return p, a, b, sim

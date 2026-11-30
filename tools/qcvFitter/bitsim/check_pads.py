#!/usr/bin/env python3
"""Regression check for unfit's pad decoding (docs/bitsim.md section 3).

    check_pads.py <prefix> <file.pin>

Every input pad of the design (the `.pin` file's inputs and bidirectional
pins, HPS pins excepted) must come back as a MISTRAL_IB/IO whose O feeds
logic, and no opaque block may be the only driver of a net that logic reads.
Before the fix, fdtd2d's KEY, SW[0..2] and HDMI_TX_INT reached the fabric on
GPIO DATAIN.1 (KEY[1] through the HMC bypass) and unfit left them on opaque
GPIO/HMC cells: the decoded design could not see its push buttons.
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import prep  # noqa: E402


def main():
    prefix, pinfile = sys.argv[1:3]
    want = []
    for line in open(pinfile):
        f = [x.strip() for x in line.split(":")]
        if len(f) >= 4 and f[2] in ("input", "bidir") and f[0] and "HPS" not in f[0] and not f[0].startswith(("~", "altera_reserved")):
            want.append(f[0])
    m = json.load(open(prefix + ".json"))["modules"]["top"]
    readers = {}
    for n, c in m["cells"].items():
        for p, bits in c["connections"].items():
            if c.get("port_directions", {}).get(p) != "output":
                for b in bits:
                    readers.setdefault(b, []).append(n)
    bad = []
    for name in want:
        c = m["cells"].get(name + "$pad")
        if c is None or c["type"] not in ("MISTRAL_IB", "MISTRAL_IO"):
            bad.append(f"{name}: no input pad cell")
            continue
        o = c["connections"].get("O", [None])[0]
        if not readers.get(o):
            bad.append(f"{name}: pad O {o} feeds nothing")
    opaque = prep.check_opaque_outputs(m)
    for b in bad + [f"opaque output feeds logic: {x}" for x in opaque]:
        print("check_pads: " + b)
    print(f"check_pads: {len(want)} input pads, {len(bad)} wrong, {len(opaque)} opaque outputs feeding logic: "
          f"{'PASS' if not bad and not opaque else 'FAIL'}")
    sys.exit(1 if bad or opaque else 0)


if __name__ == "__main__":
    main()

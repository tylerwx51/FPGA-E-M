#!/usr/bin/env python3
"""Changes the function of a few LUTs of an unfit design, two ways:

  * in the .pack, as t.mask/b.mask keys (what asm reads; the netlist stays
    as unfit wrote it), and
  * in a copy of the netlist JSON, as the cells' LUT parameter: the
    prediction of what the edited bitstream should do.

The LUTs chosen feed a register whose output drives an output pad, so the
change is visible at the pins; each is inverted (mask' = ~mask).

  edit_luts.py <in.json> <in.pack> <out.json> <out.pack> [count]
"""
import json
import sys


def main():
    in_json, in_pack, out_json, out_pack = sys.argv[1:5]
    count = int(sys.argv[5]) if len(sys.argv) > 5 else 3
    doc = json.load(open(in_json))
    top = next(n for n, m in doc["modules"].items() if m.get("attributes", {}).get("top"))
    cells = doc["modules"][top]["cells"]

    def q(c):
        return cells[c]["connections"].get("Q", [None])[0]

    pad_nets = {c["connections"]["I"][0] for c in cells.values() if c["type"] == "MISTRAL_OB"}
    ff_by_d = {}
    for name, c in cells.items():
        if c["type"] == "MISTRAL_FF" and c["connections"]["Q"][0] in pad_nets:
            ff_by_d.setdefault(c["connections"]["DATAIN"][0], []).append(name)

    chosen = []
    lines = open(in_pack).read().splitlines()
    out_lines = []
    for line in lines:
        tok = line.split()
        if len(chosen) < count and tok and tok[0] == "alm":
            slots = dict(t.split("=", 1) for t in tok[2:] if "=" in t)
            for slot, key in (("t.lut", "t.mask"), ("b.lut", "b.mask"), ("lut6", "t.mask")):
                cell = slots.get(slot)
                if not cell or cell not in cells or not cells[cell]["type"].startswith("MISTRAL_ALUT"):
                    continue
                if q(cell) not in ff_by_d or key in slots:
                    continue
                bits = cells[cell]["parameters"]["LUT"]
                width = len(bits)
                inv = "".join("1" if b == "0" else "0" for b in bits)
                cells[cell]["parameters"]["LUT"] = inv
                digits = (width + 3) // 4
                line += " %s=%0*x" % (key, digits, int(inv, 2))
                chosen.append((cell, bits, inv))
                break
        out_lines.append(line)
    if len(chosen) < count:
        sys.exit("edit_luts: only %d suitable LUTs" % len(chosen))
    open(out_pack, "w").write("\n".join(out_lines) + "\n")
    json.dump(doc, open(out_json, "w"), indent=1)
    for cell, old, new in chosen:
        print("edited %s: LUT %s -> %s" % (cell, old, new))


if __name__ == "__main__":
    main()

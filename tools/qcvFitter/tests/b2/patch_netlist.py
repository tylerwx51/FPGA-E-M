#!/usr/bin/env python3
"""B2 function test: rebuild a Yosys netlist from decoded MLAB cells.

usage: patch_netlist.py <netlist.json> <decoded.txt> <out.json> [--mutate]

decoded.txt (test_mlab --decode) lists every MISTRAL_MLAB cell and absorbed
read register as decoded from the settings read back from the device, with
each pin as a reference to a net of the original netlist ("cell:PORT:bit",
"0", "1"). The cells' connections are replaced by the decoded ones, INIT is
set from the decoded contents. Every MISTRAL_MLAB cell must be listed.
--mutate swaps read address bits 0 and 1 of the first cell (negative control).
"""
import json
import sys


def main():
    src, dec, out = sys.argv[1:4]
    mutate = "--mutate" in sys.argv[4:]
    j = json.load(open(src))
    top = next(m for m in j["modules"].values() if m.get("attributes", {}).get("top"))
    cells = top["cells"]

    def resolve(ref):
        if ref in ("0", "1"):
            return ref
        if ref == "x":
            return "x"
        cn, port, bit = ref.rsplit(":", 2)
        return cells[cn]["connections"][port][int(bit)]

    lines = [l.split() for l in open(dec) if l.strip()]
    # Resolve every reference against the original netlist first.
    new = {}
    for t in lines:
        kind, name, kv = t[0], t[1], t[2:]
        pins = {}
        for k, v in zip(kv[::2], kv[1::2]):
            if k == "INIT":
                pins[k] = v
            else:
                pins[k] = resolve(v)
        new[name] = (kind, pins)
    listed = set(n for n, (k, _) in new.items() if k == "cell")
    mlabs = set(n for n, c in cells.items() if c["type"] == "MISTRAL_MLAB")
    if listed != mlabs:
        print("patch: %d MLAB cells, %d decoded" % (len(mlabs), len(listed)))
        return 1
    first = True
    for name, (kind, pins) in sorted(new.items()):
        c = cells[name]
        cc = c["connections"]
        if kind == "cell":
            for p in ("CLK1", "A1EN", "A1DATA", "B1DATA"):
                cc[p] = [pins[p]]
            cc["A1ADDR"] = [pins["A1ADDR.%d" % i] for i in range(5)]
            cc["B1ADDR"] = [pins["B1ADDR.%d" % i] for i in range(5)]
            if mutate and first:
                cc["B1ADDR"][0], cc["B1ADDR"][1] = cc["B1ADDR"][1], cc["B1ADDR"][0]
                first = False
            init = int(pins["INIT"], 16)
            if init:
                c.setdefault("parameters", {})["INIT"] = format(init, "032b")
        else:
            for p in ("DATAIN", "CLK", "Q"):
                cc[p] = [pins[p]]
            cc["ENA"], cc["ACLR"], cc["SCLR"], cc["SLOAD"], cc["SDATA"] = ["1"], ["1"], ["0"], ["0"], ["0"]
    json.dump(j, open(out, "w"))
    print("patch: %d MLAB cells and %d read registers from the decoded settings%s" %
          (len(listed), sum(1 for k, _ in new.values() if k == "ff"), " (mutated)" if mutate else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())

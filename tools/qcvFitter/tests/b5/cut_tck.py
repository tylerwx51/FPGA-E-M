#!/usr/bin/env python3
"""Cut the JTAG side out of a netlist decoded by `qcvfitter unfit`.

Keeps the hard JTAG block's fabric ports and every cell in the TCK domain:
the registers clocked from TCKUTAP (directly, through clock buffers or
inverters) and the combinational cones that feed them and TDOUTAP. Registers
of other clock domains become constant 0 (their power-up value; their clocks
never run in the testbench). Anything else feeding the cone (opaque blocks,
input pads) becomes a module input `free_<net>`.

    cut_tck.py <unfit.json> <out.json> [--module NAME] [--keep-type REGEX] [--flip-aclr]

--keep-type keeps cells of matching types whole (with the cones of all their
inputs): a black-boxed hub (qcv_sld_hub) that the testbench simulates from
its RTL.

The result has ports tck, tms, tdi (inputs), tdo (output) and the free inputs;
Yosys turns it into Verilog for the bus-functional testbench.
"""
import json
import re
import sys

COMB = ("MISTRAL_ALUT", "MISTRAL_NOT", "MISTRAL_CLKBUF")


def main():
    src, dst = sys.argv[1], sys.argv[2]
    name = sys.argv[sys.argv.index("--module") + 1] if "--module" in sys.argv else "hubref"
    keep_re = re.compile(sys.argv[sys.argv.index("--keep-type") + 1]) if "--keep-type" in sys.argv else None
    mods = json.load(open(src))["modules"]
    top = next(n for n, m in mods.items() if m.get("attributes", {}).get("top")) if any(
        m.get("attributes", {}).get("top") for m in mods.values()) else next(iter(mods))
    cells = mods[top]["cells"]
    ports = mods[top]["ports"]

    # Drivers of every net bit. unfit lists a clock buffer's output both on the
    # MISTRAL_CLKBUF cell and on the opaque CMUX settings block; the cell wins.
    driver = {}
    for cn, c in cells.items():
        for p, bits in c["connections"].items():
            if c["port_directions"].get(p) == "output":
                for i, b in enumerate(bits):
                    if isinstance(b, int) and (b not in driver or not c["type"].startswith("QCV_OPAQUE")):
                        driver[b] = (cn, p, i)
    for pn, p in ports.items():
        if p["direction"] == "input":
            for i, b in enumerate(p["bits"]):
                driver[b] = ("$port", pn, i)

    ctrl = [cn for cn, c in cells.items() if c["type"] in ("QCV_OPAQUE_CTRL", "cyclonev_jtag")]
    if len(ctrl) != 1:
        sys.exit(f"expected one hard JTAG block, found {len(ctrl)}")
    cc = cells[ctrl[0]]["connections"]

    def pin(*names):
        for n in names:
            if n in cc:
                return cc[n][0]
        sys.exit(f"hard JTAG block has none of {names}")

    tck, tms, tdi = pin("TCKUTAP", "tckutap"), pin("TMSUTAP", "tmsutap"), pin("TDIUTAP", "tdiutap")
    tdo = pin("TDOUTAP", "tdoutap")

    # TCK and everything derived from it through clock buffers and inverters
    # (a MISTRAL_NOT, or, in a netlist decoded from a qcvFitter bitstream, a
    # LUT whose output depends on the TCK input alone: an inverter in an ALM).
    lut_ins = {"MISTRAL_ALUT2": "AB", "MISTRAL_ALUT3": "ABC", "MISTRAL_ALUT4": "ABCD", "MISTRAL_ALUT5": "ABCDE",
               "MISTRAL_ALUT6": "ABCDEF"}

    def lut_of_one(c, nets):
        ins = lut_ins.get(c["type"])
        if not ins:
            return False
        conn = c["connections"]
        hit = [i for i, n in enumerate(ins) if conn.get(n, [None])[0] in nets]
        if len(hit) != 1:
            return False
        v = c["parameters"].get("LUT", "0")
        mask = int(v, 2) if set(v) <= {"0", "1"} else int(v)
        k, n = hit[0], len(ins)
        # f must not depend on any input but k, for any value of the others.
        consts = {i: conn.get(x, ["0"])[0] for i, x in enumerate(ins)}
        f0 = f1 = None
        for a in range(1 << n):
            ok = all(consts[i] not in ("0", "1") or ((a >> i) & 1) == int(consts[i]) for i in range(n) if i != k)
            if not ok:
                continue
            b = (mask >> a) & 1
            if (a >> k) & 1:
                if f1 is not None and f1 != b:
                    return False
                f1 = b
            else:
                if f0 is not None and f0 != b:
                    return False
                f0 = b
        return f0 is not None and f1 is not None and f0 != f1

    tck_nets = {tck}
    grew = True
    while grew:
        grew = False
        for c in cells.values():
            q = None
            if c["type"] in ("MISTRAL_CLKBUF", "MISTRAL_NOT") and c["connections"]["A"][0] in tck_nets:
                q = c["connections"]["Q"][0]
            elif lut_of_one(c, tck_nets):
                q = c["connections"]["Q"][0]
            if q is not None and q not in tck_nets:
                tck_nets.add(q)
                grew = True

    keep = set()
    const0 = set()
    free = set()
    todo = [tdo]
    for cn, c in cells.items():
        if c["type"] == "MISTRAL_FF" and c["connections"]["CLK"][0] in tck_nets:
            keep.add(cn)
            for p, bits in c["connections"].items():
                todo += [b for b in bits if isinstance(b, int)]
    seen = set()
    while todo:
        b = todo.pop()
        if b in seen:
            continue
        seen.add(b)
        if b in (tck, tms, tdi):
            continue
        d = driver.get(b)
        if d is None:
            free.add(b)
            continue
        cn, p, _ = d
        if cn == "$port":
            free.add(b)
            continue
        c = cells[cn]
        if c["type"].startswith(COMB):
            keep.add(cn)
            for q, bits in c["connections"].items():
                if c["port_directions"][q] == "input":
                    todo += [x for x in bits if isinstance(x, int)]
        elif c["type"] == "MISTRAL_FF":
            if cn not in keep:
                const0.add(b)
        elif keep_re and keep_re.fullmatch(c["type"]):
            keep.add(cn)
            for q, bits in c["connections"].items():
                if c["port_directions"][q] == "input":
                    todo += [x for x in bits if isinstance(x, int)]
        else:
            free.add(b)

    def sub(bits):
        return ["0" if b in const0 else b for b in bits]

    out_cells = {}
    flip = "--flip-aclr" in sys.argv
    nxt = max(driver) + 1
    for cn in sorted(keep):
        c = dict(cells[cn])
        c["connections"] = {p: sub(bits) for p, bits in c["connections"].items()}
        if flip and c["type"] == "MISTRAL_FF" and c["connections"]["ACLR"] != ["1"]:
            a = c["connections"]["ACLR"][0]
            out_cells[cn + ".aclrflip"] = {"type": "MISTRAL_NOT", "parameters": {}, "attributes": {},
                                           "port_directions": {"A": "input", "Q": "output"},
                                           "connections": {"A": [a], "Q": [nxt]}}
            c["connections"]["ACLR"] = [nxt]
            nxt += 1
        out_cells[cn] = c
    out_ports = {
        "tck": {"direction": "input", "bits": [tck]},
        "tms": {"direction": "input", "bits": [tms]},
        "tdi": {"direction": "input", "bits": [tdi]},
        "tdo": {"direction": "output", "bits": [tdo]},
    }
    for b in sorted(free):
        out_ports[f"free_{b}"] = {"direction": "input", "bits": [b]}
    out = {"creator": "cut_tck.py", "modules": {name: {
        "attributes": {"top": "00000000000000000000000000000001"},
        "ports": out_ports, "cells": out_cells, "netnames": {}}}}
    json.dump(out, open(dst, "w"))
    nff = sum(1 for c in out_cells.values() if c["type"] == "MISTRAL_FF")
    print(f"cut: {len(out_cells)} cells ({nff} registers), {len(const0)} constant inputs "
          f"from other clock domains, {len(free)} free inputs", file=sys.stderr)


if __name__ == "__main__":
    main()

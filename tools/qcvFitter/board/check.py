#!/usr/bin/env python3
"""Judge a board check's output ("R key value" lines from checks/<design>.tcl)
against the values the design's RTL gives in simulation (docs/board.md).

usage: check.py <design> <check.out>
Prints one line per property: PASS/FAIL, name, read value, expected value;
then "board <design>: PASS" or "board <design>: FAIL (n of m)"; exit 0/1.
"""
import importlib.util
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def load(path):
    r, errors, jtag = {}, [], []
    for line in open(path, errors="replace"):
        line = line.rstrip("\n")
        if line.startswith("E "):
            errors.append(line[2:])
        elif line.startswith("R jtagconfig "):
            jtag.append(line[len("R jtagconfig "):])
        elif line.startswith("R "):
            k, _, v = line[2:].partition(" ")
            r.setdefault(k, []).append(v)
    one = {k: v[-1] for k, v in r.items()}
    return one, r, errors, jtag


def near(x, want, tol):
    try:
        x = float(x)
    except (TypeError, ValueError):
        return False
    return abs(x - want) <= tol * abs(want)


def jtag_props(jtag, nodes):
    """Hub enumeration as jtagconfig -n shows it: every expected node line."""
    text = "\n".join(jtag)
    out = []
    for n in nodes:
        out.append(("hub lists %s" % n, n in text, " / ".join(l.strip() for l in jtag if "Node" in l) or "no nodes", n))
    return out


def main():
    design, path = sys.argv[1], sys.argv[2]
    one, allv, errors, jtag = load(path)
    spec = importlib.util.spec_from_file_location("exp", os.path.join(HERE, "checks", design + ".py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    props = jtag_props(jtag, getattr(m, "NODES", []))
    props += m.props(one, allv, near)
    for e in errors:
        props.append(("quartus_stp error", False, e, "none"))
    bad = 0
    for name, ok, got, want in props:
        bad += not ok
        print("%-4s %-40s read %-28s expected %s" % ("PASS" if ok else "FAIL", name, got, want))
    print("board %s: %s" % (design, "PASS" if bad == 0 and props else "FAIL (%d of %d)" % (bad, len(props))))
    sys.exit(1 if bad or not props else 0)


if __name__ == "__main__":
    main()

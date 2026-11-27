#!/usr/bin/env python3
"""Yosys JSON of the mapped ECO module -> the line format `qfit eco` reads."""
import json
import sys

m = json.load(open(sys.argv[1]))["modules"]["eco"]
out = open(sys.argv[2], "w")
for n, p in m["ports"].items():
    out.write("port %s %s %s\n" % (n, "out" if p["direction"] == "output" else "in", p["bits"][0]))
for n, c in m["cells"].items():
    out.write("cell %s %s\n" % (c["type"], n.replace(" ", "_")))
    for k, v in c.get("parameters", {}).items():
        out.write("param %s %s\n" % (k, v))
    for k, v in c["connections"].items():
        out.write("conn %s %s\n" % (k, v[0]))

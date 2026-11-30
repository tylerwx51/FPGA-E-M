#!/usr/bin/env python3
"""Writes a copy of a shell file with one DQS16 setting changed and the key
recomputed (sha256 of the configuration lines, pin lines without the name),
i.e. a consistent shell of a different HPS configuration.
  reshell.py <in.shell> <out.shell>"""
import hashlib, sys
lines = open(sys.argv[1]).read().splitlines()
cfg_kinds = ("pin", "gpio", "block", "oram", "set", "inv", "pbit", "cbit")
done = False
for i, l in enumerate(lines):
    t = l.split()
    if not done and t[0] == "set" and t[1] == "DQS16" and t[6].startswith("0x"):
        lines[i] = " ".join(t[:6] + ["0x%02x" % (int(t[6], 16) ^ 1)])
        done = True
cfg = ""
for l in lines:
    t = l.split()
    if t and t[0] in cfg_kinds:
        cfg += (" ".join(t[:6]) if t[0] == "pin" else l) + "\n"
key = hashlib.sha256(cfg.encode()).hexdigest()[:16]
lines = [("key " + key) if l.startswith("key ") else l for l in lines]
open(sys.argv[2], "w").write("\n".join(lines) + "\n")
print("changed one DQS16 setting; key", key)

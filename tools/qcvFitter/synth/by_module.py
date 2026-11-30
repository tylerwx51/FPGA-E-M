"""Per-module cell table of a flattened Yosys netlist (synth_intel_alm output).

usage: python3 by_module.py <netlist.json> [rows] [top]

Cells made after flattening (techmap, abc9, autoname) carry no hdlname, and
autoname names them after a net they drive: an engine's output adders end up
named after fdtd_core's chain wires c_h / c_e. So a cell's module is taken
from, in order: its hdlname; the deepest-scoped net name on its outputs
(engine-internal names win over the core wire they also drive); the modules of
the cells reading its outputs (majority), then of the cells driving its inputs.
"""
import collections
import json
import re
import sys

d = json.load(open(sys.argv[1]))
top = sys.argv[3] if len(sys.argv) > 3 else "fdtd2d_top"
mod = d["modules"][top]
cells = mod["cells"]


def group_of(path):
    """hdlname-style path ("u_core g_eng[3] u_eng h5_a") or dotted name -> group."""
    n = path.replace("\\", "")
    m = re.search(r"g_eng\[(\d+)\]", n)
    if m:
        return "engine%02d" % int(m.group(1))
    return re.split(r"[ .\[$]", n)[0] or "?"


def depth(path):
    return len(re.findall(r"[ .]", path.replace("\\", "")))


# net bit -> deepest scoped name
bitscope = {}
for name, nn in mod["netnames"].items():
    hn = nn.get("attributes", {}).get("hdlname")
    p = hn if hn else (name if not name.startswith("$") else None)
    # names autoname made up ("u_core.c_h_MISTRAL_FF_Q_100_DATAIN_...") say nothing
    if not p or depth(p) == 0 or "MISTRAL_" in p:
        continue
    for b in nn["bits"]:
        if isinstance(b, int) and (b not in bitscope or depth(p) > depth(bitscope[b])):
            bitscope[b] = p

def is_out(c, port):
    return c.get("port_directions", {}).get(port) == "output"

drivers = collections.defaultdict(list)   # bit -> cells
readers = collections.defaultdict(list)
for name, c in cells.items():
    for port, bits in c["connections"].items():
        for b in bits:
            if isinstance(b, int):
                (drivers if is_out(c, port) else readers)[b].append(name)

grp = {}
for name, c in cells.items():
    hn = c.get("attributes", {}).get("hdlname")
    if hn and depth(hn) > 0:
        grp[name] = group_of(hn)
        continue
    best = None
    for port, bits in c["connections"].items():
        if is_out(c, port):
            for b in bits:
                p = bitscope.get(b) if isinstance(b, int) else None
                if p and (best is None or depth(p) > depth(best)):
                    best = p
    if best:
        grp[name] = group_of(best)

for direction in ("fanout", "fanin"):
    for _ in range(20):
        changed = 0
        for name, c in cells.items():
            if name in grp:
                continue
            votes = collections.Counter()
            for port, bits in c["connections"].items():
                if is_out(c, port) == (direction == "fanout"):
                    for b in bits:
                        if isinstance(b, int):
                            for o in (readers if direction == "fanout" else drivers)[b]:
                                if o in grp:
                                    votes[grp[o]] += 1
            if votes:
                grp[name] = votes.most_common(1)[0][0]
                changed += 1
        if not changed:
            break

per = collections.defaultdict(collections.Counter)
for name, c in cells.items():
    per[grp.get(name, group_of(name))][c["type"].replace("MISTRAL_", "")] += 1

# MLAB: one LAB holds 32 words x 20 bits behind one write port and one read address
labs = collections.Counter()
mlab_groups = collections.defaultdict(int)
for name, c in cells.items():
    if c["type"] == "MISTRAL_MLAB":
        cn = c["connections"]
        key = (grp.get(name, "?"), tuple(cn["CLK1"]), tuple(cn["A1EN"]), tuple(cn["A1ADDR"]), tuple(cn["B1ADDR"]))
        mlab_groups[key] += 1
for key, bits in mlab_groups.items():
    labs[key[0]] += -(-bits // 20)

tot = collections.Counter()
eng = collections.Counter()
ne = 0
eng_labs = 0
for g, c in per.items():
    if g.startswith("engine"):
        eng.update(c)
        ne += 1
        eng_labs += labs[g]
    tot.update(c)
keys = ["ALUT2", "ALUT3", "ALUT4", "ALUT5", "ALUT6", "ALUT_ARITH", "NOT", "FF", "MLAB", "M10K", "MUL18X18", "MUL27X27"]


def halves(c):
    return sum(c["ALUT%d" % i] for i in range(2, 7)) + c["ALUT_ARITH"] + c["MLAB"]


def row(n, c, div=1):
    print("%-14s" % n, " ".join("%s=%d" % (k, c[k] // div) for k in keys if c[k]),
          " halves=%d" % (halves(c) // div))


print("per-module rows are approximate (cells made after flattening are assigned by\n"
      "net names and neighbours); engine.sh gives exact numbers for one engine")
print("engine groups:", ne)
if ne:
    row("avg engine", eng, ne)
row("total", tot)
nlabs = sum(labs.values())
print("ALUT halves (LUT + arith + MLAB): %d of 83820" % halves(tot))
print("MLAB: %d cells in %d LABs (%d memories; %d LABs in engines); "
      "counting LAB area instead of cells: %d ALUT halves"
      % (tot["MLAB"], nlabs, len(mlab_groups), eng_labs, halves(tot) - tot["MLAB"] + 20 * nlabs))
print("DSP: %d MUL18X18 + %d MUL27X27 + %d MUL9X9 -> %d blocks (two 18x18 or one 27x27 per block; device: 112)"
      % (tot["MUL18X18"], tot["MUL27X27"], tot["MUL9X9"],
         -(-tot["MUL18X18"] // 2) + tot["MUL27X27"] + -(-tot["MUL9X9"] // 3)))
print("M10K: %d of 553" % tot["M10K"])
rows = int(sys.argv[2]) if len(sys.argv) > 2 else 25
rest = [(g, c) for g, c in per.items() if not g.startswith("engine") or g == "engine00"]
for g, c in sorted(rest, key=lambda kv: -sum(kv[1].values()))[:rows]:
    if halves(c) or c["FF"] or c["M10K"]:
        row(g, c)

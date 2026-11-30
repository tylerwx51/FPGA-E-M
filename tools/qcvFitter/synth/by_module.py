import json, sys, collections, re
d = json.load(open(sys.argv[1]))
cells = d["modules"]["fdtd2d_top"]["cells"]
grp = collections.defaultdict(collections.Counter)
for name, c in cells.items():
    t = c["type"].replace("MISTRAL_", "")
    hn = c.get("attributes", {}).get("hdlname", name)
    n = hn.replace("\\", "")
    m = re.match(r"(?:u_core[ .])?g_eng\[(\d+)\]", n)
    if m or "g_eng[" in n:
        mm = re.search(r"g_eng\[(\d+)\]", n)
        g = "engine%02d" % int(mm.group(1))
    else:
        g = re.split(r"[ .\[$]", n)[0] or "?"
    grp[g][t] += 1
tot = collections.Counter()
eng = collections.Counter(); ne = 0
for g, c in grp.items():
    if g.startswith("engine"):
        eng.update(c); ne += 1
    tot.update(c)
keys = ["ALUT2","ALUT3","ALUT4","ALUT5","ALUT6","ALUT_ARITH","NOT","FF","MLAB","M10K","MUL18X18","MUL27X27"]
def row(n, c, div=1): print("%-14s" % n, " ".join("%s=%d" % (k, c[k]//div) for k in keys if c[k]))
print("engine groups:", ne)
if ne: row("avg engine", eng, ne)
row("total", tot)
halves = sum(tot["ALUT%d" % i] for i in range(2, 7)) + tot["ALUT_ARITH"] + tot["MLAB"]
print("ALUT halves (LUT + arith + MLAB): %d of 83820" % halves)
print("DSP: %d MUL18X18 + %d MUL27X27 (device: 112 blocks; a block holds two 18x18 or one 27x27)"
      % (tot["MUL18X18"], tot["MUL27X27"]))
top = int(sys.argv[2]) if len(sys.argv) > 2 else 25
rest = [(g, c) for g, c in grp.items() if not g.startswith("engine") or g == "engine00"]
for g, c in sorted(rest, key=lambda kv: -sum(kv[1].values()))[:top]:
    row(g, c)

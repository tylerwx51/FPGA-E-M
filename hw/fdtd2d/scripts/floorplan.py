"""Render the fitted placement (build/placement.tsv) as an HTML floorplan.

build/placement.tsv comes from:  quartus_cdb -t scripts/dump_placement.tcl
Usage: python3 floorplan.py ../build/placement.tsv ../docs/floorplan.html
"""
import collections
import re
import sys

CLASSES = [  # (key, label, css colour)
    ("ez", "Field RAMs: Ez, Hx, Hy", "var(--c1)"),
    ("disp", "Display buffer", "var(--c4)"),
    ("mat", "Material map + small ROMs", "var(--c5)"),
    ("hst", "H-stage logic", "var(--c3)"),
    ("est", "E-stage logic", "var(--c6)"),
    ("dly", "Stream delay lines", "var(--c2)"),
    ("core", "Control, rounding, DSP", "var(--c7)"),
    ("dbg", "Video, I²C, JTAG, misc", "var(--mut)"),
]
COLOR = {k: c for k, _, c in CLASSES}

H_STAGE = re.compile(r"^(h[3-7]_|hx8|hy8|n_d[12]|n_ezc)")
E_STAGE = re.compile(r"^(e9_|e1[0-3]_|ez14|cls14|hx_d|hy_l|n_curl|disp_data)")
DELAY = re.compile(r"^(cz|cm|ez_d|hxh|hyh1)\b")


def classify(name):
    if "ram_tdp:u_ez" in name: return "ez"
    if "ram_tdp:u_hx" in name or "ram_tdp:u_hy" in name: return "ez"
    if "ram_tdp:u_disp" in name: return "disp"
    if "rom:" in name: return "mat"
    if name.startswith("fdtd_core"):
        leaf = name.split("|")[1] if "|" in name else ""
        if DELAY.match(leaf): return "dly"
        if H_STAGE.match(leaf): return "hst"
        if E_STAGE.match(leaf): return "est"
        return "core"
    return "dbg"


def main(src, out):
    lab = collections.defaultdict(collections.Counter)   # (x,y) -> class counts
    m10k, dsp, counts = {}, {}, collections.Counter()
    for line in open(src):
        kind, loc, name = line.rstrip("\n").split("\t")
        m = re.match(r"([A-Z0-9]+)_X(\d+)_Y(\d+)", loc)
        if not m:
            continue
        site, x, y = m.group(1), int(m.group(2)), int(m.group(3))
        c = classify(name)
        if site == "M10K":
            m10k[(x, y)] = c
            counts["m10k_" + c] += 1
        elif site == "DSP":
            dsp[(x, y)] = c
        elif site in ("LABCELL", "MLABCELL", "FF"):
            lab[(x, y)][c] += 1

    m10k_cols = sorted({x for x, _ in m10k})
    dsp_cols = sorted({x for x, _ in dsp})
    XMAX, YMAX, S = 89, 81, 8          # grid extent and cell size (px)
    HX, HY = 51, 37                     # HPS occupies X >= 51, Y >= 37 (nothing placeable there)
    used_top = collections.defaultdict(int)
    for (x, y) in list(m10k) + list(dsp):
        used_top[x] = max(used_top[x], y)
    W, H = (XMAX + 1) * S, (YMAX + 1) * S

    def X(x): return x * S
    def Y(y): return (YMAX - y) * S     # chip Y grows upward

    p = []
    # HPS region: no fabric site is ever placed at X >= HX, Y >= HY
    p.append(f'<rect x="{X(HX)}" y="{Y(YMAX)}" width="{(XMAX - HX + 1) * S}" height="{(YMAX - HY + 1) * S}" '
             f'class="hps"/>')
    p.append(f'<text x="{X(HX + 12)}" y="{Y(62)}" class="hpsl">HPS</text>')
    p.append(f'<text x="{X(HX + 6)}" y="{Y(62) + 18}" class="lbl">hard ARM subsystem (no fabric)</text>')
    # column guides, up to the highest used site in each column
    for x in m10k_cols:
        top = used_top[x]
        p.append(f'<rect x="{X(x)}" y="{Y(top)}" width="{S}" height="{top * S}" class="colm"/>')
    for x in dsp_cols:
        top = used_top[x] + 1
        p.append(f'<rect x="{X(x)}" y="{Y(top)}" width="{S}" height="{top * S}" class="cold"/>')
    # LABs: colour by majority owner, opacity by how full
    for (x, y), c in lab.items():
        owner, _ = c.most_common(1)[0]
        n = sum(c.values())
        op = 0.35 + 0.65 * min(n, 40) / 40
        p.append(f'<rect x="{X(x)+1}" y="{Y(y)+1}" width="{S-2}" height="{S-2}" '
                 f'fill="{COLOR[owner]}" opacity="{op:.2f}"><title>LAB X{x} Y{y}: '
                 + ", ".join(f"{k} {v}" for k, v in c.most_common()) + '</title></rect>')
    for (x, y), c in m10k.items():
        p.append(f'<rect x="{X(x)+0.5}" y="{Y(y)+0.5}" width="{S-1}" height="{S-1}" '
                 f'fill="{COLOR[c]}"><title>M10K X{x} Y{y}: {c}</title></rect>')
    for (x, y), c in dsp.items():
        p.append(f'<rect x="{X(x)+0.5}" y="{Y(y+1)+0.5}" width="{S-1}" height="{2*S-1}" '
                 f'fill="{COLOR[c]}" stroke="var(--fg)" stroke-width="1"><title>DSP X{x} Y{y}</title></rect>')
    # axes labels for column types
    for x in m10k_cols:
        p.append(f'<text x="{X(x)+S/2}" y="{H+12}" class="ax" text-anchor="middle">M</text>')
    for x in dsp_cols:
        p.append(f'<text x="{X(x)+S/2}" y="{H+12}" class="ax" text-anchor="middle">D</text>')

    legend = "".join(f'<span><i style="background:{c}"></i>{l}</span>' for _, l, c in CLASSES)
    summary = (f"{len(m10k)} M10K blocks, {len(dsp)} DSP blocks, {len(lab)} LABs touched "
               f"(of ~4,191). M10K per class: " +
               ", ".join(f"{k[5:]} {v}" for k, v in sorted(counts.items())))

    html = f"""<!doctype html><html><head><meta charset="utf-8"><title>FDTD Floorplan</title>
<style>
:root{{--fg:var(--foreground,#1b1b1f);--mut:var(--muted-foreground,#8a8a96);--bd:var(--border,#d8d8de);
--c1:var(--chart-1,#3b82f6);--c2:var(--chart-2,#10b981);--c3:var(--chart-3,#f59e0b);--c4:var(--chart-4,#a855f7);
--c5:var(--chart-5,#ef4444);--c6:var(--chart-6,#06b6d4);--c7:var(--warning,#eab308);--c8:var(--info,#94a3b8)}}
body{{margin:0;font-family:var(--font-sans,system-ui,sans-serif);color:var(--fg)}}
svg{{width:100%;height:auto;display:block}}
.hps{{fill:none;stroke:var(--bd);stroke-dasharray:6 4}}
.hpsl{{font-size:22px;font-weight:700;fill:var(--mut)}}
.lbl{{font-size:11px;fill:var(--mut)}}
.ax{{font-size:9px;fill:var(--mut)}}
.colm{{fill:var(--mut);opacity:.10}} .cold{{fill:var(--c6);opacity:.12}}
.legend{{display:flex;flex-wrap:wrap;gap:6px 14px;font-size:12px;margin:8px 0}}
.legend i{{display:inline-block;width:10px;height:10px;border-radius:2px;margin-right:5px;vertical-align:-1px}}
p{{font-size:12px;color:var(--mut);margin:4px 0}}
</style></head><body>
<div class="legend">{legend}</div>
<svg viewBox="0 0 {W} {H + 16}" role="img" aria-label="Chip floorplan of the fitted FDTD design">
{chr(10).join(p)}
</svg>
<p>{summary}. Columns marked M are M10K, D are DSP; everything else is LABs. Faint LAB squares are lightly used. Every position is exact from the fitter; the HPS outline is where no fabric site exists.</p>
</body></html>"""
    open(out, "w").write(html)
    print("wrote", out, "|", summary)


if __name__ == "__main__":
    main(*sys.argv[1:3])

"""Render inventory.json as the G4 markdown tables (pasted into REPORT.md).

usage: python3 report.py inventory.json > table.md
"""
import collections
import json
import re
import sys


def pll(r):
    for ip in r["vendor_ip"]:
        if ip["module"] == "altera_pll":
            p = ip["params"]
            f = lambda k: p.get(k, "?").replace(".000000", "").replace(" MHz", "")
            return (f"{p.get('reference_clock_frequency', '?').replace(' MHz', '')}→"
                    f"{f('output_clock_frequency0')}/{f('output_clock_frequency1')} MHz, "
                    f"φ {p.get('phase_shift0')}/{p.get('phase_shift1')}, {p.get('number_of_clocks')} out")
    return "—"


def jtag(r):
    v = [f"vJTAG IR{ip['params'].get('sld_ir_width')} ({ip['instance']})"
         for ip in r["vendor_ip"] if ip["module"] == "sld_virtual_jtag"]
    s = [f"SP '{ip['params'].get('instance_id')}' P{ip['params'].get('probe_width')}/S{ip['params'].get('source_width')}"
         for ip in r["vendor_ip"] if ip["module"] == "altsource_probe"]
    return "; ".join(v + s) or "—"


def soc(r):
    for ip in r["vendor_ip"]:
        if ip["module"] == "soc_system":
            n = len(ip["ports_connected"])
            return f"yes: f2h_sdram0 rd + f2h_sdram1 wr (256 b), DDR3 mem, {n} ports"
    return "—"


def cnt(c):
    if not c:
        return "FAILED"
    return (f"{c['LUT']:,} / {c['ARITH']:,} / {c['FF']:,} / {c['MLAB']:,} / {c['M10K']} / "
            f"{c['MUL18X18']} / {c['MUL27X27']}")


def halves(c):
    return f"{c['ALUT_halves']:,} ({c['halves_pct']}%)" if c else "—"


def rams(r):
    out = []
    by = collections.Counter()
    for b in r.get("ram_blocks", []):
        key = re.sub(r"^u_core\.g_eng\[\*\]\.u_eng\.", "eng.", b["path"]).replace(".mem", "")
        key = re.sub(r"^u_core\.", "", key)
        out.append(f"{key} {b['kind']}×{b['blocks']}{' init' if b['init'] else ''}")
    return "; ".join(out)


def dsp(r):
    out = []
    for d in r.get("dsp", []):
        key = re.sub(r"^u_core\.g_eng\[\*\]\.u_eng\.", "eng.", d["path"])
        out.append(f"{d['count']}×{d['kind'].replace('MUL', '')} {key} "
                   f"({'/'.join(d['operand_bits'][:2])}{'…' if len(d['operand_bits']) > 2 else ''}, "
                   f"in-reg {d['inputs_registered']}, out→FF {d['output_to_ff_only']})")
    return "; ".join(out)


def pins(r):
    q = r["qsf"]
    std = ", ".join(f"{k} ×{v}" for k, v in q["io_standard_assignments"].items())
    hps = f" + {q['hps_ddr_pins']} HPS DDR3 (no PIN_ location; hard HPS pins)" if q["hps_ddr_pins"] else ""
    return f"{q['pins']} located{hps}; IO_STANDARD: {std}"


def checks(r):
    c = r["checks"]
    t = c["make_test"] or "?"
    parts = [f"`make test`: {t}"]
    if c.get("make_test_live"):
        parts.append(f"`test-live`: {c['make_test_live']}")
    pw = [ip["params"].get("probe_width") for ip in r["vendor_ip"] if ip["module"] == "altsource_probe"]
    parts.append(f"`make status`: quartus_stp reads SP 'STAT' ({'/'.join(pw)} b)")
    parts.append("live view: " + ("snap vJTAG" if c["live_view_snap"] else "no"))
    parts.append("compare.py: " + ("yes" if c["compare_py"] else "no"))
    parts.append("server: " + ("yes" if c["fdtd2d_server"] else "no"))
    return "; ".join(parts)


def main():
    rs = json.load(open(sys.argv[1]))
    print("| commit | RTL (top fdtd2d_top) | make gen | PLL | JTAG IP | HPS | Yosys fixed: LUT / arith / FF / MLAB / M10K / 18x18 / 27x27 | halves fixed | halves baseline | pins | checks | soc_system tracked |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for r in rs:
        fx = r["synth_fixed"].get("counts")
        bl = r["synth_baseline"].get("counts")
        rtl = ", ".join(f.split("/")[-1].replace(".sv", "") for f in r["rtl"] if not f.endswith("fdtd2d_top.sv"))
        gen = "ok" if r["make_gen_rc"] == "0" else f"rc {r['make_gen_rc']}"
        st = r["soc_system"]
        trk = "n/a" if not soc(r).startswith("yes") else ("tracked" if st["tracked"] else
                                                          "no (gitignored; from " + str(st["generator"]) + ")")
        print(f"| {r['sha']} | {rtl} | {gen} | {pll(r)} | {jtag(r)} | {soc(r)} | {cnt(fx)} | {halves(fx)} | "
              f"{halves(bl)} | {pins(r)} | {checks(r)} | {trk} |")
    print()
    print("| commit | RAM blocks after mapping (fixed flow; path kind×cells) | DSP (fixed flow) |")
    print("|---|---|---|")
    for r in rs:
        print(f"| {r['sha']} | {rams(r)} | {dsp(r)} |")


if __name__ == "__main__":
    main()

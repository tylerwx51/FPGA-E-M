#!/usr/bin/env python3
"""bitsim: turn a design under test into `dut.v` for the pin-level harness.

    prep.py unfit <prefix> <work> [<fields map>]
                                      files `qcvfitter unfit` wrote (<prefix>.json .pack .place .route);
                                      the map (m10k_fields.py) names the M10K blocks that hold the fields
    prep.py rtl <commit.json> <work>  the commit's RTL top, elaborated by Yosys (yosys-slang), hub inserted
    prep.py netlist <netlist.json> <work>   a Yosys netlist of the board top (open flow, after synthesis)

Writes <work>/dut.v (module `dut`, the board top's pins), <work>/stubs.v
(empty modules for opaque blocks), <work>/models.txt (the simulation models
the netlist needs) and <work>/prep.txt (what was done to the netlist).

Decoded netlists (docs/bitsim.md section 3): pads whose `.pack` keys change
what the pin does are retyped to the cells of models/bs_pads.v, with the
clock of an I/O register taken from the `.route` (the net on the pad's
CLKOUT.0 pin line). Every other pad key must be one that does not change the
logic, or prep refuses the netlist. Opaque blocks (QCV_OPAQUE_*) become
modules that drive nothing; prep refuses one whose output port feeds logic
and is not also driven by a decoded cell.
"""
import json
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
QCV = os.path.dirname(HERE)
ROOT = os.path.dirname(os.path.dirname(QCV))

# Pad keys (`.pack` x.* roles of a GPIO pad block) that do not change the pad's
# logic: electrical options, and the I/O register's companions.
BENIGN_PAD_KEYS = {
    "x.io.USE_WEAK_PULLUP", "x.io.DRIVE_STRENGTH", "x.io.IOCSR_STD",
    "x.dqs.RB_T9_SEL_EREG_CFF_DELAY", "x.dqs.OEREG_HR_CLK_EN", "x.dqs.RBOE_LVL_FR_CLK_EN",
    "x.inv.OEIN.0", "x.inv.OEIN.1",
}


def read_pack_pads(path):
    """GPIO pad blocks: {block name: (pad cell, {key: value})}."""
    pads = {}
    for line in open(path):
        f = line.split()
        if len(f) < 3 or f[0] != "block" or f[2] != "GPIO":
            continue
        roles = dict(r.split("=", 1) for r in f[3:] if "=" in r)
        if "pad" in roles:
            pads[f[1]] = (roles.pop("pad"), roles)
    return pads


def read_place(path):
    site = {}
    for line in open(path):
        f = line.split()
        if len(f) >= 3 and f[0] == "obj":
            site[f[1]] = f[2]
    return site


def read_route_clkout(path):
    """GPIO site 'GPIO.x.y.z' -> name of the net on its CLKOUT.0 pin line."""
    out, net = {}, None
    pat = re.compile(r"pin (GPIO\.\d+\.\d+\.\d+):CLKOUT\.0$")
    for line in open(path):
        if line.startswith("net "):
            net = line[4:].strip()
            continue
        m = pat.match(line.strip())
        if m:
            out[m.group(1)] = net
    return out


def verilog_id(name):
    return name if re.fullmatch(r"[A-Za-z_][A-Za-z0-9_$]*", name) else "\\" + name + " "


def write_stubs(mod, path):
    """Empty modules for the opaque cells: ports as used, outputs undriven."""
    ports = {}
    for c in mod["cells"].values():
        t = c["type"]
        if not t.startswith("QCV_OPAQUE_"):
            continue
        p = ports.setdefault(t, {})
        for name, bits in c["connections"].items():
            d = c.get("port_directions", {}).get(name, "input")
            w = max(len(bits), p.get(name, (d, 0))[1])
            p[name] = (d, w)
    with open(path, "w") as f:
        f.write("// bitsim: opaque blocks of the decoded netlist (prep.py). They drive nothing.\n")
        for t, p in sorted(ports.items()):
            decl = ", ".join(f"{d} [{w - 1}:0] {verilog_id(n)}" for n, (d, w) in sorted(p.items()))
            f.write(f"module {t}({decl});\nendmodule\n")
    return ports


def check_opaque_outputs(mod):
    """Every bit an opaque output port carries must also be driven by a decoded cell
    or not be read: the stubs drive nothing."""
    driven, read, opaque_out = set(), set(), {}
    for n, c in mod["cells"].items():
        dirs = c.get("port_directions", {})
        for p, bits in c["connections"].items():
            for b in bits:
                if not isinstance(b, int):
                    continue
                if dirs.get(p) == "output":
                    if c["type"].startswith("QCV_OPAQUE_"):
                        opaque_out.setdefault(b, f"{n}.{p}")
                    else:
                        driven.add(b)
                elif not (c["type"] == "altera_pll" and p == "fbclk"):   # feedback: not modelled
                    read.add(b)
    for p in mod["ports"].values():
        for b in p["bits"]:
            if isinstance(b, int):
                (driven if p["direction"] == "input" else read).add(b)
    return sorted(v for b, v in opaque_out.items() if b in read and b not in driven)


def write_dump_unfit(work, mod, fields_map, log):
    """bs_dump for a decoded netlist: the contents of the M10K blocks that hold
    the fields (fields map, m10k_fields.py), one file per block (m10k/<cell>.hex,
    one word per line, word 0 first) on the dump edge; run.py assembles
    build/sim_<field>.hex from them."""
    path = os.path.join(work, "bs_dump.sv")
    if not fields_map:
        return os.path.join(HERE, "models", "bs_dump_none.sv")
    fm = json.load(open(fields_map))
    lines = ["// bitsim (prep.py unfit): the M10K blocks that hold the fields, dumped on bs_top.dump",
             "module bs_dump;", "    integer fd, w;", "    always @(posedge bs_top.dump) begin"]
    n = 0
    for cell in sorted(fm["cells"]):
        c = mod["cells"].get(cell)
        if c is None:
            sys.exit(f"prep: fields map names {cell}, which the decoded netlist does not have")
        p = c.get("parameters", {})
        if c["type"] == "MISTRAL_M10K":
            ab, db = int(p["CFG_ABITS"], 2), int(p["CFG_DBITS"], 2)
        elif c["type"] == "QCV_M10K":
            db = int(p["DBITS"], 2) if set(p["DBITS"]) <= {"0", "1"} else int(p["DBITS"])
            ab = {40: 8, 20: 9, 10: 10, 5: 11, 2: 12}[db]
        else:
            sys.exit(f"prep: {cell} is a {c['type']}, not an M10K")
        ref = "bs_top.u_dut." + verilog_id(cell) + ".mem"
        lines += [f'        fd = $fopen("m10k/{cell}.hex", "w");',
                  f"        for (w = 0; w < {1 << ab}; w = w + 1) $fwrite(fd, \"%h\\n\", {ref}[w*{db} +: {db}]);",
                  "        $fclose(fd);"]
        n += 1
    lines += ["    end", "endmodule", ""]
    open(path, "w").write("\n".join(lines))
    log.append(f"bs_dump: {n} M10K blocks of the fields")
    return path


def write_dump_rtl(work, cfg):
    """bs_dump for the RTL control: the field memories as hw/fdtd2d/sim/sim_top.sv dumps them."""
    f = cfg.get("fields")
    if not f:
        return os.path.join(HERE, "models", "bs_dump_none.sv")
    path = os.path.join(work, "bs_dump.sv")
    lines = ["// bitsim (prep.py rtl): the RTL's field memories, dumped on bs_top.dump", "module bs_dump;",
             "    always @(posedge bs_top.dump) begin"]
    for name in ("ez", "hx", "hy"):
        lines.append(f'        $writememh("build/sim_{name}.hex", bs_top.u_dut.u.{f[name]}.mem);')
    lines += ["    end", "endmodule", ""]
    open(path, "w").write("\n".join(lines))
    return path


def prep_unfit(prefix, work, fields_map=None):
    log = []
    nl = json.load(open(prefix + ".json"))
    (top,) = [n for n, m in nl["modules"].items()]
    mod = nl["modules"][top]
    pads = read_pack_pads(prefix + ".pack")
    site = read_place(prefix + ".place")
    clkout = read_route_clkout(prefix + ".route")
    net_bits = {n: v["bits"] for n, v in mod["netnames"].items()}
    errors = []
    for blk, (cell, keys) in sorted(pads.items()):
        c = mod["cells"].get(cell)
        if c is None:
            errors.append(f"pad block {blk}: cell {cell} not in the netlist")
            continue
        keys = dict(keys)
        oreg = keys.pop("x.dqs.OUTREG_OUTPUT_SEL", None)
        keys.pop("x.complex", None)
        od = keys.pop("x.io.USE_OPEN_DRAIN", None)
        inv = keys.pop("x.inv.DATAOUT.0", None)
        bad = [k for k in keys if k not in BENIGN_PAD_KEYS]
        if bad:
            errors.append(f"pad {cell}: keys with unknown effect: {' '.join(bad)}")
        pm = os.environ.get("BITSIM_PREP_MUTATE", "")      # mutate.py: pad semantics flipped
        if pm == "no_oreg":
            oreg = None
        if pm == "od_inv0" and inv == "1":
            inv = "0"
        if oreg is not None:
            if oreg != "SEL_SDR" or c["type"] != "MISTRAL_OB" or od or inv:
                errors.append(f"pad {cell}: output register {oreg} on a {c['type']} (od={od} inv={inv}) not modelled")
                continue
            net = clkout.get(site.get(blk, ""))
            if net is None or net not in net_bits:
                errors.append(f"pad {cell}: output register without a clock on CLKOUT.0")
                continue
            c["type"] = "BS_OB_OREG"
            c["connections"]["CLK"] = net_bits[net][:1]
            c.setdefault("port_directions", {})["CLK"] = "input"
            log.append(f"pad {cell}: output register in the I/O cell, clock {net}")
        elif od is not None:
            if od != "1" or c["type"] != "MISTRAL_IO":
                errors.append(f"pad {cell}: open drain {od} on a {c['type']} not modelled")
                continue
            c["type"] = "BS_IO_OD"
            c.setdefault("parameters", {})["INV"] = "1" if inv == "1" else "0"
            log.append(f"pad {cell}: open drain, DATAOUT inverter {inv or 0}")
        elif inv is not None and inv != "0":
            errors.append(f"pad {cell}: DATAOUT inverter without open drain not modelled")
    undriven = check_opaque_outputs(mod)
    if undriven:
        errors.append(f"{len(undriven)} opaque block outputs feed logic, e.g. {', '.join(undriven[:5])}")
    if errors:
        for e in errors:
            print("prep: " + e, file=sys.stderr)
        sys.exit(1)
    # Output bits unfit leaves as "x" (unused lanes of a port) get a net of
    # their own: Verilator refuses an output tied to a constant.
    nxt = 1 + max(b for n in mod["netnames"].values() for b in n["bits"] if isinstance(b, int))
    nfree = 0
    for c in mod["cells"].values():
        dirs = c.get("port_directions", {})
        for p, bits in c["connections"].items():
            if dirs.get(p) == "output" and any(not isinstance(b, int) for b in bits):
                for i, b in enumerate(bits):
                    if not isinstance(b, int):
                        bits[i] = nxt
                        nxt += 1
                        nfree += 1
    log.append(f"{nfree} unused output bits given nets")
    mod.setdefault("attributes", {})
    with open(os.path.join(work, "dut.json"), "w") as f:
        json.dump(nl, f)
    ports = write_stubs(mod, os.path.join(work, "stubs.v"))
    log.append("opaque stubs: " + " ".join(sorted(ports)))
    subprocess.run(["yosys", "-q", "-p",
                    f"read_json {work}/dut.json; rename {top} dut; write_verilog -noattr {work}/dut.v"],
                   check=True, stdout=subprocess.DEVNULL)
    os.remove(os.path.join(work, "dut.json"))
    types = sorted({c["type"] for c in mod["cells"].values()})
    # Cell models: Yosys's (intel_alm/common), its M10K with G1's write-enable
    # fix (synth/mem_sim_vl.v, without that file's MLAB), qcvFitter's M10K and
    # MLAB (with INIT) models, the pad cells above.
    share = os.path.join(os.path.dirname(os.path.dirname(shutil.which("yosys"))), "share", "yosys", "intel_alm", "common")
    m10k = re.search(r"^module MISTRAL_M10K.*?^endmodule\n", open(os.path.join(QCV, "synth", "mem_sim_vl.v")).read(),
                     re.S | re.M).group(0)
    open(os.path.join(work, "m10k_vl.v"), "w").write("// MISTRAL_M10K of synth/mem_sim_vl.v\n" + m10k)
    hps = any(c["type"] == "soc_system" for c in mod["cells"].values())
    srcs = (["+define+BS_HPS", "+define+BS_SOC=u_dut.u_soc"] if hps else []) + \
        [os.path.join(work, "dut.v"), os.path.join(work, "stubs.v"), os.path.join(HERE, "models", "bs_pads.v"),
         os.path.join(HERE, "models", "bs_hub_none.sv"), write_dump_unfit(work, mod, fields_map, log)]
    srcs += [os.path.join(share, f) for f in ("alm_sim.v", "dff_sim.v", "misc_sim.v", "dsp_sim.v")]
    srcs += [os.path.join(work, "m10k_vl.v"), os.path.join(QCV, "src", "blocks", "m10k", "qcv_m10k_sim.v"),
             os.path.join(QCV, "src", "blocks", "mlab", "qcv_mlab_sim.v")]
    with open(os.path.join(work, "sources.f"), "w") as f:
        f.write("\n".join(srcs) + "\n")
    finish(work, types, log)


SLANG = os.environ.get("SLANG", "/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so")


def prep_rtl(cfg_path, work, proj, gen):
    """The commit's RTL top, compiled by Verilator from its sources (as the
    project's own `make test` does), with the vendor IP branches enabled:
    altera_pll, soc_system and the JTAG nodes are the harness's models and
    qcvFitter's JTAG library (ip/jtag). The SLD hub that Quartus, or
    qcvFitter's synthesis flow, would add is generated by synth/sld_hub_gen.py
    from the node table Yosys reads from the same sources (only up to the
    node table: no synthesis), instantiated in the harness (bs_hub) and wired
    to the nodes by hierarchical references; the nodes' placeholders
    (qcv_sld_node) are models/bs_sld_node.sv. So the control has the decoded
    netlist's boundary: PLL, soc_system and the hard JTAG block."""
    cfg = json.load(open(cfg_path))
    src = os.path.join(work, "rtlsrc")
    os.makedirs(src, exist_ok=True)
    gdir = os.path.join(src, "gen")
    if os.path.islink(gdir) or os.path.exists(gdir):
        os.remove(gdir)
    os.symlink(gen, gdir)
    files, slang_files = [], []
    for f in cfg["rtl"]:
        p = os.path.join(gen, f[4:]) if f.startswith("gen/") else os.path.join(proj, f)
        txt = open(p).read()
        q = p
        if f in cfg.get("vendor_guard_files", []):
            # The board top leaves the vendor IP out under `ifndef VERILATOR: a
            # copy with that guard never true, so the IP is in (the sources stay
            # as they are).
            q = os.path.join(src, os.path.basename(f))
            open(q, "w").write(txt.replace("`ifndef VERILATOR", "`ifndef QCV_BITSIM_NEVER_DEFINED"))
        files.append(q)
        if f in cfg.get("hex_guard_files", []):
            # For Yosys: ROMs with their .hex contents, as synth/run.sh reads them.
            r = os.path.join(src, "slang_" + os.path.basename(f))
            open(r, "w").write(txt.replace("`ifdef VERILATOR", "`ifdef QCV_HEXROM"))
            slang_files.append(r)
        else:
            slang_files.append(p)
    jt = os.path.join(QCV, "ip", "jtag")
    syn = os.path.join(QCV, "synth")
    lib = [os.path.join(jt, "sld_virtual_jtag.v"), os.path.join(jt, "altsource_probe.v")]
    stubs = [os.path.join(syn, "vendor_bb.sv"), os.path.join(jt, "qcv_sld_node.v"), os.path.join(jt, "cyclonev_jtag.v")]
    bb = "--blackboxed-module soc_system --blackboxed-module altera_pll --blackboxed-module qcv_sld_node " \
         "--blackboxed-module cyclonev_jtag"
    top = cfg["top"]
    rtl = " ".join(slang_files + lib)
    ys = f"""read_slang -DQCV_HEXROM --top {top} {bb} {' '.join(stubs)} {rtl}
read_verilog -sv -lib {' '.join(stubs)}
hierarchy -top {top}
select {top}/x:*
write_json -selected {work}/top_ports.json
select -clear
proc
flatten
select t:qcv_sld_node t:$scopeinfo
write_json -selected {work}/qcv_sld_nodes.json
select -clear
!python3 {syn}/sld_hub_gen.py {work}/qcv_sld_nodes.json {top} {work}/qcv_sld_hub --src {rtl}
"""
    open(os.path.join(work, "rtl.ys"), "w").write(ys)
    r = subprocess.run(["yosys", "-m", SLANG, "-q", "-l", os.path.join(work, "rtl_yosys.log"), "-s",
                        os.path.join(work, "rtl.ys")], cwd=src)
    if r.returncode:
        sys.exit("prep: yosys failed (rtl_yosys.log)")
    # dut: the board top under the harness's module name.
    ports = json.load(open(os.path.join(work, "top_ports.json")))["modules"][top]["ports"]
    decl = []
    for n, p in ports.items():
        d = {"input": "input", "output": "output", "inout": "inout"}[p["direction"]]
        w = len(p["bits"])
        decl.append(f"    {d} wire {'[%d:0] ' % (w - 1) if w > 1 else ''}{n}")
    with open(os.path.join(work, "dut_rtl.sv"), "w") as f:
        f.write(f"// bitsim (prep.py rtl): {top} as the harness's dut\nmodule dut (\n" + ",\n".join(decl) +
                f"\n);\n    {top} u (.*);\nendmodule\n")
    # bs_hub: the generated hub, wired to the nodes.
    nodes = []
    for line in open(os.path.join(work, "qcv_sld_hub.txt")):
        m = re.match(r"address (\d+) instance (\d+) info (\S+) type (\d+) ir (\d+) cell (\S+)", line)
        if m:
            nodes.append((int(m.group(1)), int(m.group(5)), m.group(6)))
    nodes.sort()
    path = lambda cell: "$root.bs_top.u_dut.u." + ".".join(cell.split("."))
    conn, assigns, wires = [], [], ["    wire tck, tms, tdi, usr1, clr;", "    wire [15:0] st;"]
    for addr, irw, cell in nodes:
        pre = "" if addr == 1 else f"n{addr - 1}_"
        wires.append(f"    wire e{addr};\n    wire [{irw - 1}:0] ir{addr};")
        conn.append(f".{pre}ena(e{addr}), .{pre}ir_in(ir{addr}), .{pre}tdo({path(cell)}.tdo), "
                    f".{pre}ir_out({path(cell)}.ir_out)")
        for s in ("tck", "tms", "tdi", "usr1", "clr", "st"):
            assigns.append(f"    assign {path(cell)}.h_{s} = {s};")
        assigns.append(f"    assign {path(cell)}.h_ena = e{addr};")
        assigns.append(f"    assign {path(cell)}.h_ir_in = ir{addr};")
    with open(os.path.join(work, "bs_hub.sv"), "w") as f:
        f.write("// bitsim (prep.py rtl): the SLD hub (synth/sld_hub_gen.py) wired to the RTL's JTAG nodes\n"
                "module bs_hub;\n" + "\n".join(wires) + "\n    qcv_sld_hub_top u_hub (.tck(tck), .tms(tms), "
                ".tdi(tdi), .usr1(usr1), .clr(clr), .st(st),\n        " + ",\n        ".join(conn) +
                ");\n" + "\n".join(assigns) + "\nendmodule\n")
    srcs = ["+define+BS_HPS", "+define+BS_SOC=u_dut.u.u_soc"] if cfg.get("hps", True) else []
    srcs += [q for f, q in zip(cfg["rtl"], files) if f != "gen/fdtd_pkg.sv"]   # the harness reads fdtd_pkg
    srcs.append(write_dump_rtl(work, cfg))
    srcs += lib + [os.path.join(jt, "qcv_sld_hub.v"), os.path.join(work, "qcv_sld_hub.v"),
                          os.path.join(HERE, "models", "bs_sld_node.sv"), os.path.join(work, "bs_hub.sv"),
                          os.path.join(work, "dut_rtl.sv")]
    with open(os.path.join(work, "sources.f"), "w") as f:
        f.write("\n".join(srcs) + "\n")
    finish(work, [], [f"RTL of {cfg['commit']}: {len(files)} files, hub of {len(nodes)} nodes "
                      f"({', '.join(c for _, _, c in nodes)})"])


def finish(work, types, log):
    with open(os.path.join(work, "prep.txt"), "w") as f:
        f.write("\n".join(log) + "\n")
    with open(os.path.join(work, "celltypes.txt"), "w") as f:
        f.write("\n".join(types) + "\n")
    for l in log:
        print("prep: " + l)


def main():
    if len(sys.argv) < 4 or sys.argv[1] not in ("unfit", "rtl", "netlist"):
        print(__doc__, file=sys.stderr)
        sys.exit(2)
    mode, src, work = sys.argv[1:4]
    os.makedirs(work, exist_ok=True)
    work = os.path.abspath(work)
    if mode == "unfit":
        prep_unfit(src, work, sys.argv[4] if len(sys.argv) > 4 else None)
    elif mode == "rtl":
        proj, gen = (os.path.abspath(p) for p in sys.argv[4:6])
        prep_rtl(src, work, proj, gen)
    else:
        raise SystemExit("not yet")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""SLD hub generation for the qcvFitter synthesis flow (B5, docs/jtag.md).

Quartus adds an SLD hub to every design with virtual JTAG or source/probe
nodes and connects it to the hard JTAG block; this is the open flow's step
for that. Input: the design flattened by Yosys, with the library's
qcv_sld_node placeholders (ip/jtag) still in it, written by
`write_json -selected` of `t:qcv_sld_node t:$scopeinfo`. Output:

  <out>.v    module qcv_sld_hub_top: the hub (qcv_sld_hub) with its node
             table and the hard JTAG cell (cyclonev_jtag)
  <out>.ys   Yosys commands that turn the first placeholder into the hub,
             delete the others and connect their nets to it
  <out>.txt  the node table (address, instance, node info, IR width, cell)

    sld_hub_gen.py <nodes.json> <top> <out-prefix> [--hash HEX80 | --hash-jdi file.jdi] [--src files...]

Instance indexes: a node with sld_auto_instance_index "YES" gets the lowest
index not yet taken among nodes of its type (manufacturer, type, version), in
elaboration order (depth first, instances in source order); other nodes keep
theirs. Hub addresses 1..N go in the same order. read_slang inlines the
library modules, so the source position of an instance is not in the
netlist; it is found in the design sources given with --src (the first
`<instance name> (` or `<instance name> [..] (` after a module or parameter
list), per level of the instance path. Both match Quartus on
hw/fdtd2d (u_vjtag 0, u_snap_vjtag 1, u_status 0 at addresses 1, 2, 3; the
fit's .jdi), the only reference with more than one node.
"""
import json
import os
import re
import sys

PH = "qcv_sld_node"


def bits_to_int(v):
    if isinstance(v, int):
        return v
    if re.fullmatch(r"[01xz]+", v):
        return int(v.replace("x", "0").replace("z", "0"), 2)
    return int(v)


def src_key(src):
    # "file:line.col-line.col" (several, '|' separated) -> (file, line, col)
    s = (src or "").split("|")[0]
    m = re.match(r"(.*):(\d+)\.(\d+)", s)
    return (m.group(1), int(m.group(2)), int(m.group(3))) if m else ("", 0, 0)


def main():
    nodes_json, top, out = sys.argv[1], sys.argv[2], sys.argv[3]
    hash80 = 0
    if "--hash" in sys.argv:
        hash80 = int(sys.argv[sys.argv.index("--hash") + 1], 16)
    if "--hash-jdi" in sys.argv:
        txt = open(sys.argv[sys.argv.index("--hash-jdi") + 1]).read()
        hash80 = int(re.search(r'md5_digest_80b="([0-9a-fA-F]+)"', txt).group(1), 16)
    srcs = []
    if "--src" in sys.argv:
        srcs = [a for a in sys.argv[sys.argv.index("--src") + 1:] if not a.startswith("--")]
    texts = []
    for i, f in enumerate(srcs):
        try:
            texts.append((i, open(f, errors="replace").read()))
        except OSError:
            pass

    def inst_pos(name):
        base = re.sub(r"\[.*?\]", "", name)
        for i, t in texts:
            m = re.search(r"[)\w]\s+" + re.escape(base) + r"\s*(\[[^\]]*\]\s*)?\(", t)
            if m:
                return (i, t.count("\n", 0, m.start()) + 1, m.start())
        return (len(texts), 0, 0)

    mods = json.load(open(nodes_json))["modules"]
    cells = mods[top]["cells"] if top in mods else {}
    scope = {n: c for n, c in cells.items() if c["type"] == "$scopeinfo"}
    nodes = []
    for name, c in cells.items():
        if c["type"] != PH:
            continue
        if not name.endswith(PH):
            sys.exit(f"sld_hub_gen: unexpected placeholder name {name}")
        prefix = name[: -len(PH)]
        parts = prefix.rstrip(".").split(".") if prefix else []
        key = []
        for i in range(1, len(parts) + 1):
            sc = scope.get(".".join(parts[:i]))
            key.append(src_key(sc["attributes"].get("cell_src")) if sc else inst_pos(parts[i - 1]))
        p = c["parameters"]
        info = bits_to_int(p["NODE_INFO"])
        nodes.append({"cell": name, "prefix": prefix, "key": key, "info": info,
                      "irw": bits_to_int(p["IR_WIDTH"]), "auto": bits_to_int(p.get("AUTO_INDEX", "0")) != 0})
    nodes.sort(key=lambda n: (n["key"], n["cell"]))

    # Instance indexes per node type.
    taken = {}
    for n in nodes:
        if not n["auto"]:
            taken.setdefault(n["info"] & ~0xFF, set()).add(n["info"] & 0xFF)
    for n in nodes:
        if n["auto"]:
            t = n["info"] & ~0xFF
            used = taken.setdefault(t, set())
            i = 0
            while i in used:
                i += 1
            used.add(i)
            n["info"] = t | i

    N = len(nodes)
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    with open(out + ".txt", "w") as f:
        for a, n in enumerate(nodes, 1):
            f.write(f"address {a} instance {n['info'] & 0xFF} info 0x{n['info']:08X} "
                    f"type {(n['info'] >> 19) & 0xFF} ir {n['irw']} cell {n['cell']}\n")
    if N == 0:
        open(out + ".v", "w").write("// no SLD nodes: no hub\n")
        open(out + ".ys", "w").write("# no SLD nodes: no hub\n")
        return

    AW = max(1, N.bit_length())                    # clog2(N + 1)
    IRF = max([AW + 3] + [n["irw"] for n in nodes])
    IRT = sum(n["irw"] for n in nodes)
    irw_vec = 0
    info_vec = 0
    for k, n in enumerate(nodes):
        irw_vec |= n["irw"] << (8 * k)
        info_vec |= n["info"] << (32 * k)

    w0 = nodes[0]["irw"]
    ports = [f"output tck, output tms, output tdi, output usr1, output clr, output ena",
             f"output [{w0 - 1}:0] ir_in", "output [15:0] st", "input tdo", f"input [{w0 - 1}:0] ir_out"]
    for k in range(1, N):
        w = nodes[k]["irw"]
        ports += [f"output n{k}_ena", f"output [{w - 1}:0] n{k}_ir_in", f"input n{k}_tdo", f"input [{w - 1}:0] n{k}_ir_out"]
    ena = " , ".join([f"n{k}_ena" for k in range(N - 1, 0, -1)] + ["ena"])
    irin = " , ".join([f"n{k}_ir_in" for k in range(N - 1, 0, -1)] + ["ir_in"])
    ntdo = " , ".join([f"n{k}_tdo" for k in range(N - 1, 0, -1)] + ["tdo"])
    irout = " , ".join([f"n{k}_ir_out" for k in range(N - 1, 0, -1)] + ["ir_out"])
    with open(out + ".v", "w") as f:
        f.write(f"""// Generated by tools/qcvFitter/synth/sld_hub_gen.py: SLD hub of {top}, {N} node(s).
// Node table: {os.path.basename(out)}.txt
module qcv_sld_hub_top #(
    parameter [31:0] NODE_INFO = 0,     // the placeholder's parameters, unused here
    parameter integer IR_WIDTH = 1,
    parameter integer AUTO_INDEX = 0
) (
    {(',' + chr(10) + '    ').join(ports)}
);
    wire hub_tdo;
    (* keep *) cyclonev_jtag u_jtag (.tdoutap(hub_tdo), .tckutap(tck), .tmsutap(tms), .tdiutap(tdi),
        .shiftuser(), .clkdruser(), .updateuser(), .runidleuser(), .usr1user());
    qcv_sld_hub #(
        .N({N}), .AW({AW}), .IRF({IRF}), .IRT({IRT}),
        .NODE_IRW({8 * N}'h{irw_vec:0{2 * N}X}),
        .NODE_INFO({32 * N}'h{info_vec:0{8 * N}X}),
        .HASH(80'h{hash80:020X})
    ) u_hub (
        .tck(tck), .tms(tms), .tdi(tdi), .tdo(hub_tdo),
        .st(st), .usr1(usr1), .clr(clr),
        .ena({{{ena}}}), .ir_in({{{irin}}}),
        .node_tdo({{{ntdo}}}), .ir_out({{{irout}}})
    );
endmodule
""")

    def w(prefix, name):
        return "\\" + prefix + "qcv_sld_" + name

    p0 = nodes[0]["prefix"]
    ys = [f"# Generated by sld_hub_gen.py: hub for {N} SLD node(s)", f"cd {top}"]
    for k in range(1, N):
        pk = nodes[k]["prefix"]
        ys.append(f"delete \\{nodes[k]['cell']}")
        for s in ("tck", "tms", "tdi", "usr1", "clr", "st"):
            ys.append(f"connect -set {w(pk, s)} {w(p0, s)}")
    ys.append(f"chtype -set qcv_sld_hub_top \\{nodes[0]['cell']}")
    for k in range(1, N):
        pk = nodes[k]["prefix"]
        for port, s in (("ena", "ena"), ("ir_in", "ir_in"), ("tdo", "tdo"), ("ir_out", "ir_out")):
            ys.append(f"connect -port \\{nodes[0]['cell']} n{k}_{port} {w(pk, s)}")
    ys.append("cd ..")
    open(out + ".ys", "w").write("\n".join(ys) + "\n")
    print(f"sld_hub_gen: {N} node(s), hub IR field {IRF}, address bits {AW}", file=sys.stderr)


if __name__ == "__main__":
    main()

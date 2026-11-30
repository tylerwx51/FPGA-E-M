"""Helpers for simcheck.sh (netlist simulation of any fdtd2d commit).

  simprep.py insts <sim_top.sv>
      One line per module instance in the testbench top:
      "<module> <instance> [-G name=value ...]" (parameter overrides as
      yosys-slang -G arguments), then "mem <inst> <sub>" for every
      hierarchical memory dump `<inst>.<sub>.mem` the testbench makes.
  simprep.py packages <out.sv> <rtl.sv>...
      Copies every package ... endpackage block of the RTL files into one file,
      so the testbench can import host_pkg without the RTL modules beside it.
  simprep.py patch <netlist.v> <module> [-p name ...] [-s inst ...]
      Edits a write_verilog netlist of <module>:
        -p name  declares `parameter name = 0;`, so the testbench's override
                 of that (unused) parameter still elaborates;
        -s inst  adds a simulation-only shadow `inst.mem` (QCV_SHADOW_TDP)
                 written from the RAM instance's port wires `inst.addr_a`,
                 `inst.we_a`, `inst.wd_a` (and _b) that simcheck.sh kept
                 with (* keep *). The netlist's own M10Ks do all the reads;
                 the shadow only records what the netlist writes, so the
                 testbench's $writememh of `u_core.<inst>.mem` dumps it.
"""
import re
import sys


def strip_comments(s):
    s = re.sub(r"/\*.*?\*/", "", s, flags=re.S)
    return re.sub(r"//[^\n]*", "", s)


def insts(path):
    s = strip_comments(open(path).read())
    body = s[s.index(");", s.index("module")) :]
    kw = {"module", "input", "output", "inout", "logic", "wire", "reg", "assign", "always", "always_ff",
          "always_comb", "if", "else", "for", "begin", "end", "import", "localparam", "parameter", "initial"}
    for m in re.finditer(r"\b([A-Za-z_]\w*)\s*(#\s*\((?:[^()]|\((?:[^()]|\([^()]*\))*\))*\))?\s*([A-Za-z_]\w*)\s*\(\s*\.", body):
        mod, params, inst = m.group(1), m.group(2), m.group(3)
        if mod in kw:
            continue
        g = []
        if params:
            inner = params[params.index("(") + 1 : params.rindex(")")]
            for pm in re.finditer(r"\.(\w+)\s*\(((?:[^()]|\([^()]*\))*)\)", inner):
                g.append("-G %s=%s" % (pm.group(1), re.sub(r"\s+", "", pm.group(2))))
        print(mod, inst, *g)
    for m in sorted(set(re.findall(r"\b(u_\w+)\.(u_\w+)\.mem\b", s))):
        print("mem", *m)


def packages(out, files):
    with open(out, "w") as f:
        for p in files:
            for blk in re.findall(r"^\s*package\b.*?^\s*endpackage\b[^\n]*", open(p).read(), flags=re.S | re.M):
                f.write("// from %s\n%s\n" % (p, blk))


SHADOW = """
// Simulation-only (simcheck.sh): records what the netlist writes into a RAM
// whose contents the testbench dumps by hierarchical name.
module QCV_SHADOW_TDP #(parameter integer W = 8, parameter integer AW = 4) (
    input clk, input [AW-1:0] addr_a, input we_a, input [W-1:0] wd_a,
    input [AW-1:0] addr_b, input we_b, input [W-1:0] wd_b);
    reg [W-1:0] mem [0:(1<<AW)-1];
    always @(posedge clk) begin
        if (we_a) mem[addr_a] <= wd_a;
        if (we_b) mem[addr_b] <= wd_b;
    end
endmodule
"""


def patch(path, module, params, shadows):
    s = open(path).read()
    m = re.search(r"^module \\?%s\b[^;]*;\n" % re.escape(module), s, flags=re.M)
    if not m:
        sys.exit("simprep: module %s not in %s" % (module, path))
    start = m.end()
    end = s.index("\nendmodule", start)
    body = s[start:end]
    add = "".join("  parameter %s = 0;\n" % p for p in params)

    def width(name):
        w = re.search(r"^\s*wire (?:\[(\d+):0\] )?\\%s ;" % re.escape(name), body, flags=re.M)
        if not w:
            sys.exit("simprep: wire %s not kept in %s" % (name, path))
        return int(w.group(1)) + 1 if w.group(1) else 1

    clk = re.search(r"^\s*input (?:\[\d+:0\] )?(clk|pclk)\b", body, flags=re.M)
    for inst in shadows:
        n = lambda p: "\\%s.%s " % (inst, p)
        add += ("  QCV_SHADOW_TDP #(.W(%d), .AW(%d)) %s (.clk(%s), .addr_a(%s), .we_a(%s), .wd_a(%s), "
                ".addr_b(%s), .we_b(%s), .wd_b(%s));\n"
                % (width(inst + ".wd_a"), width(inst + ".addr_a"), inst, clk.group(1),
                   n("addr_a"), n("we_a"), n("wd_a"), n("addr_b"), n("we_b"), n("wd_b")))
    s = s[:end] + "\n" + add + s[end:]
    if shadows:
        s += SHADOW
    open(path, "w").write(s)


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "insts":
        insts(sys.argv[2])
    elif cmd == "packages":
        packages(sys.argv[2], sys.argv[3:])
    elif cmd == "patch":
        a = sys.argv[4:]
        ps = [a[i + 1] for i in range(len(a)) if a[i] == "-p"]
        ss = [a[i + 1] for i in range(len(a)) if a[i] == "-s"]
        patch(sys.argv[2], sys.argv[3], ps, ss)

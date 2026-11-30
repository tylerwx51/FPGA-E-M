#!/usr/bin/env python3
"""bitsim mutation checks (docs/bitsim.md section 5): flip one property of
the decoded cells, or of a cell model, and show that the pin-level run then
fails. A property the passing run "confirms" is one whose mutation it catches.

    mutate.py <mutation> <test> --prefix <unfit prefix> --work <dir> [run.py options]
    mutate.py --list

Netlist mutations change what unfit decoded (as if the decoder were wrong);
model mutations change a simulation model (as if the cell semantics were).
Exit status 0 when the mutated run FAILS (the mutation is caught).
"""
import json
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
QCV = os.path.dirname(HERE)


def cells(m, t):
    return [c for c in m["cells"].values() if c["type"] == t]


def swap(c, port, i, j):
    b = c["connections"].get(port)
    if b and len(b) > max(i, j):
        b[i], b[j] = b[j], b[i]
        return 1
    return 0


def setp(c, k, v):
    c.setdefault("parameters", {})[k] = v
    return 1


def bin32(v):
    return format(v, "032b")


# name: (what it flips, function on the top module -> number of cells changed)
NETLIST = {
    "m10k_we_inv": ("M10K write enable polarity (WE_INV 0 -> 1 on every RAM block)",
                    lambda m: sum(setp(c, "WE_INV", bin32(1)) for c in cells(m, "QCV_M10K")
                                  if c["parameters"].get("MODE") == "SDP")),
    "m10k_rdata": ("M10K read data lane order (B_DATA bits 0 and 1 swapped)",
                   lambda m: sum(swap(c, "B_DATA", 0, 1) for c in cells(m, "QCV_M10K"))),
    "m10k_wdata": ("M10K write data lane order (A_DATA bits 0 and 1 swapped)",
                   lambda m: sum(swap(c, "A_DATA", 0, 1) for c in cells(m, "QCV_M10K")
                                 if c["parameters"].get("MODE") == "SDP")),
    "m10k_raddr": ("M10K read address bit order (the lowest two used B_ADDR bits swapped)",
                   lambda m: sum(swap(c, "B_ADDR", 0, 1) for c in cells(m, "QCV_M10K"))),
    "m10k_outreg": ("M10K output register (OUTREG 1 -> 0)",
                    lambda m: sum(setp(c, "OUTREG", bin32(0)) for c in cells(m, "QCV_M10K")
                                  if int(c["parameters"].get("OUTREG", "0"), 2))),
    "m10k_rom_addr": ("MISTRAL_M10K (ROM) address bit order (B1ADDR bits 0 and 1 swapped)",
                      lambda m: sum(swap(c, "B1ADDR", 0, 1) for c in cells(m, "MISTRAL_M10K"))),
    "dsp_signed": ("DSP signedness (B_SIGNED flipped on every 18x18)",
                   lambda m: sum(setp(c, "B_SIGNED", bin32(1 - int(c["parameters"].get("B_SIGNED", "1"), 2)))
                                 for c in cells(m, "MISTRAL_MUL18X18"))),
    "dsp_a_bits": ("DSP operand bit order (A bits 0 and 1 swapped on every 18x18)",
                   lambda m: sum(swap(c, "A", 0, 1) for c in cells(m, "MISTRAL_MUL18X18"))),
    "dsp_y_bits": ("DSP product bit order (Y bits 20 and 21 swapped on every 18x18)",
                   lambda m: sum(swap(c, "Y", 20, 21) for c in cells(m, "MISTRAL_MUL18X18"))),
    "dsp27_signed": ("27x27 signedness (A_SIGNED flipped)",
                     lambda m: sum(setp(c, "A_SIGNED", bin32(1 - int(c["parameters"].get("A_SIGNED", "1"), 2)))
                                   for c in cells(m, "MISTRAL_MUL27X27"))),
    "mlab_raddr": ("MLAB read address bit order (B1ADDR bits 0 and 1 swapped)",
                   lambda m: sum(swap(c, "B1ADDR", 0, 1) for c in cells(m, "MISTRAL_MLAB"))),
    "mlab_waddr": ("MLAB write address bit order (A1ADDR bits 0 and 1 swapped)",
                   lambda m: sum(swap(c, "A1ADDR", 0, 1) for c in cells(m, "MISTRAL_MLAB"))),
    "mlab_raddr4": ("MLAB read address bit 4 (the material bank) swapped with bit 3",
                    lambda m: sum(swap(c, "B1ADDR", 3, 4) for c in cells(m, "MISTRAL_MLAB"))),
}

def mlab_rreg(m):
    """MLAB read registers bypassed: each MISTRAL_FF fed by an MLAB's read data
    becomes a buffer (MISTRAL_ALUT2, Q = A)."""
    mlab_out = {c["connections"]["B1DATA"][0]: n.rsplit(".", 1)[0] for n, c in m["cells"].items()
                if c["type"] == "MISTRAL_MLAB"}
    n = 0
    for name, c in m["cells"].items():
        if c["type"] != "MISTRAL_FF":
            continue
        d = c["connections"]["DATAIN"][0]
        # the read register in the memory ALM itself: a<x>_<y>_<alm>.t.ff0 / .b.ff1
        if d in mlab_out and name.split(".")[0] == mlab_out[d].split(".")[0]:
            q = c["connections"]["Q"]
            c["type"] = "MISTRAL_ALUT2"
            c["connections"] = {"A": [d], "B": ["1"], "Q": q}
            c["port_directions"] = {"A": "input", "B": "input", "Q": "output"}
            c["parameters"] = {"LUT": "1000"}
            n += 1
    return n


NETLIST["mlab_rreg"] = ("MLAB read registers (the FIFOs' 548) bypassed", mlab_rreg)
NETLIST["pll_phase"] = ("PLL output 1 phase 6734 ps -> 0 ps (HDMI_TX_CLK in phase with the data)",
                        lambda m: sum(setp(c, "phase_shift1", "0 ps") for c in cells(m, "altera_pll")))

# Prep mutations (prep.py BITSIM_PREP_MUTATE): pad semantics from the .pack keys
PREP = {
    "pad_no_oreg": ("HDMI output registers in the I/O cells left out (the plain netlist)", "no_oreg"),
    "pad_od_inv0": ("I2C pads' DATAOUT inverter ignored", "od_inv0"),
}

# Model mutations: (what, model file key in sources.f, regex, replacement)
MODEL = {
    "ff_aclr_pol": ("MISTRAL_FF asynchronous clear active high instead of low", "dff_sim.v",
                    r"always @\(posedge CLK, negedge ACLR\) begin\n(\s*//[^\n]*\n)\s*if \(!ACLR\)",
                    "always @(posedge CLK, posedge ACLR) begin\n\\1    if (ACLR)"),
    "ff_powerup1": ("MISTRAL_FF power-up value 1 instead of 0", "dff_sim.v",
                    r"(initial begin\n\s*//[^\n]*\n)\tQ = 0;", "\\1\tQ = 1;"),
    "mlab_sync_read": ("MLAB read registered on the write clock instead of asynchronous", "qcv_mlab_sim.v",
                       r"assign B1DATA = mem\[B1ADDR\];",
                       "reg q_bs = 0; always @(posedge CLK1) q_bs <= mem[B1ADDR]; assign B1DATA = q_bs;"),
    "m10k_rdw_new": ("M10K same-cycle read returns the new data (RDW OLD blocks)", "qcv_m10k_sim.v",
                     r"lat <= \(RDW == \"DONTCARE\" && we && wa == ra\) \? \{DBITS\{1'bx\}\} : mem\[ra \* DBITS \+: DBITS\];",
                     "lat <= (we && wa == ra) ? wd : mem[ra * DBITS +: DBITS];"),
}


def main():
    if "--list" in sys.argv:
        for k, (w, _) in NETLIST.items():
            print(f"{k:16s} netlist  {w}")
        for k, v in MODEL.items():
            print(f"{k:16s} model    {v[0]}")
        for k, v in PREP.items():
            print(f"{k:16s} pads     {v[0]}")
        return
    name, test = sys.argv[1:3]
    rest = sys.argv[3:]
    prefix = rest[rest.index("--prefix") + 1]
    work = rest[rest.index("--work") + 1]
    against = rest[rest.index("--against") + 1] if "--against" in rest else None
    opts2 = ("--prefix", "--work", "--against")
    run_opts = [a for i, a in enumerate(rest) if a not in opts2 and (i == 0 or rest[i - 1] not in opts2)]
    d = os.path.join(os.path.abspath(work), "mut_" + name)
    os.makedirs(d, exist_ok=True)
    mp = os.path.join(d, "base")
    nl = json.load(open(prefix + ".json"))
    m = nl["modules"]["top"]
    if name in NETLIST:
        what, f = NETLIST[name]
        n = f(m)
        if not n:
            sys.exit(f"mutate: {name} changed nothing")
        print(f"mutate: {name}: {what}: {n} cells")
    elif name in MODEL:
        what = MODEL[name][0]
        print(f"mutate: {name}: {what}")
    elif name in PREP:
        print(f"mutate: {name}: {PREP[name][0]}")
    else:
        sys.exit(f"mutate: unknown mutation {name} (--list)")
    json.dump(nl, open(mp + ".json", "w"))
    for e in (".pack", ".place", ".route", ".bits", ".shell"):
        if os.path.exists(prefix + e):
            shutil.copy(prefix + e, mp + e)
    # prepare and build here (run.py --dut prepared:<dir> then only simulates)
    dut = os.path.join(d, "dut")
    penv = dict(os.environ)
    if name in PREP:
        penv["BITSIM_PREP_MUTATE"] = PREP[name][1]
    subprocess.run([sys.executable, os.path.join(HERE, "prep.py"), "unfit", mp, dut], check=True,
                   stdout=subprocess.DEVNULL, env=penv)
    if name in MODEL:
        _, key, pat, rep = MODEL[name]
        srcs = open(os.path.join(dut, "sources.f")).read().split("\n")
        for i, s in enumerate(srcs):
            if s.endswith("/" + key) or s == key:
                txt = open(s).read()
                new, k = re.subn(pat, rep, txt)
                if k != 1:
                    sys.exit(f"mutate: pattern for {name} matched {k} times in {s}")
                out = os.path.join(dut, "mut_" + key)
                open(out, "w").write(new)
                srcs[i] = out
        open(os.path.join(dut, "sources.f"), "w").write("\n".join(srcs))
    cfg = json.load(open(os.path.join(HERE, "commits", "d204602.json")))
    root = os.path.dirname(os.path.dirname(QCV))
    gen = os.path.join(os.path.abspath(work), "gen")
    if not os.path.isdir(gen):
        sys.exit("mutate: run the unmutated test first (it makes <work>/gen)")
    env = dict(os.environ)
    env.setdefault("BITSIM_THREADS", "4")
    subprocess.run([os.path.join(HERE, "build.sh"), dut, os.path.join(root, cfg["project"]), gen], check=True, env=env)
    r = subprocess.run([sys.executable, os.path.join(HERE, "run.py"), test, "--dut", "prepared:" + dut,
                        "--work", work, "--name", f"mut-{name}"] + run_opts)
    how = []
    if r.returncode != 0:
        how.append("the model comparison or a harness check fails")
    if against:
        # Cycle-level: the same script on the RTL control (difflog.py).
        rd = subprocess.run([sys.executable, os.path.join(HERE, "difflog.py"), against, os.path.join(dut, f"mut-{name}")])
        if rd.returncode != 0:
            how.append("the pins differ from the RTL control cycle by cycle")
    caught = bool(how)
    print(f"mutate: {name}: " + ("CAUGHT: " + "; ".join(how) if caught else "NOT CAUGHT (the mutated run passes)"))
    sys.exit(0 if caught else 1)


if __name__ == "__main__":
    main()

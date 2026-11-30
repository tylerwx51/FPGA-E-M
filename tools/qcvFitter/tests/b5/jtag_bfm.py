#!/usr/bin/env python3
"""JTAG bus-functional testbench for B5 (docs/jtag.md section 4).

Builds TCK-by-TCK stimulus that does at the TAP what quartus_stp does
(USER0/USER1 instruction loads, the SLD hub enumeration, virtual IR and DR
shifts to every node, the In-System Sources and Probes reads and writes),
replays it against a design with iverilog (tap_model.v stands for the hard
TAP), and returns the TDO pin, sampled at every rising TCK edge.

A design under test is a module with inputs tck, tms, tdi, an output tdo,
and possibly more inputs (tied to 0): a netlist JSON (cut_tck.py output or a
Yosys netlist) or Verilog files with a top module name.

    jtag_bfm.py explore <dut.json>                 print what the design answers
    jtag_bfm.py compare <a> <b> [--scenario S]     identical TDO streams?
        a, b: netlist.json, or files.v,...:top
    jtag_bfm.py enum <dut> [--expect f.jdi]        enumeration, checked against a .jdi

Exit status 0 when the comparison or the check passes.
"""
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SHARE = None

USER0, USER1 = 0x00C, 0x00E

# TAP states, as in tap_model.v.
TLR, RTI, SDRS, CDR, SDR, E1DR, PDR, E2DR, UDR, SIRS, CIR, SIR, E1IR, PIR, E2IR, UIR = range(16)
NEXT = {TLR: (RTI, TLR), RTI: (RTI, SDRS), SDRS: (CDR, SIRS), CDR: (SDR, E1DR), SDR: (SDR, E1DR),
        E1DR: (PDR, UDR), PDR: (PDR, E2DR), E2DR: (SDR, UDR), UDR: (RTI, SDRS), SIRS: (CIR, TLR),
        CIR: (SIR, E1IR), SIR: (SIR, E1IR), E1IR: (PIR, UIR), PIR: (PIR, E2IR), E2IR: (SIR, UIR),
        UIR: (RTI, SDRS)}


class Tap:
    """Stimulus builder. Every shift records the cycle indexes of its bits."""

    def __init__(self):
        self.v = []          # (tms, tdi) per TCK cycle
        self.state = TLR
        self.reads = []      # (label, [cycle index per bit, LSB first])
        self.ir_now = None

    def clk(self, tms, tdi=0):
        self.v.append((tms, tdi))
        self.state = NEXT[self.state][tms]
        return len(self.v) - 1

    def reset(self):
        for _ in range(6):
            self.clk(1)
        self.clk(0)
        self.ir_now = None

    def idle(self, n=1):
        for _ in range(n):
            self.clk(0)

    def _shift(self, value, n, label, ir):
        assert self.state == RTI
        self.clk(1)
        if ir:
            self.clk(1)
        self.clk(0)
        self.clk(0)
        idx = []
        for i in range(n):
            idx.append(self.clk(1 if i == n - 1 else 0, (value >> i) & 1))
        self.clk(1)   # Update
        self.clk(0)   # Run-Test/Idle
        if label is not None:
            self.reads.append((label, idx))

    def ir(self, value, label=None):
        self._shift(value, 10, label, True)
        self.ir_now = value

    def dr(self, value, n, label=None, pause=False):
        if not pause:
            self._shift(value, n, label, False)
            return
        # The same scan through Pause-DR in the middle (quartus_stp splits long scans).
        assert self.state == RTI
        self.clk(1); self.clk(0); self.clk(0)
        idx = []
        half = n // 2
        for i in range(n):
            last = i == n - 1
            idx.append(self.clk(1 if (last or i == half - 1) else 0, (value >> i) & 1))
            if i == half - 1 and not last:
                self.clk(0); self.clk(0)      # Pause-DR twice
                self.clk(1); self.clk(0)      # Exit2-DR -> Shift-DR
        self.clk(1); self.clk(0)
        if label is not None:
            self.reads.append((label, idx))

    def user(self, which):
        if self.ir_now != which:
            self.ir(which)

    def vir(self, value, width, label=None):
        self.user(USER1)
        self.dr(value, width, label)

    def vdr(self, value, n, label=None, pause=False):
        self.user(USER0)
        self.dr(value, n, label, pause)


def decode(tdo, reads):
    out = {}
    for label, idx in reads:
        out[label] = (sum(tdo[i] << k for k, i in enumerate(idx)) if all(tdo[i] in (0, 1) for i in idx)
                      else None, len(idx), "".join("x" if tdo[i] not in (0, 1) else str(tdo[i]) for i in reversed(idx)))
    return out


# ---------------------------------------------------------------- simulation

def yosys_share():
    y = shutil.which("yosys")
    return os.path.join(os.path.dirname(os.path.dirname(y)), "share", "yosys", "intel_alm", "common")


def prepare(dut, work, tag):
    """Returns (verilog files, top module, extra input ports).
    dut: netlist.json[+extra.v,...] or files.v,...:top"""
    extra_v = []
    if ".json+" in dut:
        dut, more = dut.split("+", 1)
        extra_v = more.split(",")
    if dut.endswith(".json"):
        v = os.path.join(work, f"{tag}.v")
        top = f"dut_{tag}"
        mods = json.load(open(dut))["modules"]
        name = next((n for n, m in mods.items() if m.get("attributes", {}).get("top")), next(iter(mods)))
        ports = mods[name]["ports"]
        subprocess.run(["yosys", "-q", "-p", f"read_json {dut}; rename {name} {top}; write_verilog -noattr {v}"],
                       check=True, stdout=subprocess.DEVNULL)
        extra = [p for p, d in ports.items() if d["direction"] == "input" and p not in ("tck", "tms", "tdi")]
        return [v] + extra_v, top, extra
    files, top = dut.rsplit(":", 1)
    return files.split(","), top, []


def simulate(dut, stim, work, tag="dut"):
    files, top, extra = prepare(dut, work, tag)
    sfile = os.path.join(work, f"{tag}.stim")
    with open(sfile, "w") as f:
        for tms, tdi in stim:
            f.write(f"{tms}{tdi}\n")
    ofile = os.path.join(work, f"{tag}.tdo")
    ties = "".join(f", .\\{p} (1'b0)" for p in extra)
    tb = os.path.join(work, f"{tag}_tb.v")
    with open(tb, "w") as f:
        f.write(f"""`timescale 1ns/1ps
module tb;
  reg tck = 0, tms = 1, tdi = 0;
  wire tdoutap, tdo;
  integer fi, fo, r;
  reg [1:0] s;
  qcv_tap_model tap (.tck(tck), .tms(tms), .tdi(tdi), .tdoutap(tdoutap), .tdo(tdo));
  {top} dut (.tck(tck), .tms(tms), .tdi(tdi), .tdo(tdoutap){ties});
  initial begin
    fi = $fopen("{sfile}", "r");
    fo = $fopen("{ofile}", "w");
    while (!$feof(fi)) begin
      r = $fscanf(fi, "%b\\n", s);
      if (r == 1) begin
        tms = s[1]; tdi = s[0];
        #50 $fwrite(fo, "%b\\n", tdo);
        tck = 1;
        #50 tck = 0;
      end
    end
    $fclose(fo);
    $finish;
  end
endmodule
""")
    share = yosys_share()
    exe = os.path.join(work, f"{tag}.vvp")
    subprocess.run(["iverilog", "-g2012", "-o", exe, "-s", "tb", tb, os.path.join(HERE, "tap_model.v"), *files,
                    os.path.join(share, "alm_sim.v"), os.path.join(share, "dff_sim.v"),
                    os.path.join(share, "misc_sim.v")], check=True)
    subprocess.run(["vvp", "-n", exe], check=True, stdout=subprocess.DEVNULL)
    tdo = []
    for line in open(ofile):
        c = line.strip()
        tdo.append(int(c) if c in ("0", "1") else c)
    return tdo


# ------------------------------------------------------------------ scenarios

def node_info_fields(w):
    return {"inst": w & 0xFF, "mfg": (w >> 8) & 0x7FF, "type": (w >> 19) & 0xFF, "ver": (w >> 27) & 0x1F}


def hub_info_fields(w):
    return {"m": w & 0xFF, "mfg": (w >> 8) & 0x7FF, "n": (w >> 19) & 0xFF, "ver": (w >> 27) & 0x1F}


def enumerate_hub(tap, words, vir_width=64):
    """The SLD hub enumeration (Virtual JTAG user guide): VIR = 0 selects the
    hub's info ROM; then 4-bit USER0 scans return 32-bit words, nibble by
    nibble, LSB first: the hub info word, then one node info word per node."""
    tap.vir(0, vir_width)
    for w in range(words):
        for k in range(8):
            tap.vdr(0, 4, f"enum.w{w}.n{k}")


def assemble_words(res, words):
    out = []
    for w in range(words):
        v = 0
        for k in range(8):
            n = res[f"enum.w{w}.n{k}"][0]
            if n is None:
                return None
            v |= n << (4 * k)
        out.append(v)
    return out


def scenario_full(tap, cfg):
    """cfg: dict with n_nodes, addr_bits, vir_ir_bits, nodes: [(addr, kind, ir_width, extra)]."""
    tap.reset()
    tap.idle(3)
    enumerate_hub(tap, 1 + cfg["n_nodes"])
    W = cfg["addr_bits"] + cfg["vir_ir_bits"]
    irb = cfg["vir_ir_bits"]
    # A second enumeration after other traffic must give the same words.
    for a in range(1 << cfg["addr_bits"]):
        for ir in range(1 << min(irb, 4)):
            tap.vir((a << irb) | ir, W, f"vir.a{a}.ir{ir}")
            tap.vdr(0x5A5A5A5A5A5A5A5A5A, 72, f"vdr.a{a}.ir{ir}")
    # Hub instructions (address 0) beyond the info ROM: long scans of each.
    for ir in range(1 << irb):
        tap.vir(ir, W, f"hub.ir{ir}.vir")
        tap.vdr(0, 128, f"hub.ir{ir}.dr")
        tap.vdr((1 << 128) - 1, 128, f"hub.ir{ir}.dr2")
    enumerate_hub(tap, 1 + cfg["n_nodes"], W)
    for addr, kind, irw, extra in cfg["nodes"]:
        sel = addr << irb
        if kind == "sp":
            pw = extra["probe_width"]
            sw = extra["source_width"]
            # Info ROM (instruction 0001): 4-bit scans, as for the hub info.
            tap.vir(sel | 0x1, W, f"sp{addr}.vir_info")
            for k in range(30):           # 13 ROM nibbles, a zero, then again
                tap.vdr(0, 4, f"sp{addr}.info.n{k}")
            tap.vir(sel | 0x2, W, f"sp{addr}.vir_probe")
            tap.vdr(0, pw, f"sp{addr}.probe")
            tap.vdr(0, pw, f"sp{addr}.probe2", pause=True)
            tap.vir(sel | 0x4, W, f"sp{addr}.vir_rsrc")
            tap.vdr(0, sw, f"sp{addr}.src0")
            tap.vir(sel | 0x8, W, f"sp{addr}.vir_wsrc")
            tap.vdr((1 << sw) - 1, sw, f"sp{addr}.wsrc1")
            tap.vir(sel | 0x4, W, f"sp{addr}.vir_rsrc2")
            tap.vdr(0, sw, f"sp{addr}.src1")
            tap.vir(sel | 0x8, W, f"sp{addr}.vir_wsrc0")
            tap.vdr(0, sw, f"sp{addr}.wsrc0")
            tap.vir(sel | 0x4, W, f"sp{addr}.vir_rsrc3")
            tap.vdr(0, sw, f"sp{addr}.src2")
            tap.vir(sel | 0x0, W, f"sp{addr}.vir_byp")
            tap.vdr(0xF0F, 12, f"sp{addr}.bypass")
        else:
            for ir in range(1 << irw):
                tap.vir(sel | ir, W, f"vj{addr}.vir{ir}")
                tap.vdr(0, extra.get("dr_bits", 64), f"vj{addr}.dr{ir}")
                tap.vdr(0, extra.get("dr_bits", 64), f"vj{addr}.dr{ir}b", pause=True)
    # Back to TLR in the middle of a selection, then the enumeration again.
    tap.vir((1 << irb) | 1, W)
    tap.reset()
    tap.idle(2)
    enumerate_hub(tap, 1 + cfg["n_nodes"], W)
    tap.idle(4)


def scenario_random(tap, cfg, seed, n):
    """n random operations: virtual IR/DR scans of random value and length
    (through Pause-DR at times), hub instructions, other TAP instructions
    (IDCODE, BYPASS), Run-Test/Idle stretches and TAP resets."""
    import random
    rnd = random.Random(seed)
    W = cfg["addr_bits"] + cfg["vir_ir_bits"]
    for i in range(n):
        r = rnd.random()
        lab = f"rnd{seed}.{i}"
        if r < 0.35:
            v = rnd.getrandbits(W)
            tap.vir(v, W, lab + f".vir:{v:x}")
        elif r < 0.75:
            k = rnd.choice([1, 2, 3, 4, 4, 4, 5, 8, 13, 31, 64, 129])
            v = rnd.getrandbits(k)
            p = k > 2 and rnd.random() < 0.3
            tap.vdr(v, k, lab + f".vdr{'p' if p else ''}:{k}:{v:x}", pause=p)
        elif r < 0.85:
            v = rnd.choice([0x006, 0x3FF, 0x00C, 0x00E, rnd.getrandbits(10)])
            tap.ir(v, lab + f".ir:{v:x}")
            if rnd.random() < 0.5:
                k = rnd.choice([1, 8, 32])
                v = rnd.getrandbits(k)
                tap.dr(v, k, lab + f".dr:{k}:{v:x}")
            tap.ir_now = None
        elif r < 0.95:
            k = rnd.randint(1, 4)
            tap.idle(k)
            tap.reads.append((lab + f".idle:{k}", []))
        else:
            tap.reset()
            tap.idle(1)
            tap.reads.append((lab + ".reset", []))


def cfg_from_enum(words):
    hub = hub_info_fields(words[0])
    n = hub["n"]
    addr_bits = max(1, (n).bit_length())
    nodes = []
    for i in range(n):
        f = node_info_fields(words[1 + i])
        if f["type"] == 9:
            nodes.append((i + 1, "sp", 4, {"probe_width": 0, "source_width": 0}))
        else:
            nodes.append((i + 1, "vj", None, {}))
    return hub, addr_bits, nodes


def run_scenario(dut, cfg, work, tag):
    tap = Tap()
    scenario_full(tap, cfg)
    tdo = simulate(dut, tap.v, work, tag)
    return tap, tdo


# ----------------------------------------------------------------- CLI

def parse_jdi(path):
    txt = open(path).read()
    hub = dict(re.findall(r'(\w+)="(\d+)"', re.search(r"<hub_info[^>]*>", txt).group(0)))
    nodes = []
    for m in re.finditer(r'<node hpath="([^"]*)"[^>]*sld_node_info="0x([0-9A-Fa-f]+)"', txt):
        nodes.append((m.group(1), int(m.group(2), 16)))
    return {k: int(v) for k, v in hub.items()}, nodes


def cmd_enum(args):
    dut = args[0]
    work = tempfile.mkdtemp(prefix="b5enum_")
    tap = Tap()
    tap.reset()
    tap.idle(3)
    enumerate_hub(tap, 9)
    tdo = simulate(dut, tap.v, work, "enum")
    res = decode(tdo, tap.reads)
    words = assemble_words(res, 9)
    if words is None:
        print("enumeration returned X")
        return 1
    hub = hub_info_fields(words[0])
    n = hub["n"]
    print(f"hub info 0x{words[0]:08X}: version {hub['ver']}, nodes {n}, mfg {hub['mfg']}, m (hub IR) {hub['m']}")
    got = []
    for i in range(n):
        f = node_info_fields(words[1 + i])
        print(f"node {i + 1} (address {i + 1}) 0x{words[1 + i]:08X}: mfg {f['mfg']} type {f['type']} "
              f"version {f['ver']} instance {f['inst']}")
        got.append(words[1 + i])
    if "--expect" in args:
        jhub, jnodes = parse_jdi(args[args.index("--expect") + 1])
        want_addr = max(1, jhub["node_count"].bit_length())
        ok = (n == jhub["node_count"] and hub["m"] == jhub["hub_ir_width"] and
              sorted(got) == sorted(w for _, w in jnodes) and want_addr == jhub["node_addr_width"])
        print(f"expected (.jdi): nodes {jhub['node_count']}, hub IR {jhub['hub_ir_width']}, address bits "
              f"{jhub['node_addr_width']}, node words {' '.join(f'0x{w:08X}' for _, w in jnodes)}")
        order = [w for _, w in jnodes] == got
        print(f"enumeration vs .jdi: {'PASS' if ok else 'FAIL'} (node order as in .jdi: {'yes' if order else 'no'})")
        return 0 if ok else 1
    return 0


def load_cfg(path):
    c = json.load(open(path))
    c["nodes"] = [tuple(n) for n in c["nodes"]]
    return c


def cmd_compare(args):
    a, b = args[0], args[1]
    cfg = load_cfg(args[args.index("--cfg") + 1])
    work = args[args.index("--work") + 1] if "--work" in args else tempfile.mkdtemp(prefix="b5cmp_")
    os.makedirs(work, exist_ok=True)
    ignore = []
    if "--ignore" in args:
        ignore = args[args.index("--ignore") + 1].split(",")
    tap = Tap()
    scenario_full(tap, cfg)
    if "--random" in args:
        seed, n = (int(x) for x in args[args.index("--random") + 1].split(","))
        scenario_random(tap, cfg, seed, n)
        enumerate_hub(tap, 1 + cfg["n_nodes"], cfg["addr_bits"] + cfg["vir_ir_bits"])
    ta = simulate(a, tap.v, work, "a")
    tb = simulate(b, tap.v, work, "b")
    ra, rb = decode(ta, tap.reads), decode(tb, tap.reads)
    shifted = sum(n for _, n, _ in ra.values())
    bad = []
    skipped = []
    for label, _ in tap.reads:
        if any(re.fullmatch(p, label) for p in ignore):
            skipped.append(label)
            continue
        if ra[label][2] != rb[label][2]:
            bad.append(label)
    # The whole TDO pin stream, cycle by cycle (X counts as different).
    skip_idx = set()
    for label, idx in tap.reads:
        if label in skipped:
            skip_idx.update(idx)
    cyc_bad = sum(1 for i, (x, y) in enumerate(zip(ta, tb)) if i not in skip_idx and (x != y or x not in (0, 1)))
    xs = sum(1 for i, x in enumerate(ta) if x not in (0, 1) and i not in skip_idx)
    if "--dump" in args:
        for label, _ in tap.reads:
            print(f"  {label:32s} {ra[label][2]}  {'' if ra[label][2] == rb[label][2] else 'DIFF ' + rb[label][2]}")
    for label in bad[:20]:
        print(f"  differs: {label}\n    a {ra[label][2]}\n    b {rb[label][2]}")
    print(f"tck cycles {len(tap.v)}, scans {len(tap.reads)} ({shifted} bits shifted), scans compared "
          f"{len(tap.reads) - len(skipped)}, differing scans {len(bad)}, differing or X TDO cycles {cyc_bad} "
          f"(X in a: {xs})")
    ok = not bad and cyc_bad == 0
    print("compare:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


def cmd_explore(args):
    dut = args[0]
    cfg = load_cfg(args[args.index("--cfg") + 1])
    work = tempfile.mkdtemp(prefix="b5exp_")
    tap = Tap()
    scenario_full(tap, cfg)
    tdo = simulate(dut, tap.v, work, "x")
    res = decode(tdo, tap.reads)
    for label, _ in tap.reads:
        v, n, s = res[label]
        print(f"{label:24s} {n:4d} {s if n <= 80 else hex(v) if v is not None else s}")
    return 0


def script_ops(tap, text):
    """Tiny stimulus language, one op per line or ';':
    reset | idle N | ir HEX | dr BITS HEX | drp BITS HEX (through Pause-DR) |
    vir BITS HEX (USER1 then dr) | vdr BITS HEX (USER0 then dr)"""
    n = 0
    for op in re.split(r"[;\n]", text):
        w = op.split()
        if not w or w[0].startswith("#"):
            continue
        n += 1
        lab = f"{n:03d} {' '.join(w)}"
        if w[0] == "reset":
            tap.reset()
        elif w[0] == "idle":
            tap.idle(int(w[1]))
        elif w[0] == "ir":
            tap.ir(int(w[1], 16), lab)
        elif w[0] in ("dr", "drp"):
            tap.dr(int(w[2], 16), int(w[1]), lab, pause=w[0] == "drp")
        elif w[0] == "vir":
            tap.vir(int(w[2], 16), int(w[1]), lab)
        elif w[0] == "vdr":
            tap.vdr(int(w[2], 16), int(w[1]), lab)
        else:
            raise SystemExit(f"unknown op {op}")


def cmd_exp(args):
    """exp <dut> <script or @file> [more duts]: print each scan of each dut."""
    script = args[1]
    if script.startswith("@"):
        script = open(script[1:]).read()
    duts = [args[0]] + args[2:]
    work = tempfile.mkdtemp(prefix="b5x_")
    tap = Tap()
    tap.reset()
    tap.idle(2)
    script_ops(tap, script)
    res = []
    for k, d in enumerate(duts):
        res.append(decode(simulate(d, tap.v, work, f"d{k}"), tap.reads))
    for label, _ in tap.reads:
        vals = [r[label][2] for r in res]
        flag = "" if len(set(vals)) == 1 else "   <-- DIFF"
        print(f"{label:28s} " + " | ".join(vals) + flag)
    return 0


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    cmd, args = sys.argv[1], sys.argv[2:]
    return {"enum": cmd_enum, "compare": cmd_compare, "explore": cmd_explore, "exp": cmd_exp}[cmd](args)


if __name__ == "__main__":
    sys.exit(main())

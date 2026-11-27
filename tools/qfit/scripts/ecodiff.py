#!/usr/bin/env python3
"""qfit's netlist diff and ECO planner.

Compares the coarse Yosys netlists (scripts/front.sh) of the base RTL and the
edited RTL, finds what changed, and writes:

  eco.json   a Yosys module holding only the changed logic: the new
             registers and every combinational cone feeding a changed sink,
             with ports for the leaves (registers that stay in the base) and
             for the outputs that have to reach base logic
  plan.txt   how each port binds to the base fit (register sites from the
             Quartus back-annotation), read by `qfit eco`

A sink is a register bit (its D/enable/reset logic, clock, init), a black-box
input pin (HPS, PLL, JTAG, source/probe), a top-level output or a memory.
Its signature is a structural hash of the logic feeding it, down to leaves:
register outputs (by name), black-box outputs, input pins and constants.
Unchanged sinks keep their base implementation, untouched.

usage: ecodiff.py <base.json> <new.json> <ba.qsf> <outdir>
exits 3 when the change needs something qfit cannot do (then run Quartus).
"""
import json
import os
import re
import sys
from collections import defaultdict

REG_TYPES = {"$dff", "$dffe", "$adff", "$adffe", "$sdff", "$sdffe", "$sdffce", "$aldff", "$aldffe",
             "$dffsr", "$dffsre"}
MEM_TYPES = {"$memrd", "$memrd_v2", "$memwr", "$memwr_v2", "$meminit", "$meminit_v2", "$mem", "$mem_v2"}
REG_DATA_PORTS = {"D", "Q", "AD"}
BITWISE = {"$and", "$or", "$xor", "$xnor", "$not", "$pos", "$buf", "$mux", "$bwmux", "$bweqx"}
PREFIX = {"$add", "$sub", "$neg"}  # per-bit; the rest (CLK, EN, ...) are 1-bit controls


class Unsupported(Exception):
    pass


class Netlist:
    def __init__(self, path, top="fdtd2d_top"):
        j = json.load(open(path))
        self.mods = j["modules"]
        m = self.mods[top]
        self.cells = m["cells"]
        self.ports = m["ports"]
        self.netnames = m["netnames"]
        self.drv = {}
        for name, c in self.cells.items():
            for p, bits in c["connections"].items():
                if c.get("port_directions", {}).get(p) == "output":
                    for i, b in enumerate(bits):
                        if isinstance(b, int):
                            self.drv[b] = (name, p, i)
        for p, v in self.ports.items():
            if v["direction"] in ("input", "inout"):
                for i, b in enumerate(v["bits"]):
                    if isinstance(b, int):
                        self.drv[b] = ("$in", p, i)
        # Register bits: Q bit -> (variable, index). slang names register
        # cells $driver$<hierarchical variable>.
        self.regbit = {}
        self.reg_of = {}  # (var, k) -> (cell, k in cell)
        self.memword = set()
        for name, c in self.cells.items():
            if c["type"] not in REG_TYPES:
                continue
            if name.startswith("$driver$"):
                var = name[len("$driver$"):]
            elif name.startswith("$memory\\"):
                # A word of a register array flattened by memory_map: $memory\V[i]$n
                var = name[len("$memory\\"):].rsplit("$", 1)[0]
                self.memword.add(var)
            else:
                var = name
            for k, b in enumerate(c["connections"]["Q"]):
                if isinstance(b, int):
                    self.regbit[b] = (var, k)
                    self.reg_of[(var, k)] = (name, k)
        self.init = {}
        for n, v in self.netnames.items():
            iv = v.get("attributes", {}).get("init")
            if iv is None:
                continue
            iv = iv[::-1]  # LSB first
            for i, b in enumerate(v["bits"]):
                if isinstance(b, int) and i < len(iv) and iv[i] in "01":
                    self.init[b] = int(iv[i])
        self.bb = {name for name, c in self.cells.items() if not c["type"].startswith("$")}
        self._h = {}
        self._ch = {}
        self._pc = {}

    def leaf(self, b):
        """Leaf identity of a bit, or None when it is driven by logic."""
        if not isinstance(b, int):
            return ("k", b)
        if b in self.regbit:
            return ("q",) + self.regbit[b]
        d = self.drv.get(b)
        if d is None:
            return ("k", "x")  # undriven (memory_map leaves don't-care words): x, not its bit number
        if d[0] == "$in":
            return ("in", d[1], d[2])
        if d[0] in self.bb:
            return ("bb", d[0], d[1], d[2])
        return None

    def _deps(self, b):
        """How bit b depends on its driver cell's inputs: ("bit", [(port, bit)])
        for bitwise cells (output bit i from input bits i), ("prefix", ...)
        for adders (bits 0..i), else ("word", all input bits)."""
        cn, port, i = self.drv[b]
        c = self.cells[cn]
        t = c["type"]
        conn = c["connections"]
        pd = c["port_directions"]
        yw = len(conn[port])
        if t in BITWISE:
            out = []
            for p in sorted(conn):
                if pd.get(p) != "input":
                    continue
                bits = conn[p]
                if len(bits) == yw:
                    out.append((p, (bits[i],)))
                elif len(bits) == 1 and p == "S":
                    out.append((p, (bits[0],)))
                else:
                    out = None
                    break
            if out is not None:
                return "bit", out
        if t in PREFIX:
            return "prefix", [(p, tuple(conn[p][:i + 1])) for p in sorted(conn) if pd.get(p) == "input"]
        return "word", [(p, tuple(conn[p])) for p in sorted(conn) if pd.get(p) == "input"]

    def h(self, b):
        """Structural hash of the logic driving bit b, down to the leaves."""
        if isinstance(b, int) and b in self._h:
            return self._h[b]
        lf = self.leaf(b)
        if lf is not None:
            v = hash(lf)
            if isinstance(b, int):
                self._h[b] = v
            return v
        stack = [b]
        onpath = set()
        while stack:
            x = stack[-1]
            if x in self._h:
                stack.pop()
                continue
            kind, ins = self._deps(x)
            pending = [y for _, bits in ins for y in bits
                       if isinstance(y, int) and y not in self._h and self.leaf(y) is None]
            if pending:
                if x in onpath:
                    raise Unsupported("combinational loop through bit %d" % x)
                onpath.add(x)
                stack.extend(pending)
                continue
            onpath.discard(x)
            cn, port, i = self.drv[x]
            c = self.cells[cn]
            params = self._params(cn)
            hin = tuple((p, tuple(self._leaf_or_h(y) for y in bits)) for p, bits in ins)
            if kind == "bit":
                v = hash(("b", c["type"], params, hin, port))
            elif kind == "prefix":
                v = hash(("p", c["type"], params, hin, port, i))
            else:
                ch = self._ch.get(cn)
                if ch is None:
                    ch = self._ch[cn] = hash(("w", c["type"], params, hin))
                v = hash((ch, port, i))
            self._h[x] = v
            stack.pop()
        return self._h[b]

    def _params(self, cn):
        p = self._pc.get(cn)
        if p is None:
            p = self._pc[cn] = tuple(sorted(self.cells[cn].get("parameters", {}).items()))
        return p

    def _leaf_or_h(self, y):
        if isinstance(y, int) and y in self._h:
            return self._h[y]
        lf = self.leaf(y)
        v = hash(lf)
        if isinstance(y, int):
            self._h[y] = v
        return v

    def _bit_h(self, x):
        return self.h(x)

    # Sinks -----------------------------------------------------------------
    def reg_sig(self, var, k):
        cn, i = self.reg_of[(var, k)]
        c = self.cells[cn]
        conn = c["connections"]
        parts = [c["type"]]
        for p in sorted(conn):
            if p == "Q":
                continue
            bits = conn[p]
            x = bits[i] if p in REG_DATA_PORTS else bits[0]
            parts.append((p, self.h(x)))
        params = tuple(sorted((kk, v) for kk, v in c.get("parameters", {}).items() if kk != "WIDTH"))
        q = conn["Q"][i]
        return hash((tuple(parts), params, self.init.get(q, 0)))

    def hold_sig(self, var, k):
        """Signature of a register bit's hold conditions: the chain of muxes
        that feed its own output back (an enable), as (select hash, side)."""
        cn, i = self.reg_of[(var, k)]
        c = self.cells[cn]
        q = c["connections"]["Q"][i]
        b = c["connections"]["D"][i]
        sig = []
        for _ in range(64):
            d = self.drv.get(b) if isinstance(b, int) else None
            if d is None or d[0] in ("$in",) or d[0] in self.bb:
                break
            mc = self.cells[d[0]]
            if mc["type"] != "$mux":
                break
            conn = mc["connections"]
            j = d[2]
            a_, b_ = conn["A"][j], conn["B"][j]
            s_ = conn["S"][0]
            if a_ == q:
                sig.append((self.h(s_), 1))
                b = b_
            elif b_ == q:
                sig.append((self.h(s_), 0))
                b = a_
            else:
                break
        return tuple(sig)

    def sinks(self):
        s = {}
        for (var, k) in self.reg_of:
            s[("reg", var, k)] = self.reg_sig(var, k)
        for name in self.bb:
            c = self.cells[name]
            for p, bits in c["connections"].items():
                if c["port_directions"].get(p) == "input":
                    for i, x in enumerate(bits):
                        s[("bbin", name, p, i)] = self.h(x)
        for p, v in self.ports.items():
            if v["direction"] == "output":
                for i, x in enumerate(v["bits"]):
                    s[("out", p, i)] = self.h(x)
        mem = defaultdict(list)
        for name, c in self.cells.items():
            if c["type"] in MEM_TYPES:
                mid = c["parameters"].get("MEMID")
                ins = tuple((p, tuple(self.h(x) for x in bits))
                            for p, bits in sorted(c["connections"].items())
                            if c["port_directions"].get(p) == "input")
                mem[mid].append(hash((c["type"], tuple(sorted(c["parameters"].items())), ins)))
        for mid, hs in mem.items():
            s[("mem", mid)] = hash(tuple(sorted(hs)))
        return s


# Quartus names -------------------------------------------------------------
def norm_quartus(name):
    """fdtd_core:u_core|fdtd_engine:g_eng[3].u_eng|x[2] -> u_core.g_eng[3].u_eng.x[2]"""
    parts = []
    for p in name.split("|"):
        p = p.replace("\\\\", "\\")
        if ":" in p:
            p = p.split(":", 1)[1]
        parts.append(p)
    return ".".join(parts)


def load_ba(path):
    """Register name (normalised) -> list of FF sites (x, y, alm, half, ff),
    primary first, then ~DUPLICATE copies."""
    regs = defaultdict(list)
    rx = re.compile(r'set_location_assignment FF_X(\d+)_Y(\d+)_N(\d+) -to "?(.*?)"?$')
    for line in open(path, errors="replace"):
        if not line.startswith("set_location_assignment FF_"):
            continue
        m = rx.match(line.strip())
        if not m:
            continue
        x, y, n, name = int(m.group(1)), int(m.group(2)), int(m.group(3)), m.group(4)
        n -= 1
        ff = n % 3 - 0
        slot = n // 3
        site = (x, y, slot // 2, slot % 2, ff)
        dup = name.endswith("~DUPLICATE")
        if dup:
            name = name[:-len("~DUPLICATE")]
        key = norm_quartus(name)
        if dup:
            regs[key].append(site)
        else:
            regs[key].insert(0, site)
    return regs


def load_fsms(map_rpt):
    """Quartus state machines (map.rpt): variable -> (register names, {state: [bits]})."""
    fsms = {}
    if not map_rpt or not os.path.exists(map_rpt):
        return fsms
    lines = open(map_rpt, errors="replace").read().split("\n")
    i = 0
    while i < len(lines):
        m = re.match(r"; State Machine - \|[^|]*\|(.*?)\s*;$", lines[i])
        if not m:
            i += 1
            continue
        var = norm_quartus(m.group(1))
        hdr = [c.strip() for c in lines[i + 2].strip().strip(";").split(";")]
        regs = hdr[1:]
        rows = {}
        j = i + 4
        while j < len(lines) and lines[j].startswith(";"):
            cells = [c.strip() for c in lines[j].strip().strip(";").split(";")]
            rows[cells[0]] = [int(x) for x in cells[1:]]
            j += 1
        enc = ""
        for k in range(j, min(j + 6, len(lines))):
            if lines[k].startswith("Encoding Type:"):
                enc = lines[k].split(":", 1)[1].strip()
        fsms[var] = (regs, rows, enc)
        i = j
    return fsms


def enum_values(src_attr, states, root):
    """Values of the enum constants named in `states`, from the typedef in
    the source file that declares the state variable."""
    path = os.path.join(root, src_attr.split(":")[0])
    text = open(path).read()
    text = re.sub(r"//.*", "", text)
    for m in re.finditer(r"enum[^{;]*\{([^}]*)\}", text):
        vals = {}
        nxt = 0
        for item in m.group(1).split(","):
            item = item.strip()
            if not item:
                continue
            if "=" in item:
                name, v = [x.strip() for x in item.split("=", 1)]
                v = v.replace("_", "")
                mm = re.match(r"(?:\d+)?'([bdh])([0-9a-fA-F]+)$", v)
                nxt = int(mm.group(2), {"b": 2, "d": 10, "h": 16}[mm.group(1)]) if mm else int(v)
            else:
                name = item
            vals[name] = nxt
            nxt += 1
        if all(s in vals for s in states):
            return vals
    raise Unsupported("cannot find the enum of %s in %s" % (",".join(states), path))


def load_inverted(map_rpt):
    """Registers Quartus stores inverted (map.rpt "Inverted Register Statistics")."""
    inv = set()
    if not map_rpt or not os.path.exists(map_rpt):
        return None
    on = False
    for line in open(map_rpt, errors="replace"):
        if line.startswith("; Inverted Register Statistics"):
            on = True
            continue
        if on:
            if line.startswith("; Total number of inverted"):
                break
            m = re.match(r";\s*(\S.*?)\s*;\s*\d+\s*;$", line.strip())
            if m:
                inv.add(norm_quartus(m.group(1)))
    return inv


def array_key(ba, var, k, width, cache={}):
    """Quartus name of bit k of word `var` (= V[i]) of a register array.
    slang packs the array's inner unpacked dimensions into the word with
    index 0 in the high bits; Quartus names each bit V[i][l][b]."""
    if var not in cache:
        prefix = var + "["
        idx = []
        for name in ba.keys_with_prefix(prefix) if hasattr(ba, "keys_with_prefix") else (n for n in ba if n.startswith(prefix)):
            rest = name[len(var):]
            m = re.fullmatch(r"((?:\[\d+\])+)", rest)
            if m:
                idx.append(tuple(int(x) for x in re.findall(r"\d+", m.group(1))))
        if not idx:
            cache[var] = None
        else:
            nd = len(idx[0])
            dims = [max(t[d] for t in idx) + 1 for d in range(nd)]
            prod = 1
            for x in dims:
                prod *= x
            cache[var] = dims if prod == width and all(len(t) == nd for t in idx) else None
    dims = cache[var]
    if dims is None:
        return None
    # Last dimension: packed bits (LSB first). Others: unpacked, index 0 highest.
    wb = dims[-1]
    pos = [k % wb]
    rem = k // wb
    for size in reversed(dims[:-1]):
        pos.insert(0, size - 1 - rem % size)
        rem //= size
    return var + "".join("[%d]" % x for x in pos)


def enum_zero_bit(netlist, var, k, root):
    """True when bit k of an enum-typed register can only be 0: SystemVerilog
    only lets it hold the enum's values (Quartus drops such bits silently)."""
    src = netlist.netnames.get(var, {}).get("attributes", {}).get("src", "")
    if not src:
        return False
    try:
        path, pos = src.split(":", 1)
        line = int(pos.split(".")[0])
        lines = open(os.path.join(root, path)).read().split("\n")
    except (OSError, ValueError):
        return False
    decl = re.sub(r"//.*", "", lines[line - 1]).strip()
    m = re.match(r"(\w+)\s", decl)
    if not m:
        return False
    tname = m.group(1)
    text = re.sub(r"//.*", "", "\n".join(lines))
    mm = re.search(r"typedef\s+enum[^{;]*\{([^}]*)\}\s*" + re.escape(tname) + r"\s*;", text)
    if not mm:
        return False
    nxt, mx = 0, 0
    for item in mm.group(1).split(","):
        item = item.strip()
        if not item:
            continue
        if "=" in item:
            v = item.split("=", 1)[1].strip().replace("_", "")
            q = re.match(r"(?:\d+)?'([bdh])([0-9a-fA-F]+)$", v)
            nxt = int(q.group(2), {"b": 2, "d": 10, "h": 16}[q.group(1)]) if q else int(v)
        mx = max(mx, nxt)
        nxt += 1
    return (mx >> k) == 0


def load_timing(sta_rpt):
    """(period_ps, slack_ps) of the tightest fabric clock in Quartus's timing
    report: the clock period, and how much the base's worst path on it could
    still grow (period - 1/Fmax)."""
    if not sta_rpt or not os.path.exists(sta_rpt):
        return None
    text = open(sta_rpt, errors="replace").read().split("\n")
    periods, fmax = {}, {}
    sec = None
    for line in text:
        if line.startswith("; Clocks "):
            sec = "clocks"
            continue
        if "Model Fmax Summary" in line and line.startswith(";"):
            sec = "fmax"
            continue
        if not line.strip():
            sec = None
            continue
        cells = [c.strip() for c in line.strip().strip(";").split(";")]
        if sec == "clocks" and len(cells) > 2:
            try:
                periods[cells[0]] = float(cells[2])
            except ValueError:
                pass
        elif sec == "fmax" and len(cells) >= 3 and cells[0].endswith("MHz"):
            f = float(cells[0].split()[0])
            fmax[cells[2]] = min(f, fmax.get(cells[2], f))
    best = None
    for clk, f in fmax.items():
        if "hps" in clk.lower() or "tck" in clk.lower() or clk not in periods:
            continue
        per = periods[clk] * 1000
        slack = per - 1e6 / f
        if best is None or per < best[0]:
            best = (per, slack)
    for clk, f in fmax.items():
        if "hps" in clk.lower() or "tck" in clk.lower() or clk not in periods:
            continue
        best = (best[0], min(best[1], periods[clk] * 1000 - 1e6 / f))
    return best


def reg_key(var, k, width):
    return var if width == 1 else "%s[%d]" % (var, k)


def main():
    base_p, new_p, ba_p, outdir = sys.argv[1:5]
    global MAP_RPT, RTL_ROOT
    MAP_RPT = sys.argv[5] if len(sys.argv) > 5 else None
    RTL_ROOT = sys.argv[6] if len(sys.argv) > 6 else "."
    os.makedirs(outdir, exist_ok=True)
    try:
        run(base_p, new_p, ba_p, outdir)
    except Unsupported as e:
        print("qfit: cannot do this change incrementally: %s" % e, file=sys.stderr)
        sys.exit(3)


def run(base_p, new_p, ba_p, outdir):
    old = Netlist(base_p)
    new = Netlist(new_p)
    so, sn = old.sinks(), new.sinks()

    changed = [k for k in sn if k in so and sn[k] != so[k]]
    added = [k for k in sn if k not in so]
    removed = [k for k in so if k not in sn]
    reg_changed = [k for k in changed if k[0] == "reg"]
    reg_added = [k for k in added if k[0] == "reg"]
    bb_changed = [k for k in changed + added if k[0] == "bbin"]
    out_changed = [k for k in changed + added if k[0] == "out"]
    mem_changed = [k for k in changed + added if k[0] == "mem"]
    print("sinks: %d, changed %d (registers %d, black-box pins %d, outputs %d, memories %d), "
          "new registers %d, removed %d" % (len(sn), len(changed), len(reg_changed), len(bb_changed),
                                            len(out_changed), len(mem_changed), len(reg_added), len(removed)))
    # The build ID ROM (gen/build_id) changes with every RTL edit; patching
    # M10K contents is not done yet, so the board keeps the base's build ID.
    keep = [k for k in mem_changed if "build_id" in str(k[1])]
    if keep:
        print("note: build ID ROM not updated (the board reports the base build's ID)")
    mem_changed = [k for k in mem_changed if k not in keep]
    if mem_changed:
        raise Unsupported("memory contents or ports changed: %s" % ", ".join(str(k[1]) for k in mem_changed[:5]))
    if out_changed:
        raise Unsupported("top-level outputs changed: %s" % ", ".join("%s[%d]" % k[1:] for k in out_changed[:5]))
    eco_regs = {(k[1], k[2]) for k in reg_changed + reg_added}
    if not eco_regs and not bb_changed:
        print("no logic changes")
        open(os.path.join(outdir, "plan.txt"), "w").write("")
        json.dump({"modules": {}}, open(os.path.join(outdir, "eco.json"), "w"))
        return

    ba = load_ba(ba_p)
    by_prefix = defaultdict(list)
    for n in ba:
        if "[" in n:
            by_prefix[n.split("[", 1)[0]].append(n)

    def key_of(nl, var, k):
        w = width_of(nl, var)
        if var in nl.memword:
            base = var.split("[", 1)[0]
            sub = {n: None for n in by_prefix.get(base, []) if n.startswith(var + "[")}
            return array_key(sub, var, k, w) or reg_key(var, k, w)
        return reg_key(var, k, w)

    def width_of(nl, var):
        cn = nl.reg_of[(var, 0)][0]
        return len(nl.cells[cn]["connections"]["Q"])

    def base_sites(var, k):
        key = key_of(old, var, k)
        sites = ba.get(key)
        if not sites:
            raise Unsupported("register %s has no location in the base fit (removed or merged by Quartus)" % key)
        return sites

    # Cone of the changed sinks in the new netlist.
    cells = set()
    leaves = {}  # bit -> leaf
    eco_q = {}   # Q bit of an ECO register -> (var, k)
    work = []

    def visit(b):
        if not isinstance(b, int):
            return
        work.append(b)

    for (var, k) in eco_regs:
        cn, i = new.reg_of[(var, k)]
        c = new.cells[cn]
        eco_q[c["connections"]["Q"][i]] = (var, k)
        for p, bits in c["connections"].items():
            if p == "Q":
                continue
            visit(bits[i] if p in REG_DATA_PORTS else bits[0])
    for k in bb_changed:
        visit(new.cells[k[1]]["connections"][k[2]][k[3]])
    seen = set()
    while work:
        b = work.pop()
        if b in seen:
            continue
        seen.add(b)
        if b in eco_q:
            continue
        lf = new.leaf(b)
        if lf is not None:
            leaves[b] = lf
            continue
        cn = new.drv[b][0]
        c = new.cells[cn]
        if c["type"] in MEM_TYPES:
            raise Unsupported("changed logic reads memory %s directly" % c["parameters"].get("MEMID"))
        if cn not in cells:
            cells.add(cn)
            for p, bits in c["connections"].items():
                if c["port_directions"].get(p) == "input":
                    for x in bits:
                        visit(x)

    # Clocks: every ECO register's CLK must be a clock some base register uses.
    clk_bits = set()
    for (var, k) in eco_regs:
        cn, i = new.reg_of[(var, k)]
        c = new.cells[cn]
        if c["type"] != "$dff" and c["type"] not in ("$dffe", "$sdff", "$sdffe", "$sdffce"):
            raise Unsupported("register %s is a %s (async set/reset or load)" % (var, c["type"]))
        if c["parameters"].get("CLK_POLARITY", "1").lstrip("0") != "1":
            raise Unsupported("register %s uses the falling clock edge" % var)
        clk_bits.add(c["connections"]["CLK"][0])

    # The old netlist's register driving each clock (by hash): any base
    # register on the same clock gives the LAB clock routing to copy.
    clk_ref = {}
    old_by_clk = {}
    for (var, k), (cn, i) in old.reg_of.items():
        c = old.cells[cn]
        if c["type"] != "$dff":
            continue
        hk = old.h(c["connections"]["CLK"][0])
        if hk not in old_by_clk:
            key = key_of(old, var, k)
            if key in ba:
                old_by_clk[hk] = ba[key][0]
    for cb in clk_bits:
        hk = new.h(cb)
        if hk not in old_by_clk:
            raise Unsupported("new clock domain")
        clk_ref[cb] = old_by_clk[hk]

    # Build the ECO module ----------------------------------------------------
    ports = {}
    plan = []
    mcells = {}
    nextbit = [max(max((b for b in new.drv), default=0), max(new.regbit, default=0)) + 10]

    def fresh():
        nextbit[0] += 1
        return nextbit[0]

    pid = [0]

    def port_name(prefix):
        pid[0] += 1
        return "%s%d" % (prefix, pid[0])

    fsms = load_fsms(MAP_RPT)
    inverted = load_inverted(MAP_RPT)

    def base_inv(var, k):
        if inverted is not None:
            return key_of(old, var, k) in inverted
        cn, i = old.reg_of[(var, k)]
        return old.init.get(old.cells[cn]["connections"]["Q"][i], 0)
    fsm_ports = {}  # Quartus state register name -> module bit

    def logic_cell(kind, ins, out):
        n = "$qfit_%s_%d" % (kind, fresh())
        if kind == "not":
            mcells[n] = {"type": "$not", "parameters": {"A_SIGNED": "0", "A_WIDTH": "1", "Y_WIDTH": "1"},
                         "port_directions": {"A": "input", "Y": "output"},
                         "connections": {"A": ins, "Y": [out]}}
        else:
            mcells[n] = {"type": "$reduce_" + kind, "parameters": {"A_SIGNED": "0", "A_WIDTH": "{:032b}".format(len(ins)),
                                                                   "Y_WIDTH": "1"},
                         "port_directions": {"A": "input", "Y": "output"},
                         "connections": {"A": ins, "Y": [out]}}

    def fsm_leaf(var, k, b):
        """Quartus re-encoded this state register: rebuild bit k of the RTL
        encoding from its state registers (exact match on each state's row)."""
        regs, rows, enc = fsms[var]
        src = old.netnames.get(var, {}).get("attributes", {}).get("src", "")
        prefix = var.rsplit(".", 1)[-1] + "."
        states = [s[len(prefix):] if s.startswith(prefix) else s for s in rows]
        vals = enum_values(src, states, RTL_ROOT)
        terms = []
        for sname, row in rows.items():
            st = sname[len(prefix):] if sname.startswith(prefix) else sname
            if not (vals[st] >> k) & 1:
                continue
            lits = []
            for rname, v in zip(regs, row):
                key = var.rsplit(".", 1)[0] + "." + rname if "." in var else rname
                if key not in fsm_ports:
                    sites = ba.get(key)
                    if not sites:
                        raise Unsupported("state register %s has no location" % key)
                    pb = fresh()
                    pn = port_name("L")
                    ports[pn] = {"direction": "input", "bits": [pb]}
                    plan.append("in %s ff %d %d %d %d %d  # %s" % ((pn,) + sites[0] + (key,)))
                    fsm_ports[key] = pb
                lb = fsm_ports[key]
                if not v:
                    nb = fresh()
                    logic_cell("not", [lb], nb)
                    lb = nb
                lits.append(lb)
            t = fresh()
            logic_cell("and", lits, t)
            terms.append(t)
        if terms:
            logic_cell("or", terms, b)
        else:
            mcells["$qfit_zero_%d" % fresh()] = {
                "type": "$and", "parameters": {"A_SIGNED": "0", "B_SIGNED": "0", "A_WIDTH": "1", "B_WIDTH": "1",
                                               "Y_WIDTH": "1"},
                "port_directions": {"A": "input", "B": "input", "Y": "output"},
                "connections": {"A": ["0"], "B": ["0"], "Y": [b]}}

    # Leaves.
    for b, lf in sorted(leaves.items(), key=lambda kv: str(kv[1])):
        if lf[0] == "k":
            continue
        if b in clk_bits:
            continue
        if lf[0] == "q" and lf[1] in fsms and key_of(old, lf[1], lf[2]) not in ba:
            fsm_leaf(lf[1], lf[2], b)
        elif lf[0] == "q" and key_of(old, lf[1], lf[2]) not in ba and enum_zero_bit(old, lf[1], lf[2], RTL_ROOT):
            mcells["$qfit_zero_%d" % fresh()] = {
                "type": "$and", "parameters": {"A_SIGNED": "0", "B_SIGNED": "0", "A_WIDTH": "1", "B_WIDTH": "1",
                                               "Y_WIDTH": "1"},
                "port_directions": {"A": "input", "B": "input", "Y": "output"},
                "connections": {"A": ["0"], "B": ["0"], "Y": [b]}}
        elif lf[0] == "q":
            var, k = lf[1], lf[2]
            site = base_sites(var, k)[0]
            inv = base_inv(var, k)
            pn = port_name("L")
            if inv:
                # The base stores this register inverted (power-up 1).
                pb = fresh()
                ports[pn] = {"direction": "input", "bits": [pb]}
                mcells["$qfit_inv_" + pn] = {
                    "type": "$not", "parameters": {"A_SIGNED": "0", "A_WIDTH": "1", "Y_WIDTH": "1"},
                    "port_directions": {"A": "input", "Y": "output"},
                    "connections": {"A": [pb], "Y": [b]}}
            else:
                ports[pn] = {"direction": "input", "bits": [b]}
            plan.append("in %s ff %d %d %d %d %d  # %s" % ((pn,) + site + (key_of(old, var, k),)))
        else:
            raise Unsupported("changed logic reads %s (only base registers are mapped so far)" % (lf,))
    for cb in sorted(clk_bits):
        pn = port_name("C")
        ports[pn] = {"direction": "input", "bits": [cb]}
        plan.append("clk %s ff %d %d %d %d %d" % ((pn,) + clk_ref[cb]))

    for cn in sorted(cells):
        mcells[cn] = new.cells[cn]

    # ECO registers, one cell per bit; outputs for those the base reads.
    for (var, k) in sorted(eco_regs):
        cn, i = new.reg_of[(var, k)]
        c = new.cells[cn]
        conn = {}
        for p, bits in c["connections"].items():
            conn[p] = [bits[i]] if p in REG_DATA_PORTS else bits
        params = dict(c.get("parameters", {}))
        if "WIDTH" in params:
            params["WIDTH"] = "1"
        q = c["connections"]["Q"][i]
        name = "$qfit_reg$%s[%d]" % (var, k)
        mcells[name] = {"type": c["type"], "parameters": params,
                        "port_directions": c["port_directions"], "connections": conn,
                        "attributes": {"keep": "1"}}
        # Power-up 1: dfflegalize stores it inverted (MISTRAL_FF powers up 0).
        if ("reg", var, k) in so:
            # Existing register: the new one takes over all its base sinks,
            # in the polarity the base stored it.
            sites = base_sites(var, k)
            oinv = base_inv(var, k)
            pn = port_name("R")
            ob = q
            if oinv:
                ob = fresh()
                mcells["$qfit_inv_" + pn] = {
                    "type": "$not", "parameters": {"A_SIGNED": "0", "A_WIDTH": "1", "Y_WIDTH": "1"},
                    "port_directions": {"A": "input", "Y": "output"},
                    "connections": {"A": [q], "Y": [ob]}}
            ports[pn] = {"direction": "output", "bits": [ob]}
            # In place (rewire the base register's D) is allowed when its hold
            # conditions (enable) are the same, so a LAB enable Quartus built
            # from them still gates it correctly.
            oc = old.cells[old.reg_of[(var, k)][0]]["connections"]["CLK"][0]
            nc = new.cells[new.reg_of[(var, k)][0]]["connections"]["CLK"][0]
            same_hold = (old.hold_sig(var, k) == new.hold_sig(var, k) and not oinv and
                         old.h(oc) == new.h(nc))
            plan.append("out %s regsinks %s%s  # %s[%d]" % (pn, " ".join("%d,%d,%d,%d,%d" % s for s in sites),
                                                           " inplace" if same_hold else "", var, k))

    # Black-box pins whose driver changed: the new driver takes over the base
    # sinks of the old driver that lie inside the black box.
    for key in sorted(bb_changed):
        _, inst, p, i = key
        ob = old.cells[inst]["connections"][p][i] if inst in old.cells else None
        lf = old.leaf(ob) if ob is not None else None
        if lf is None or lf[0] != "q":
            raise Unsupported("black-box pin %s.%s[%d] was not driven by a register in the base" % (inst, p, i))
        var, k = lf[1], lf[2]
        sites = base_sites(var, k)
        oinv = base_inv(var, k)
        nb = new.cells[inst]["connections"][p][i]
        pn = port_name("B")
        if oinv:
            x = fresh()
            mcells["$qfit_inv_" + pn] = {
                "type": "$not", "parameters": {"A_SIGNED": "0", "A_WIDTH": "1", "Y_WIDTH": "1"},
                "port_directions": {"A": "input", "Y": "output"},
                "connections": {"A": [nb], "Y": [x]}}
            nb = x
        ports[pn] = {"direction": "output", "bits": [nb]}
        # JTAG-side capture (source/probe, virtual JTAG) is asynchronous to the fabric clocks.
        async_ = " async" if new.cells[inst]["type"] in ("altsource_probe", "sld_virtual_jtag") else ""
        plan.append("out %s bbsinks %s %s%s  # %s.%s[%d] (was %s[%d])" % (
            pn, inst, " ".join("%d,%d,%d,%d,%d" % s for s in sites), async_, inst, p, i, var, k))

    # Logic clocked by JTAG (source/probe, virtual JTAG, Quartus's hub): no timing to the fabric clocks.
    for name in sorted(new.bb):
        if new.cells[name]["type"] in ("altsource_probe", "sld_virtual_jtag"):
            plan.insert(0, "async %s" % name)
    plan.insert(0, "async auto_hub")
    tm = load_timing(MAP_RPT.replace("map.rpt", "sta.rpt") if MAP_RPT else None)
    if tm:
        plan.insert(0, "timing %d %d  # tightest fabric clock period, base worst slack (ps)" % (tm[0], tm[1]))
    mod = {"ports": ports, "cells": mcells, "netnames": {}}
    json.dump({"modules": {"eco": mod}}, open(os.path.join(outdir, "eco.json"), "w"))
    with open(os.path.join(outdir, "plan.txt"), "w") as f:
        f.write("\n".join(plan) + "\n")
    print("ECO: %d registers, %d logic cells, %d leaves, %d clocks, %d black-box pins" % (
        len(eco_regs), len(cells), sum(1 for l in plan if l.startswith("in ")), len(clk_bits), len(bb_changed)))


if __name__ == "__main__":
    main()

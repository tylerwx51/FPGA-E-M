#!/usr/bin/env python3
"""Random calibration design for qfit's bitstream decoder.

Writes a self-contained Verilog design whose only input is the clock: a
free-running LFSR feeds random LUT logic, adders, counters and comparators
held in registers with random enables, synchronous clears and loads and
power-up values. Every register reaches one of the output pins through XOR
trees, so a wrong decode of any of it shows up in the output trace.

Run the RTL (Verilator) and the decoded Quartus bitstream (qfit sim) for the
same number of cycles from power-up and compare the output traces.

usage: gen_calib.py <seed> <outdir> [n_regs] [all|logic|arith]
  logic: random LUT logic only; arith: adders/subtractors/counters only.
  Both leave out enables, synchronous clears and loads.
"""
import random
import sys
from pathlib import Path

NOUT = 16


def main():
    seed = int(sys.argv[1])
    out = Path(sys.argv[2])
    nregs = int(sys.argv[3]) if len(sys.argv) > 3 else 400
    mode = sys.argv[4] if len(sys.argv) > 4 else "all"
    rnd = random.Random(seed)
    out.mkdir(parents=True, exist_ok=True)

    decl = []      # register declarations with power-up values
    body = []      # always blocks
    bits = []      # pool of 1-bit signals usable as logic inputs
    words = []     # pool of (name, width) multi-bit signals

    decl.append("reg [31:0] lfsr = 32'h%08x;" % rnd.randrange(1, 1 << 32))
    body.append("always @(posedge clk) lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};")
    bits += ["lfsr[%d]" % i for i in range(32)]
    words += [("lfsr[%d:%d]" % (i + w - 1, i), w) for i, w in ((0, 8), (8, 8), (16, 12), (4, 16))]

    def rbit():
        return rnd.choice(bits)

    def rword(w):
        """Low w bits of a random signal at least w bits wide."""
        n, ww = rnd.choice([x for x in words if x[1] >= w])
        if ww == w:
            return n
        if "[" not in n:
            return "%s[%d:0]" % (n, w - 1)
        base, rng = n.split("[")
        lo = int(rng.rstrip("]").split(":")[1])
        return "%s[%d:%d]" % (base, lo + w - 1, lo)

    def rand_expr_bit():
        k = rnd.randint(2, 7)
        ins = [rbit() for _ in range(k)]
        ops = ["&", "|", "^"]
        e = ins[0]
        for x in ins[1:]:
            neg = "~" if rnd.random() < 0.3 else ""
            e = "(%s %s %s%s)" % (e, rnd.choice(ops), neg, x)
        if rnd.random() < 0.3:
            e = "(%s ? %s : %s)" % (rbit(), e, rbit())
        return e

    nwords = 0
    for i in range(nregs):
        kind = rnd.random()
        if mode == "logic":
            kind = 0.0
        elif mode == "arith":
            kind = 0.99
        plain = mode != "all"
        en = rbit() if rnd.random() < 0.35 and not plain else None
        sclr = rbit() if rnd.random() < 0.25 and not plain else None
        sload = rbit() if rnd.random() < 0.15 and not plain else None
        if kind < 0.55:
            name, w = "b%d" % i, 1
            nxt = rand_expr_bit()
            ldv = rbit()
        else:
            w = rnd.choice([4, 6, 8, 10, 12, 16])
            name = "w%d" % i
            a, b = rword(w), rword(w)
            r = rnd.random()
            if mode == "arith" and 0.7 <= r < 0.85:
                r = 0.1  # no muxes in the arithmetic-only design
            if r < 0.3:
                nxt = "%s + %s" % (a, b)
            elif r < 0.5:
                nxt = "%s - %s" % (a, b)
            elif r < 0.7:
                nxt = "%s + %d'd1" % (name, w)  # counter
            elif r < 0.85:
                nxt = "%s ? %s : %s" % (rbit(), a, b)
            else:
                nxt = "%s + {%d{%s}} + %s" % (a, w, rbit(), "%d'd%d" % (w, rnd.randrange(1 << w)))
            ldv = rword(w)
            nwords += 1
        init = rnd.randrange(1 << w) if rnd.random() < 0.3 else 0
        decl.append("reg %s%s = %d'd%d;" % ("[%d:0] " % (w - 1) if w > 1 else "", name, w, init))
        stmt = "%s <= %s;" % (name, nxt)
        if sload:
            stmt = "if (%s) %s <= %s; else %s" % (sload, name, ldv, stmt)
        if sclr:
            stmt = "if (%s) %s <= 0; else %s" % (sclr, name, stmt)
        if en:
            stmt = "if (%s) begin %s end" % (en, stmt)
        body.append("always @(posedge clk) %s" % stmt)
        if w == 1:
            bits.append(name)
        else:
            words.append((name, w))
            bits += ["%s[%d]" % (name, j) for j in rnd.sample(range(w), min(w, 3))]
            if rnd.random() < 0.3:
                o = rword(w)
                cname = "c%d" % i
                decl.append("wire %s = %s %s %s;" % (cname, name, rnd.choice(["<", ">", "=="]), o))
                bits.append(cname)

    # Observability: XOR-reduce every register into one of the outputs.
    groups = [[] for _ in range(NOUT)]
    for n, w in words:
        if n.startswith("lfsr"):
            continue
        groups[rnd.randrange(NOUT)].append("^%s" % n)
    for b in bits:
        if b.startswith("b") or b.startswith("c"):
            groups[rnd.randrange(NOUT)].append(b)
    for g in groups:
        g.append("lfsr[%d]" % rnd.randrange(32))
    decl.append("reg [%d:0] q = 0;" % (NOUT - 1))
    body.append("always @(posedge clk) q <= {%s};" %
                ", ".join("(%s)" % " ^ ".join(g) for g in reversed(groups)))

    v = ["// generated by gen_calib.py seed %d" % seed,
         "module calib(input clk, output [%d:0] q_out);" % (NOUT - 1)]
    v += ["  " + d for d in decl]
    v += ["  " + b for b in body]
    v += ["  assign q_out = q;", "endmodule", ""]
    (out / "calib.v").write_text("\n".join(v))

    qsf = [
        "set_global_assignment -name FAMILY \"Cyclone V\"",
        "set_global_assignment -name DEVICE 5CSEBA6U23I7",
        "set_global_assignment -name TOP_LEVEL_ENTITY calib",
        "set_global_assignment -name VERILOG_FILE calib.v",
        "set_global_assignment -name PROJECT_OUTPUT_DIRECTORY output_files",
        "set_global_assignment -name GENERATE_RBF_FILE ON",
        "set_global_assignment -name NUM_PARALLEL_PROCESSORS ALL",
        "set_location_assignment PIN_V11 -to clk",
        "set_instance_assignment -name IO_STANDARD \"3.3-V LVTTL\" -to clk",
        "set_instance_assignment -name IO_STANDARD \"3.3-V LVTTL\" -to q_out[*]",
    ]
    (out / "calib.qsf").write_text("\n".join(qsf) + "\n")
    (out / "calib.qpf").write_text("PROJECT_REVISION = \"calib\"\n")
    (out / "calib.sdc").write_text("create_clock -period 20 [get_ports clk]\n")
    print("wrote %s: %d registers (%d words)" % (out, nregs, nwords))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Cycle-level comparison of two bitsim runs of the same script (docs/bitsim.md).

    difflog.py <run dir A> <run dir B>

The model comparison (compare.py) checks the results; this checks that two
designs, the RTL control and a decoded netlist, behave identically at the pins
cycle for cycle: every LED change at the same pixel clock, every status-probe
read, host-link status word, snapshot header and step count the same, the
first HDMI pixel at the same clock, the DDR command traces (run.py --trace)
equal, and the captured files byte for byte. Exit 0 when all agree.
"""
import filecmp
import os
import sys

KEEP = ("led ", "status ", "steps:", "snap ", "frame", "host:", "enum:", "step_count", "end:")


def lines(run):
    out = []
    for l in open(os.path.join(run, "sim.log")):
        if l.startswith(KEEP):
            out.append(l.rstrip())
    return out


def main():
    a, b = sys.argv[1:3]
    ok = True
    la, lb = lines(a), lines(b)
    n = 0
    for i, (x, y) in enumerate(zip(la, lb)):
        if x != y:
            print(f"log line {i}: A: {x}\n            B: {y}")
            ok = False
            n += 1
            if n >= 10:
                break
    if len(la) != len(lb):
        print(f"log: {len(la)} vs {len(lb)} lines")
        ok = False
    print(f"log: {len(la)} lines compared, {'same' if ok else 'DIFFERENT'}")
    for f in ("build/sim_fields.hex", "build/sim_snap.bin", "build/sim_snap_half.bin", "build/sim_frame.ppm",
              "ddr_trace.txt"):
        pa, pb = os.path.join(a, f), os.path.join(b, f)
        if not (os.path.exists(pa) and os.path.exists(pb)):
            continue
        same = filecmp.cmp(pa, pb, shallow=False)
        print(f"{f}: {'same' if same else 'DIFFERENT'}")
        if not same and f == "ddr_trace.txt":
            for i, (x, y) in enumerate(zip(open(pa), open(pb))):
                if x != y:
                    print(f"  first difference, line {i}:\n  A: {x.rstrip()[:160]}\n  B: {y.rstrip()[:160]}")
                    break
        ok &= same
    print("difflog: " + ("PASS" if ok else "FAIL"))
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()

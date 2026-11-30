# board/designs/brd_m10k_tdp: QCV_M10K true dual port (display buffer) (expected: the RTL, rtlsim.sh).
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import brdfields as bf

NODES = ["Source/Probe #0"]
SIGS = ["tdp_portA", "tdp_portB"]
FIELDS = [("magic", 16), ("nwin", 16), ("nbad", 16)] + [(s, 32) for s in SIGS]


def props(r, allv, near):
    p, a, b, sim = bf.compare("brd_m10k_tdp", r, FIELDS, SIGS)
    return p

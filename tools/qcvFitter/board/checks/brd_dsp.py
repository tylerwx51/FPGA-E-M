# board/designs/brd_dsp: DSP blocks (expected: the RTL, rtlsim.sh).
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import brdfields as bf

NODES = ["Source/Probe #0"]
SIGS = ["dsp_products"]
FIELDS = [("magic", 16), ("nwin", 16), ("nbad", 16)] + [(s, 32) for s in SIGS]


def props(r, allv, near):
    p, a, b, sim = bf.compare("brd_dsp", r, FIELDS, SIGS)
    return p

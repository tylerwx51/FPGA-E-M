# board/designs/brd_m10k_sdp: single-clock MISTRAL_M10K RAMs (expected: the RTL, rtlsim.sh).
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import brdfields as bf

NODES = ["Source/Probe #0"]
SIGS = ["sdp_1024x10", "sdp_2048x5", "sdp_512x20", "sdp_512x20_re", "sdp40_256x40"]
FIELDS = [("magic", 16), ("nwin", 16), ("nbad", 16)] + [(s, 32) for s in SIGS]


def props(r, allv, near):
    p, a, b, sim = bf.compare("brd_m10k_sdp", r, FIELDS, SIGS)
    return p

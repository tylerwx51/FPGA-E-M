# board/designs/brd_m10k_rom: MISTRAL_M10K ROMs with initial contents (expected: the RTL, rtlsim.sh).
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import brdfields as bf

NODES = ["Source/Probe #0"]
SIGS = ["rom_1024x10", "rom_512x20", "rom40_256x40", "rom_re_2048x5"]
FIELDS = [("magic", 16), ("nwin", 16), ("nbad", 16)] + [(s, 32) for s in SIGS]


def props(r, allv, near):
    p, a, b, sim = bf.compare("brd_m10k_rom", r, FIELDS, SIGS)
    return p

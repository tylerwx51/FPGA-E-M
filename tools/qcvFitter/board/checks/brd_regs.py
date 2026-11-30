# board/designs/brd_regs: registers, carry chains, wide LUTs (expected values:
# the RTL simulated by rtlsim.sh, checks/brd_regs.expected).
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import brdfields as bf

NODES = ["Source/Probe #0"]
FIELDS = [("magic", 16), ("nwin", 16), ("nbad", 16), ("res_ff", 32), ("res_carry", 32), ("res_lut", 32),
          ("pu_a", 8), ("pu_0", 8), ("pu_x", 8), ("pu_f", 8), ("key_cnt", 16), ("KEY", 2), ("SW", 4)]


def props(r, allv, near):
    p, a, b, sim = bf.compare("brd_regs", r, FIELDS, ["res_ff", "res_carry", "res_lut", "pu_a", "pu_0", "pu_f"])
    # Registers without an initial value: X in the RTL, 0 by the flow's convention (Quartus's too).
    p.append(("pu_x (no initial value) = 0", b["pu_x"] == 0, b["pu_x"], "0 (flow convention; RTL: X)"))
    # KEY[0] async clear: with the key released, the counter runs 1024 per window.
    p.append(("KEY[0] released, as read", b["KEY"] is not None and b["KEY"] & 1 == 1, b["KEY"], "bit 0 = 1"))
    p.append(("KEY[0]-cleared counter runs (per window)", b["key_cnt"] == 1024, b["key_cnt"], 1024))
    p.append(("switches as read (information)", True, b["SW"], "any"))
    return p

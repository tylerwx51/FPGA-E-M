# board/designs/brd_pads: open-drain I2C reads of the ADV7513, inputs, LED
# output registers. The I2C values cannot come from simulation (no slave
# there): the chip ID 0x75 0x11 is the ADV7513's documented ID
# (registers 0xF5, 0xF6); the revision and 0x42 are reported, and 0x42
# compared with what the user's own design read (0x90, board baseline).
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import brdfields as bf

NODES = ["Source/Probe #0"]
FIELDS = [("magic", 16), ("ntrans", 16), ("nack", 8), ("rF5", 8), ("rF6", 8), ("r00", 8), ("r42", 8),
          ("pad", 4), ("tx_int", 1), ("KEY", 2), ("SW", 4), ("pad2", 5)]


def props(r, allv, near):
    a = bf.decode(r.get("probe_a0"), FIELDS)
    b = bf.decode(r.get("probe_b0"), FIELDS)
    h = lambda v: "0x%02x" % v if v is not None else None
    p = [("magic", b["magic"] == 0xB009, "%x" % (b["magic"] or 0), "b009")]
    p.append(("I2C transactions advance", a["ntrans"] != b["ntrans"], "%s -> %s" % (a["ntrans"], b["ntrans"]), "changes"))
    p.append(("I2C NACKs", b["nack"] == 0, b["nack"], 0))
    p.append(("ADV7513 reg 0xF5 (chip ID high)", b["rF5"] == 0x75, h(b["rF5"]), "0x75"))
    p.append(("ADV7513 reg 0xF6 (chip ID low)", b["rF6"] == 0x11, h(b["rF6"]), "0x11"))
    p.append(("ADV7513 reg 0x00 (revision, information)", True, h(b["r00"]), "any"))
    p.append(("ADV7513 reg 0x42 (as the user's design read it)", b["r42"] == 0x90, h(b["r42"]), "0x90"))
    p.append(("KEY as read (released = 1)", b["KEY"] == 3, b["KEY"], 3))
    p.append(("SW as read (information; brd_regs read 0)", True, b["SW"], "any"))
    p.append(("HDMI_TX_INT as read (information)", True, b["tx_int"], "any"))
    return p

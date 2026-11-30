#!/usr/bin/env python3
"""Re-judge the recorded board readings (board/logs/<design>.txt, the last
run of each design) with check.py and today's expected values: ctest
brd_judge. A change to a check or an expected file that would turn a
recorded pass into a fail shows here, without the board."""
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
# designs whose last recorded run is a PASS on the board (docs/board.md)
DESIGNS = ["blk_jtag", "brd_regs", "brd_pll", "brd_m10k_sdp", "brd_m10k_rom", "brd_m10k_dc",
           "brd_m10k_tdp", "brd_dsp", "brd_pads"]
bad = 0
for d in DESIGNS:
    path = os.path.join(HERE, "logs", d + ".txt")
    runs, cur = [], None
    for line in open(path):
        if line.startswith("### "):
            cur = []
            runs.append(cur)
        elif cur is not None and (line.startswith("R ") or line.startswith("E ")):
            cur.append(line)
    if not runs:
        print("judge: %s: no recorded run" % d)
        bad += 1
        continue
    with tempfile.NamedTemporaryFile("w", suffix=".out", delete=False) as f:
        f.writelines(runs[-1])
    r = subprocess.run([sys.executable, os.path.join(HERE, "check.py"), d, f.name], capture_output=True, text=True)
    os.unlink(f.name)
    last = r.stdout.strip().splitlines()[-1] if r.stdout.strip() else r.stderr.strip()
    print("judge: %s" % last)
    bad += r.returncode != 0
print("judge: all %d recorded board runs PASS" % len(DESIGNS) if bad == 0 else "judge: %d FAIL" % bad)
sys.exit(1 if bad else 0)

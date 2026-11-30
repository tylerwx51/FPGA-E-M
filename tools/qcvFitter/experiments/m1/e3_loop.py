#!/usr/bin/env python3
"""E3: place, route, and while the route fails, feed the router's overuse
back into a local re-place and route again (docs/m1.md 4).

  experiments/m1/e3_loop.py <netlist.json> --qsf f --sdc f -o <outdir> [--seed N] [--lab-inputs N]
        [--pack-opt "..."] [--place-opt "..."] [--route-opt "..."] [--loops N] [--radius R] [--td-margin K]
        [--asm]

Stages as `qcvfitter build` runs them (prepack, place, clocks, route, sta
[, asm, drc]), each a qcvfitter command. On a failed route:
  1. `route --cong-out` writes the overused nodes (history + overuse) and a
     per-tile summary that separates LAB input wires (TD) from the rest;
  2. the feedback file for `place --cong`: per overused LAB tile a cap of its
     external inputs (`lab X Y dinputs K`, K = TD overuse + margin) or ALMs
     (`dalms 1`, other wires), the caps of earlier loops (`--caps-out`), and
     the nodes as small penalties;
  3. `place --fixed <prev> --refine` with every ALM farther than R tiles from
     an overused tile locked: a cold local anneal (T0 = 0.02 stddev, range 3)
     in which the capped LABs shed ALMs to their neighbours;
  4. route again (30 iterations per loop pass).
Exit 0 when the result routes (and asm and drc pass, with --asm).
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import m1lib as L  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("netlist")
    ap.add_argument("--qsf", required=True)
    ap.add_argument("--sdc", required=True)
    ap.add_argument("-o", "--out", required=True)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--lab-inputs", type=int, default=L.LAB_INPUTS)
    ap.add_argument("--pack-opt", default=" ".join(L.PACK_DEFAULT))
    ap.add_argument("--place-opt", default=" ".join(L.MODES["E4"]))
    ap.add_argument("--route-opt", default="--max-iters 60")
    ap.add_argument("--loops", type=int, default=8)
    ap.add_argument("--radius", type=int, default=L.E3_DEFAULT["radius"])
    ap.add_argument("--td-margin", type=int, default=L.E3_DEFAULT["td_margin"])
    ap.add_argument("--region", default=None)
    ap.add_argument("--asm", action="store_true", help="also asm and drc the result")
    a = ap.parse_args()
    L.BOARD_QSF = str(Path(a.qsf).resolve())
    L.LAB_INPUTS = a.lab_inputs
    r = L.run(Path(a.netlist).stem, str(Path(a.netlist).resolve()), str(Path(a.sdc).resolve()), a.pack_opt.split(),
              a.place_opt.split(), a.seed, a.out, region=a.region, e3_loops=a.loops,
              e3={"radius": a.radius, "td_margin": a.td_margin}, route_opt=a.route_opt.split(), asm=a.asm, keep=True)
    for h in r.get("e3_hist", []):
        print("e3 loop %(loop)d: LABs %(labs)s, hpwl %(hpwl)s, routed %(routed)s, overused %(overused)s, "
              "router iterations %(iters)s, nodes %(nodes)s" % h +
              ("" if not h["loop"] else ", %s ALMs free, %s moved" % (h.get("free_alms"), h.get("moved_alms"))))
    print("result: %s; LABs %s, hpwl %s, nodes %s, worst slack %s ns, %.1f s" %
          (r.get("status"), r.get("labs"), r.get("hpwl"), r.get("nodes"), r.get("wns"), r.get("t_total", 0)))
    if a.asm:
        print("asm rc %s, drc rc %s" % (r.get("rc_asm"), r.get("rc_drc")))
    Path(a.out, "e3_result.json").write_text(json.dumps(r, indent=1, default=str))
    ok = r.get("status") == "ok" and (not a.asm or (r.get("rc_asm") == 0 and r.get("rc_drc") == 0))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

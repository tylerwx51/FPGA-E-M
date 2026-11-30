#!/usr/bin/env python3
"""bitsim: run a design's own checks at its pins (docs/bitsim.md).

    run.py <test> --dut rtl|unfit:<prefix> [--commit d204602] [--work DIR] [options]

tests:
  test     the equivalent of `make test`: N steps of a scene, then two snapshots
           through the live-view node (full and half resolution), the DDR field
           region and one HDMI frame from the pins, compared bit for bit with the
           NumPy model by the project's own scripts/compare.py
  live     the equivalent of `make test-live`: scripts/live_scenario.py's host
           frames sent over JTAG at their steps, then the same checks
  status   enumerate the hub and read the status probe (as `make status`)

options:
  --steps N        steps (test: default 64; live: default 800)
  --scene S        scene of `test` (default 0)
  --stop N         live: stop and check at step N (the `make test-live` stops are 716 and 800)
  --quantum Q      live: send each event at the next multiple of Q steps (default 1:
                   exactly at its step); a multiple of 32 costs one video frame per 32 steps
  --ddr-stalls     the DDR model's long stalls (+ddr_stalls)
  --keep-going     do not stop the script at the first failed check
  --trace          the DDR command trace (ddr_trace.txt) for comparing two runs
  --proj DIR       the commit's project tree (default: <checkout>/<project>), e.g.
                   git archive 8703173 hw/fdtd2d | tar -x -C DIR/..
  --fit P --fit-netlist J
                   a qcvFitter bitstream's fit (P.pack, P.place) and its netlist: where the
                   fields live in M10K (commits without the HPS; m10k_fields.py)

The DUT is prepared (prep.py) and built (build.sh) in <work>/<tag>/ unless
that is up to date; each run gets <work>/<tag>/<test>-<n>/ with the script,
the log, the files compare.py reads (in build/), and compare.log.
"""
import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
QCV = os.path.dirname(HERE)
ROOT = os.path.dirname(os.path.dirname(QCV))


def sh(cmd, cwd=None, log=None, check=True, env=None):
    t = time.time()
    if log:
        with open(log, "w") as f:
            r = subprocess.run(cmd, cwd=cwd, stdout=f, stderr=subprocess.STDOUT, env=env)
    else:
        r = subprocess.run(cmd, cwd=cwd, env=env)
    if check and r.returncode:
        if log:
            sys.stdout.write("".join(open(log).readlines()[-30:]))
        sys.exit(f"run: {' '.join(cmd[:3])} failed ({r.returncode})")
    return r.returncode, time.time() - t


def digest(paths):
    h = hashlib.sha256()
    for p in paths:
        if os.path.isdir(p):
            for root, _, files in sorted(os.walk(p)):
                for f in sorted(files):
                    h.update(open(os.path.join(root, f), "rb").read())
        elif os.path.exists(p):
            h.update(open(p, "rb").read())
        h.update(p.encode())
    return h.hexdigest()[:16]


def prepare_gen(cfg, proj, work):
    """The commit's generated files (scripts/gen_tables.py) and the build ID ROM."""
    gen = os.path.join(work, "gen")
    stamp = os.path.join(gen, ".stamp")
    want = digest([os.path.join(proj, "scripts")]) + cfg.get("build_id", "")
    if os.path.exists(stamp) and open(stamp).read() == want:
        return gen
    shutil.rmtree(gen, ignore_errors=True)
    sh([sys.executable, "gen_tables.py", gen], cwd=os.path.join(proj, "scripts"), log=os.path.join(work, "gen.log"))
    bid = cfg.get("build_id")
    if bid:
        with open(os.path.join(gen, "build_id.hex"), "w") as f:
            f.write(f"{bid}\n{bid}\n")
    open(stamp, "w").write(want)
    return gen


def prepare_dut(args, cfg, proj, gen, work):
    kind = args.dut.split(":", 1)
    if kind[0] == "prepared":         # prepared and built elsewhere (mutate.py)
        d = os.path.abspath(kind[1])
        return os.path.basename(d), d, os.path.join(d, "obj", "Vbs_top")
    tag = kind[0] if kind[0] == "rtl" else "unfit_" + os.path.basename(kind[1])
    d = os.path.join(work, tag)
    os.makedirs(d, exist_ok=True)
    if kind[0] == "rtl":
        inputs = [os.path.join(proj, f) for f in cfg["rtl"] if not f.startswith("gen/")] + [gen]
    else:
        inputs = [kind[1] + e for e in (".json", ".pack", ".place", ".route")]
    inputs += [HERE, os.path.join(QCV, "src", "blocks"), os.path.join(QCV, "ip", "jtag")]
    if cfg.get("ddr_model"):
        inputs.append(os.path.join(proj, cfg["ddr_model"]))
    fmap = None
    if kind[0] != "rtl" and cfg.get("fields"):
        if not args.fit or not args.fit_netlist:
            sys.exit("run: this commit keeps its fields in M10K: --fit and --fit-netlist name the fit")
        fmap = os.path.join(d, "fields_map.json")
        inputs += [args.fit + ".pack", args.fit + ".place", args.fit_netlist]
    want = digest(inputs)
    stamp = os.path.join(d, ".stamp")
    exe = os.path.join(d, "obj", "Vbs_top")
    if os.path.exists(stamp) and open(stamp).read() == want and os.path.exists(exe):
        print(f"run: {tag} up to date")
        return tag, d, exe
    if kind[0] == "rtl":
        sh([sys.executable, os.path.join(HERE, "prep.py"), "rtl", args.cfg, d, proj, gen], log=os.path.join(d, "prep.log"))
    else:
        extra = []
        if fmap:
            sh([sys.executable, os.path.join(HERE, "m10k_fields.py"), "map", args.fit_netlist, args.fit, args.cfg, fmap],
               log=os.path.join(d, "fields_map.log"))
            extra = [fmap]
        sh([sys.executable, os.path.join(HERE, "prep.py"), "unfit", kind[1], d] + extra, log=os.path.join(d, "prep.log"))
    env = dict(os.environ)
    if kind[0] != "rtl":
        env.setdefault("BITSIM_THREADS", "4")   # 2.7x on the decoded netlist (docs/bitsim.md section 6)
    _, t = sh([os.path.join(HERE, "build.sh"), d, proj, gen], env=env)
    open(stamp, "w").write(want)
    return tag, d, exe


def cfg_lines(cfg):
    L = []
    for role, (t, i) in cfg["nodes"].items():
        L.append(f"cfg node {role} {t} {i}")
    L.append(f"cfg probe_width {cfg['probe_width']}")
    for name, lo, w in cfg["probe_fields"]:
        L.append(f"cfg field {name} {lo} {w}")
    m = cfg["steps_modes"]
    L.append("cfg modes " + " ".join(f"{k} {int(v, 2)}" for k, v in sorted(m.items(), key=lambda kv: -int(kv[0]))))
    L.append(f"cfg pause {int(cfg.get('pause_sw', '0100'), 2)}")
    h = cfg.get("host_link")
    if h:
        L.append(f"cfg host_link {h['frame_w']} {h['status_w']} {h['magic']} {h['sync']} {h['sync_w']} {h['pad_w']}")
    s = cfg.get("snapshot")
    if s:
        L.append(f"cfg snap {s['header_w']} {s['request_bits']} {s['magic']}")
    if cfg.get("idle_rule"):
        L.append(f"cfg idle {cfg['idle_rule']}")
    return L


def load_events(path):
    ev = {}
    for line in open(path):
        p = line.split()
        if len(p) == 2 and not line.startswith("#"):
            ev.setdefault(int(p[0]), []).append(p[1])
    return ev


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("test", choices=["test", "live", "status"])
    ap.add_argument("--dut", required=True)
    ap.add_argument("--commit", default="d204602")
    ap.add_argument("--work", default=os.environ.get("BITSIM_WORK", "/tmp/bitsim"))
    ap.add_argument("--steps", type=int)
    ap.add_argument("--scene", type=int, default=0)
    ap.add_argument("--stop", type=int)
    ap.add_argument("--quantum", type=int, default=1)
    ap.add_argument("--ddr-stalls", action="store_true")
    ap.add_argument("--keep-going", action="store_true")
    ap.add_argument("--trace", action="store_true")
    ap.add_argument("--name", help="run directory name (default: from the options)")
    ap.add_argument("--proj")
    ap.add_argument("--fit")
    ap.add_argument("--fit-netlist")
    args = ap.parse_args()
    args.cfg = os.path.join(HERE, "commits", args.commit + ".json")
    cfg = json.load(open(args.cfg))
    proj = os.path.abspath(args.proj) if args.proj else os.path.join(ROOT, cfg["project"])
    work = os.path.abspath(args.work)
    os.makedirs(work, exist_ok=True)
    gen = prepare_gen(cfg, proj, work)
    tag, d, exe = prepare_dut(args, cfg, proj, gen, work)

    steps = args.steps if args.steps is not None else (800 if args.test == "live" else 64)
    if args.stop is not None:
        steps = args.stop
    name = args.name or f"{args.test}-{steps}" + (f"-s{args.scene}" if args.scene else "") + \
        (f"-q{args.quantum}" if args.quantum > 1 else "") + ("-stalls" if args.ddr_stalls else "")
    run = os.path.join(d, name)
    shutil.rmtree(run, ignore_errors=True)
    os.makedirs(os.path.join(run, "build"))
    os.makedirs(os.path.join(run, "x"))
    os.makedirs(os.path.join(run, "m10k"))
    os.symlink(gen, os.path.join(run, "gen"))

    S = ["# bitsim script (run.py)"] + cfg_lines(cfg)
    S += ["enum", "wait_ready"]
    events_applied = []
    if args.test == "status":
        S += ["status a", "cycles 74250", "status b"]
    else:
        ev = {}
        if args.scene:
            ev[0] = [f"{args.scene:x}00000002"]      # op 2, reg 0 (SCENE), as sim/tb.cpp sends it
        if args.test == "live":
            evfile = os.path.join(run, "events.txt")
            sh([sys.executable, "live_scenario.py", evfile], cwd=os.path.join(proj, "scripts"),
               log=os.path.join(run, "events.log"))
            for st, fr in sorted(load_events(evfile).items()):
                q = -(-st // args.quantum) * args.quantum
                ev.setdefault(q, []).extend(fr)
        total = 0
        for st in sorted(ev):
            if st > steps:
                break
            S.append(f"steps {st - total}")
            total = st
            S.append("host " + " ".join(ev[st]))
            S.append("wait_idle")
            S.append("sync_count")
            events_applied += [(st, f) for f in ev[st]]
        S.append(f"steps {steps - total}")
        # The board's own status (make status): the HDMI transmitter configured over
        # I2C without a NAK, its registers read back, the DDR probe passed and maps loaded.
        # adv7513_init polls the registers every 2^22 clocks of 50 MHz (84 ms), after its first init pass.
        w = cfg.get("status_wait")
        if w:
            S.append(f"wait_field {w[0]} {w[1]} {w[2]}")
        S += [f"expect {k} {v}" for k, v in cfg.get("status_expect", {}).items()]
        S += ["status end"]
        if cfg.get("snapshot"):
            S += ["snap build/sim_snap.bin 2", "snap build/sim_snap_half.bin 3"]
        S += ["dump", "frame build/sim_frame.ppm"]
    open(os.path.join(run, "script.txt"), "w").write("\n".join(S) + "\n")
    evapp = os.path.join(run, "events_applied.txt")
    with open(evapp, "w") as f:
        f.write("# step frame: as the harness sent them (run.py)\n")
        for st, fr in events_applied:
            f.write(f"{st} {fr}\n")

    plus = (["+ddr_stalls"] if args.ddr_stalls else []) + (["+ddrtrace"] if args.trace else [])
    env = dict(os.environ)
    if args.keep_going:
        env["BITSIM_KEEP_GOING"] = "1"
    print(f"run: {tag} {name}: simulating ({run}/sim.log)")
    rc, t = sh(["/usr/bin/env", "time", "-f", "sim wall=%es maxrss=%MkB", exe, "script.txt"] + plus, cwd=run,
               log=os.path.join(run, "sim.log"), check=False, env=env)
    os.replace(os.path.join(run, "sim_fields.hex"), os.path.join(run, "build", "sim_fields.hex")) \
        if os.path.exists(os.path.join(run, "sim_fields.hex")) else None
    tail = open(os.path.join(run, "sim.log")).read().splitlines()
    for l in tail:
        if l.startswith(("FAIL", "end:", "sim wall", "status", "steps:", "snap ", "frame ", "host:", "enum:")):
            print("  " + l)
    if rc:
        print(f"run: simulation FAILED ({t:.0f} s)")
        sys.exit(1)
    if args.test == "status":
        print(f"run: status PASS ({t:.0f} s)")
        return
    fmap = os.path.join(d, "fields_map.json")
    if args.dut.startswith("unfit:") and cfg.get("fields") and os.path.exists(fmap):
        sh([sys.executable, os.path.join(HERE, "m10k_fields.py"), "assemble", fmap, run],
           log=os.path.join(run, "assemble.log"))
        print("  " + open(os.path.join(run, "assemble.log")).read().strip())
    if cfg.get("compare") == "steps_bright":     # 8703173: compare.py <steps> [bright]
        cmp_args = [sys.executable, os.path.join(proj, "scripts", "compare.py"), str(steps), "0"]
    else:
        cmp_args = [sys.executable, os.path.join(proj, "scripts", "compare.py"), str(steps), "0", str(args.scene)]
    if args.test == "live":
        cmp_args.append(evapp)
    rc2, _ = sh(cmp_args, cwd=os.path.join(run, "x"), log=os.path.join(run, "compare.log"), check=False)
    for l in open(os.path.join(run, "compare.log")):
        print("  compare: " + l.rstrip())
    print(f"run: {tag} {name}: {'PASS' if rc2 == 0 else 'FAIL'} (simulation {t:.0f} s)")
    sys.exit(rc2)


if __name__ == "__main__":
    main()

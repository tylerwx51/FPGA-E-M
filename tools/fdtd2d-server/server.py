"""Web UI for the running FDTD simulator: pick a scene, tune its layout and
the source, and push it to the board over JTAG while the simulation runs.

usage: python3 server.py [--port 8000] [--host 127.0.0.1] [--dry-run] [--no-program]
                        [--live-fps 30]
  (inside the dev shell; or `make serve` from hw/fdtd2d)

The server waits for the board and keeps watching it: when the USB-Blaster
shows up it connects, and if the FPGA is not running output_files/fdtd2d.sof
(no host-link node, e.g. after a power cycle, or a different build ID, see
build_id.py) it loads the .sof first. A board that disappears is picked up
again when it comes back.

The board side is hw/fdtd2d/rtl/host_if.sv; frames are built by
hw/fdtd2d/scripts/hostproto.py (shared with the Verilator test, along with the
scenes and build_id.py) and shifted by a long-lived `quartus_stp -t
host_jtag.tcl` child. --dry-run
replaces the board with a stand-in so the UI can be tried without one.

Scene uploads go into the slot that is not running and then swap, so the
switch happens between two time steps. Only words that differ from what the
server last wrote to that slot are sent; if the board was reprogrammed (the
link's frame counter does not match) the next upload is a full one.

While a page is open, the live view reads display frames back at --live-fps
(hw/fdtd2d/rtl/snap.sv: one byte per cell, {class, code}; each frame is one
whole pass of up to 32 time steps; ~22 ms of JTAG per 256 x 256 frame, ~90 ms
at 512 x 512) and streams them to the page from /api/live.

Grids live in the board's DDR, so every slot has its own size; an upload
that changes a slot's size sends its DIMS register first, and swapping to a
grid of another size restarts the fields.

Sources: the board has a phase step (frequency) and phase offset for every
grid row, plus a gain on top of the slot's amplitude (hostproto.src_frames).
The server groups the running map's source rows into blocks (runs of
adjacent rows with source cells); each block can have its own wavelength,
phase and amplitude factor, the rest follow the global wavelength, and
the peak angle adds a steering slope on top. Every change resends the table.
For each wavelength in use it also computes the grid's numerical dispersion
(scripts/dispersion.py: from the Courant number and the cells per
wavelength, in vacuum and in the densest glass on the map) and reports a
warning past the error level of 12 cells per wavelength. It never refuses.
"""
import argparse
import base64
import collections
import json
import math
import os
import queue
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
HW = os.path.normpath(os.path.join(HERE, "..", "..", "hw", "fdtd2d"))
sys.path.insert(0, os.path.join(HW, "scripts"))

import build_id  # noqa: E402  (hw/fdtd2d/scripts)
import dispersion as D  # noqa: E402
import hostproto as H  # noqa: E402
import params as P  # noqa: E402
import scenes  # noqa: E402

N_SLOTS = len(scenes.SCENES)
CHUNK = 64                      # frames per JTAG scan


def scene_id(mod):
    return mod.__name__.rsplit(".", 1)[-1]


# ----------------------------------------------------------------------------
# Links: the real one (quartus_stp child) and a stand-in for --dry-run
# ----------------------------------------------------------------------------
class LinkError(RuntimeError):
    """kind: nocable, nodevice, nonode (from host_jtag.tcl's startup), lost or error."""

    def __init__(self, msg, kind="error", cable=""):
        super().__init__(msg)
        self.kind = kind
        self.cable = cable


class JtagLink:
    """quartus_stp running host_jtag.tcl, spoken to through two named pipes
    (the sandbox around quartus_stp holds its stdout back until it exits).

    Everything that starts a Quartus process runs on one long-lived worker
    thread: the sandbox (bwrap --die-with-parent) kills the child when the
    *thread* that started it exits, so starting it from an HTTP request
    thread would kill it again as soon as that request finished."""

    def __init__(self):
        self.proc = None
        self.info = ""
        self.cable = ""
        self.has_snap = False
        self.jobs = queue.Queue()
        threading.Thread(target=self._worker, name="jtag-link", daemon=True).start()
        # Not /tmp: the Quartus sandbox has a private one.
        run = os.path.join(HERE, ".run")
        os.makedirs(run, exist_ok=True)
        self.dir = tempfile.mkdtemp(prefix="link-", dir=run)

    # -- worker thread ------------------------------------------------------
    def _worker(self):
        while True:
            fn, box, done = self.jobs.get()
            try:
                box["value"] = fn()
            except BaseException as e:       # handed back to the caller
                box["error"] = e
            done.set()

    def _on_worker(self, fn):
        box, done = {}, threading.Event()
        self.jobs.put((fn, box, done))
        done.wait()
        if "error" in box:
            raise box["error"]
        return box["value"]

    # -- child process (worker thread only) ---------------------------------
    def _start(self):
        self._stop()
        cmd_p, rep_p = os.path.join(self.dir, "cmd"), os.path.join(self.dir, "reply")
        for p in (cmd_p, rep_p):
            if os.path.exists(p):
                os.unlink(p)
            os.mkfifo(p)
        self.log = open(os.path.join(self.dir, "quartus_stp.log"), "w")
        self.proc = subprocess.Popen(
            ["quartus_stp", "-t", os.path.join(HERE, "host_jtag.tcl"), cmd_p, rep_p],
            stdin=subprocess.DEVNULL, stdout=self.log, stderr=subprocess.STDOUT, cwd=HERE)
        # Each open blocks until the other end opens; the reader thread keeps a
        # dead child from hanging us forever.
        self.cmd_f = self._open(cmd_p, "w")
        self.rep_f = self._open(rep_p, "r")
        line = self._line()
        if line.startswith("@@ERR"):
            # "@@ERR <kind> <cable>|<device>: <message>" (nocable has no cable)
            kind, _, msg = line[6:].partition(" ")
            self._stop()
            cable = msg.split("|")[0].split(":")[0] if kind != "nocable" else ""
            raise LinkError(msg, kind, cable)
        # "@@OK ready <instance> <snap instance> <cable>|<device>"
        _, _, snap_idx, self.info = line[5:].split(" ", 3)
        self.has_snap = snap_idx != "-1"
        self.cable = self.info.split("|")[0]
        return self.info

    def _open(self, path, mode):
        box = {}
        t = threading.Thread(target=lambda: box.setdefault("f", open(path, mode, buffering=1)),
                             daemon=True)
        t.start()
        while t.is_alive():
            t.join(0.2)
            if self.proc.poll() is not None and t.is_alive():
                # Unblock the open, then report what quartus_stp said.
                os.close(os.open(path, os.O_RDWR | os.O_NONBLOCK))
                t.join(1)
                self._fail()
        return box["f"]

    def _fail(self):
        tail = open(self.log.name, errors="replace").read().splitlines()[-6:]
        self._stop()
        raise LinkError("quartus_stp exited: " + " | ".join(l.strip() for l in tail), "lost")

    def _line(self):
        line = self.rep_f.readline()
        if not line:
            self._fail()
        return line.rstrip("\n")

    def _stop(self):
        if self.proc and self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait()
        self.proc = None

    def _cmd(self, line):
        if self.proc is None or self.proc.poll() is not None:
            self._stop()
            raise LinkError("not connected", "lost")
        try:
            self.cmd_f.write(line + "\n")
            self.cmd_f.flush()
            r = self._line()
        except BrokenPipeError:
            self._stop()
            raise LinkError("quartus_stp went away", "lost")
        if not r.startswith("@@OK"):
            # A failed scan means the cable or the FPGA went away (or was
            # reconfigured under us); start over from a fresh child.
            self._stop()
            raise LinkError(r[6:] if r.startswith("@@ERR") else r, "lost")
        return r[5:]

    def _close(self):
        if self.proc and self.proc.poll() is None:
            try:
                self.cmd_f.write("quit\n")
                self.cmd_f.flush()
                self.proc.wait(5)
            except Exception:
                self.proc.kill()
        self.proc = None

    def _program(self, cable, sof):
        r = subprocess.run(["quartus_pgm", "-c", cable, "-m", "jtag", "-o", f"p;{sof}@2"],
                           cwd=HERE, stdin=subprocess.DEVNULL, capture_output=True, text=True)
        if r.returncode != 0:
            errs = [l.strip() for l in (r.stdout + r.stderr).splitlines() if "Error" in l]
            raise LinkError("quartus_pgm failed: " + " | ".join(errs[-3:] or ["see output"]))

    # -- public -------------------------------------------------------------
    def connect(self):
        """(Re)start the bridge; returns "<cable>|<device>" or raises LinkError."""
        return self._on_worker(self._start)

    def disconnect(self):
        self._on_worker(self._close)

    def program(self, cable, sof):
        self._on_worker(self._close)
        self._on_worker(lambda: self._program(cable, sof))

    def cmd(self, line):
        return self._on_worker(lambda: self._cmd(line))

    def status(self):
        return H.decode_status(int(self.cmd("status"), 16))

    def send(self, frames):
        for i in range(0, len(frames), CHUNK):
            chunk = frames[i:i + CHUNK]
            self.cmd(f"shift {H.scan_bits(len(chunk))} {H.stream_hex(chunk)}")

    def frame(self, nx, ny, half=False):
        """Pin the newest display frame and read it, assuming it comes back
        nx x ny (already halved if half): (header, frame bytes). The header
        says the real size."""
        bits = H.snap_read_bits(nx, ny)
        ir = H.SNAP_IR_REQ_HALF if half else H.SNAP_IR_REQ
        raw = int(self.cmd(f"frame {bits} {ir}"), 16).to_bytes(bits // 8, "little")
        return H.split_snapshot(raw)

    def close(self):
        try:
            self.disconnect()
        finally:
            shutil.rmtree(self.dir, ignore_errors=True)


class DryLink:
    """Stands in for the board: applies frames to a tiny state, counts steps,
    and serves a made-up travelling wave to the live view."""

    info = "dry run (no board)"
    cable = "dry run"
    has_snap = True

    def __init__(self):
        self.frames = 0
        self.scene = 0
        self.ctrl = 0
        self.t0 = time.time()
        self.seq = 0
        self.map_writes = 0
        self.dims = [scenes.dims(s.build()) for s in scenes.SCENES]
        self.waves = {}

    def connect(self):
        return self.info

    def disconnect(self):
        pass

    def program(self, cable, sof):
        time.sleep(1)
        self.__init__()

    def status(self):
        steps = int((time.time() - self.t0) * 1920) & 0xFFFFFFFF   # 32 steps x 60 frames
        gray = steps ^ (steps >> 1)
        v = (H.MAGIC | (self.frames & 0xFFFF) << 16 | gray << 32 | self.scene << 64 |
             self.ctrl << 72 | N_SLOTS << 80 | H.VERSION << 88 | (self.frames & 0xFF) << 96 |
             (build_id.sof_id() or 1) << 104 | 0x33 << 136)
        return H.decode_status(v)

    def send(self, frames):
        time.sleep(0.002 * ((len(frames) + CHUNK - 1) // CHUNK))
        for f in frames:
            op, addr, data = H.decode(f)
            if op == H.OP_REG and addr == H.REG_SCENE:
                self.scene = data & 0xFF
                if data & 0x100:
                    self.t0 = time.time()
            elif op == H.OP_REG and addr == H.REG_CLEAR:
                self.t0 = time.time()
            elif op == H.OP_REG and addr == H.REG_CTRL:
                self.ctrl = data & 0x1F
            elif op == H.OP_REG and H.REG_DIMS <= addr < H.REG_DIMS + N_SLOTS:
                self.dims[addr - H.REG_DIMS] = (data & 0xFFFF, data >> 16 & 0xFFFF)
            elif op == H.OP_MAP:
                self.map_writes += 1
        self.frames += len(frames)

    def frame(self, nx, ny, half=False):
        dims = self.dims[self.scene]
        time.sleep(H.snap_read_bits(*dims) / 23e6 / (4 if half else 1))   # like the cable
        if dims not in self.waves:
            self.waves[dims] = self._make_wave(*dims)
        steps = int((time.time() - self.t0) * 1920)
        self.seq = (self.seq + 1) & 0xFF
        w = self.waves[dims][(steps // 2) % len(self.waves[dims])]
        if half:
            w = b"".join(w[y * dims[0]:(y + 1) * dims[0]:2] for y in range(0, dims[1], 2))
            dims = (dims[0] // 2, dims[1] // 2)
        hdr = dict(magic=H.SNAP_MAGIC, seq=self.seq, busy=False, half=half, step_count=steps,
                   scene=self.scene, map_writes=self.map_writes & 0xFF, version=3,
                   nx=dims[0], ny=dims[1])
        return hdr, w

    @staticmethod
    def _make_wave(nx, ny):
        """16 phases of a plane wave moving right, as display-frame bytes
        ({class, code}), over the absorber frame."""
        cls_of = [e["cls"] for e in P.material_table()]
        cls = [cls_of[P.background(x, y, nx, ny)] for y in range(ny) for x in range(nx)]
        phases = []
        for ph in range(16):
            row = [P.snap_code(round(110 * math.sin(2 * math.pi * (x / P.WAVELENGTH - ph / 16))) & 0xFF)
                   for x in range(nx)]
            phases.append(bytes((c << 6) | row[i % nx] for i, c in enumerate(cls)))
        return phases

    def close(self):
        pass


# ----------------------------------------------------------------------------
# Board state as the server knows it, and the connection supervisor
# ----------------------------------------------------------------------------
SOF = os.path.join(build_id.ROOT, "output_files", "fdtd2d.sof")

# Connection states shown in the UI (state -> what to tell the user)
HINTS = {
    "searching":    "Looking for the board…",
    "no-cable":     "No JTAG cable. Plug the DE10-Nano's USB-Blaster port (mini-USB, next to "
                    "the HDMI connector) into this machine and power the board.",
    "no-device":    "The cable is there but the FPGA is not on its chain (board powering up?).",
    "programming":  "Loading the bitstream…",
    "needs-program": "The board is not running output_files/fdtd2d.sof.",
    "no-sof":       "The board needs the fdtd2d bitstream but output_files/fdtd2d.sof does not "
                    "exist: run `make build`.",
    "connected":    "",
    "error":        "",
}


class Board:
    def __init__(self, link, auto_program=True, live_res="auto"):
        self.link = link
        self.live_res = live_res                # live view resolution: auto, full or half
        self.auto_program = auto_program
        self.lock = threading.Lock()
        self.slot_words = [None] * N_SLOTS      # what each map slot holds, if known
        self.slot_label = ["?"] * N_SLOTS
        self.slot_dims = [None] * N_SLOTS       # each slot's grid size, if known
        self.slot_maps = [None] * N_SLOTS       # each slot's map (rows of IDs), if known
        self.snap_dims = (P.N, P.N)             # full size of the last display frame read
        self.expect = None                      # expected link frame counter
        self.mat = None                         # material table on the board, if known
        self.wavelength = P.WAVELENGTH
        self.steer = 0.0                        # beam steering angle in degrees (a per-row phase slope)
        self.over = {}                          # (y0, y1) source block -> dict(wavelength or None, phase, gain)
        self.src_sent = None                    # source table on the board, if known
        self.disp = None                        # dispersion report for the running slot
        self.disp_slot = None                   # ...and which slot that was
        self.disp_logged = None
        self._layouts = {}                      # (slot, id(map)) -> (blocks, max eps_r)
        self.last = None                        # (time, step_count) for steps/s
        self.rate = 0.0
        self.state, self.detail = "searching", ""
        self.cable = ""
        self.board_id = None                    # build ID the board reports
        self.tried = None                       # .sof (mtime, size, cable) last loaded by us
        self.program_req = threading.Event()

    # -- connection supervisor ----------------------------------------------
    def _set(self, state, detail=""):
        if (state, detail) != (self.state, self.detail):
            print(f"board: {state}" + (f" ({detail})" if detail else ""), flush=True)
        self.state, self.detail = state, detail

    def supervise(self):
        """Runs forever: find the board, load the bitstream if it needs it, and
        notice when it goes away."""
        while True:
            forced = self.program_req.is_set()
            with self.lock:
                try:
                    if forced:
                        self.program_req.clear()
                        self._program("requested from the web page", force=True)
                    elif self.state == "connected":
                        try:
                            self._status()
                        except LinkError as e:
                            self._lost(e)
                        else:
                            # A `make build` finished while we were connected.
                            want = build_id.sof_id()
                            if want is not None and want != self.board_id:
                                self.link.disconnect()
                                self._program(f"new fdtd2d.sof ({want:08x}, board has "
                                              f"{self.board_id:08x})")
                    else:
                        self._connect()
                except Exception as e:          # keep supervising whatever happens
                    traceback.print_exc()
                    self._set("error", f"{type(e).__name__}: {e}")
            wait = 2.0 if self.state in ("connected", "no-cable", "no-device") else 1.0
            if self.state in ("needs-program", "no-sof", "error"):
                wait = 3.0
            self.program_req.wait(wait)

    def _connect(self):
        try:
            self.link.connect()
            self.cable = self.link.cable
            st = self.link.status()
        except LinkError as e:
            if e.cable:
                self.cable = e.cable
            if e.kind == "nonode":
                self._program("no fdtd2d bitstream on the FPGA")
            elif e.kind in ("nocable", "nodevice"):
                self._set("no-cable" if e.kind == "nocable" else "no-device", str(e))
            else:
                self._set("error", str(e))
            return
        self.board_id = st["build_id"]
        want = build_id.sof_id()
        if st["magic"] != H.MAGIC or st["version"] != H.VERSION:
            why = f"board runs host-link version {st['version']}, server speaks {H.VERSION}"
        elif want is not None and st["build_id"] != want:
            why = f"board runs build {st['build_id']:08x}, fdtd2d.sof is {want:08x}"
        else:
            # Slot knowledge survives a reconnect if the frame counter shows
            # nobody else wrote to the board meanwhile (_status checks it).
            self.last = None
            self.tried = None                   # a later power cycle may load it again
            st = self._status()
            self._sync_mat()
            frames = self._src_frames(st["scene"])
            if frames:
                self._send(frames)
            self._set("connected", f"{self.cable}, build {st['build_id']:08x}")
            return
        self.link.disconnect()
        self._program(why)

    def _program(self, why, force=False):
        if not os.path.exists(SOF):
            self._set("no-sof", why)
            return
        if not self.cable:
            self._set("error", f"{why}; no cable known to program through")
            return
        sig = (os.path.getmtime(SOF), os.path.getsize(SOF), self.cable)
        if not force and not self.auto_program:
            self._set("needs-program", why)
            return
        if not force and self.tried == sig:
            # We loaded this exact file and the board still does not match:
            # do not loop; wait for a new .sof or the Program button.
            self._set("needs-program", f"{why} (even after loading fdtd2d.sof; rebuild it?)")
            return
        self.tried = sig
        self._set("programming", why)
        t = time.time()
        try:
            self.link.program(self.cable, SOF)
        except LinkError as e:
            self._set("error", str(e))
            return
        print(f"board: loaded {SOF} in {time.time() - t:.1f} s", flush=True)
        self.expect = None                      # fresh board: built-in maps again
        self.state = "searching"                # next pass connects to it
        self._connect()

    def _lost(self, e):
        try:
            self.link.disconnect()
        except LinkError:
            pass
        self._set("searching", f"lost the link: {e}")

    def request_program(self):
        if not os.path.exists(SOF):
            raise LinkError("output_files/fdtd2d.sof does not exist: run `make build`")
        self.program_req.set()
        return dict(ok=True)

    def _require(self):
        if self.state != "connected":
            raise LinkError(f"board not connected ({self.state}"
                            + (f": {self.detail}" if self.detail else "") + ")")

    def conn(self):
        sof = build_id.sof_id()
        src = None
        try:
            src = build_id.compute()
        except OSError:
            pass
        return dict(state=self.state, detail=self.detail, hint=HINTS.get(self.state, ""),
                    cable=self.cable, board_build=self.board_id, sof_build=sof, src_build=src,
                    sof_stale=sof is not None and src is not None and sof != src,
                    auto_program=self.auto_program)

    # -- link use (lock held) -----------------------------------------------
    def _status(self):
        st = self.link.status()
        if st["magic"] != H.MAGIC:
            raise LinkError(f"bad status word (magic {st['magic']:04x})", "lost")
        if self.expect is None or st["frames"] != self.expect & 0xFFFF:
            # First contact, or someone else (a reprogram, another host) touched it.
            fresh = st["frames"] == 0
            for s in range(N_SLOTS):
                m = scenes.SCENES[s].build()
                self.slot_words[s] = H.pack_words(m) if fresh else None
                self.slot_dims[s] = scenes.dims(m) if fresh else None
                self.slot_maps[s] = m if fresh else None
                self.slot_label[s] = scenes.SCENES[s].NAME + " (built in)" if fresh else "?"
            if fresh:
                self.wavelength = P.WAVELENGTH
                self.steer = 0.0
                self.over = {}
            self.src_sent = None                # resent on the next change (or connect)
            self.disp = None
            self.mat = None                     # the bitstream's reset table may be older
            self.expect = st["frames"]
        now = time.time()
        if self.last and now - self.last[0] > 0.2:
            self.rate = ((st["step_count"] - self.last[1]) & 0xFFFFFFFF) / (now - self.last[0])
            self.last = (now, st["step_count"])
        elif not self.last:
            self.last = (now, st["step_count"])
        return st

    def _mat_frames(self):
        """Frames that bring the board's material table up to params.py, or []."""
        want = [P.pack_mat(e) for e in P.material_table()]
        if self.mat == want:
            return []
        self.mat = want
        return H.mat_frames(P.material_table())

    def _sync_mat(self):
        """Load params.py's material table: a change there needs a server restart, no rebuild."""
        frames = self._mat_frames()
        if frames:
            self._send(frames)

    def _send(self, frames):
        self.link.send(frames)
        self.expect = (self.expect or 0) + len(frames)

    # -- sources --------------------------------------------------------------
    def _layout(self, slot):
        """(source blocks [(y0, y1)], densest eps_r on the map) of a slot, or
        (None, None) if its map is unknown. Uses params.py's material table,
        which _sync_mat keeps on the board."""
        m = self.slot_maps[slot]
        if m is None:
            return None, None
        key = (slot, id(m))
        if key not in self._layouts:
            table = P.material_table()
            src = [bool(e["src"]) for e in table]
            eps = [P.glass_eps_of(e) for e in table]
            blocks, start, emax = [], None, 1.0
            for y, row in enumerate(m):
                ids = set(row)
                emax = max([emax] + [eps[i] for i in ids])
                has = any(src[i] for i in ids)
                if has and start is None:
                    start = y
                elif not has and start is not None:
                    blocks.append((start, y - 1))
                    start = None
            if start is not None:
                blocks.append((start, len(m) - 1))
            self._layouts = {k: v for k, v in self._layouts.items() if k[0] != slot}
            self._layouts[key] = (blocks, emax)
        return self._layouts[key]

    def _block_lambda(self, b):
        o = self.over.get(b)
        return (o and o.get("wavelength")) or self.wavelength

    def _src_table(self, slot):
        """Source table entries for every row: the block settings, the global
        wavelength elsewhere, plus the steering slope."""
        lam = [self.wavelength] * P.MAX_NY
        ph = [0.0] * P.MAX_NY
        gain = [1.0] * P.MAX_NY
        for b in self._layout(slot)[0] or []:
            o = self.over.get(b)
            if o:
                for y in range(b[0], min(b[1] + 1, P.MAX_NY)):
                    lam[y], ph[y], gain[y] = self._block_lambda(b), o.get("phase", 0.0), o.get("gain", 1.0)
        return H.src_table(lam, [ph[y] + steer_phase(self.steer, lam[y]) * y for y in range(P.MAX_NY)], gain)

    def _dispersion(self, slot):
        """Dispersion check of every wavelength the slot's sources run at, in
        vacuum and in the densest glass on its map (never blocks anything)."""
        blocks, emax = self._layout(slot)
        lams = sorted({self._block_lambda(b) for b in blocks} if blocks else {self.wavelength})
        dims = self.slot_dims[slot] or (P.N, P.N)
        items = []
        for lam in lams:
            for eps in [1.0] + ([emax] if emax and emax > 1.0 else []):
                r = D.check(lam, eps, span=max(dims))
                items.append(dict(wavelength=lam, eps=round(eps, 3), cells=round(r["cells"], 2),
                                  error_pct=None if r["worst"] is None else round(r["worst"] * 100, 3),
                                  warn=r["warn"], msg=r["msg"]))
        return dict(threshold_pct=round(D.threshold() * 100, 3), S=P.S, ref_cells=D.WARN_REF_CELLS,
                    map_known=emax is not None, items=items,
                    warnings=[i["msg"] for i in items if i["warn"]])

    def _src_frames(self, slot):
        """Frames that bring the board's source table up to date for `slot`
        running (or []), and the dispersion report with it."""
        self.disp, self.disp_slot = self._dispersion(slot), slot
        if self.disp["warnings"] != self.disp_logged:
            self.disp_logged = self.disp["warnings"]
            for w in self.disp_logged:
                print(f"dispersion warning: {w}", file=sys.stderr)
        entries = self._src_table(slot)
        if entries == self.src_sent:
            return []
        self.src_sent = entries
        return H.src_frames(entries)

    def _sources(self, slot):
        blocks = self._layout(slot)[0]
        return None if blocks is None else [
            dict(y0=b[0], y1=b[1], wavelength=(self.over.get(b) or {}).get("wavelength"),
                 phase=(self.over.get(b) or {}).get("phase", 0.0), gain=(self.over.get(b) or {}).get("gain", 1.0),
                 effective=self._block_lambda(b))
            for b in blocks]

    def _guarded(self, fn):
        """Run fn under the lock while connected; a link failure drops the connection."""
        with self.lock:
            self._require()
            try:
                return fn()
            except LinkError as e:
                self._lost(e)
                raise

    def status(self):
        if self.state != "connected":           # no link traffic: the supervisor owns it
            return dict(connected=False, conn=self.conn())

        def run():
            st = self._status()
            if self.disp is None or self.disp_slot != st["scene"]:   # e.g. KEY1 swapped slots
                self.disp, self.disp_slot = self._dispersion(st["scene"]), st["scene"]
            st.update(connected=True, slots=self.slot_label, wavelength=self.wavelength, steer=self.steer,
                      sources=self._sources(st["scene"]), dispersion=self.disp,
                      steps_per_s=round(self.rate), link=self.link.info,
                      ddr=H.DDR_STATES[st["ddr_state"]] if st["ddr_state"] < len(H.DDR_STATES) else "?")
            return st
        try:
            st = self._guarded(run)
        except LinkError:
            return dict(connected=False, conn=self.conn())
        st["conn"] = self.conn()
        return st

    def snapshot(self):
        """Newest display frame: (header, bytes). JTAG moves ~23 Mbit/s, so a
        grid larger than 256 x 256 is read at half resolution unless
        --live-res says otherwise (512 x 512: ~11 frames/s full, ~40 half).
        A frame of another size than the last one comes back cut short; it is
        dropped and the next one is read at the size its header gave."""
        if not self.link.has_snap:
            raise LinkError("the bitstream on the board has no snapshot node")
        nx, ny = self.snap_dims
        half = self.live_res == "half" or (self.live_res == "auto" and nx * ny > 256 * 256)
        want = (nx // 2, ny // 2) if half else (nx, ny)
        hdr, body = self._guarded(lambda: self.link.frame(*want, half=half))
        got = (hdr["nx"], hdr["ny"])
        if got != want or hdr.get("half") != half:
            if hdr["magic"] == H.SNAP_MAGIC and hdr["nx"] and hdr["ny"]:
                self.snap_dims = (got[0] * 2, got[1] * 2) if hdr.get("half") else got
            return hdr, None
        return hdr, body

    def apply_scene(self, sid, prm, amp, mode):
        mod = scenes.by_id(sid)
        m = mod.build(**prm)
        words, dims = H.pack_words(m), scenes.dims(m)

        def run():
            st = self._status()
            cur = st["scene"]
            target = cur if mode == "edit" else (cur + 1) % N_SLOTS
            frames = H.upload_frames(target, m, old=self.slot_words[target],
                                     old_dims=self.slot_dims[target])
            n_map = len(frames)
            frames += self._mat_frames()
            frames.append(H.amp(target, amp))
            self.slot_words[target] = words
            self.slot_dims[target] = dims
            self.slot_maps[target] = m
            frames += self._src_frames(target)     # the new map's source blocks
            if mode != "edit":
                frames.append(H.scene(target, clear=(mode == "restart")))
            t = time.time()
            self._send(frames)
            self.slot_label[target] = f"{mod.NAME} ({dims[0]}x{dims[1]})"
            return dict(slot=target, map_words=n_map, frames=len(frames),
                        ms=round((time.time() - t) * 1000), warnings=self.disp["warnings"])
        return self._guarded(run)

    def settings(self, req):
        def run():
            st = self._status()
            frames = []
            running = int(req["slot"]) % N_SLOTS if "slot" in req else st["scene"]
            if "wavelength" in req:
                self.wavelength = clamp_wavelength(req["wavelength"])
            if "steer" in req:
                self.steer = max(-90.0, min(90.0, float(req["steer"])))
            if "block" in req:
                b = req["block"]
                key = (int(b["y0"]), int(b["y1"]))
                wl = b.get("wavelength")
                g = b.get("gain")
                o = dict(wavelength=None if wl in (None, "") else clamp_wavelength(wl),
                         phase=float(b.get("phase") or 0.0) % 360.0,
                         gain=1.0 if g in (None, "") else max(0.0, min(15.99, float(g))))
                if o["wavelength"] is None and o["phase"] == 0.0 and o["gain"] == 1.0:
                    self.over.pop(key, None)
                else:
                    self.over[key] = o
            if req.get("blocks_reset"):
                self.over = {}
            if "amp" in req:
                frames.append(H.amp(st["scene"], clamp_amp(req["amp"])))
            if "ctrl" in req:
                c = {**dict(override=st["override"], steps=st["steps"], pause=st["pause"],
                            bright=st["bright"]), **req["ctrl"]}
                frames.append(H.ctrl(bool(c["override"]), int(c["steps"]),
                                     bool(c["pause"]), bool(c["bright"])))
            if req.get("restart"):
                frames.append(H.clear())
            # Wavelength, steering, block settings or a slot swap: the table
            # follows (the swap and the table commit land between the same two passes).
            frames += self._src_frames(running)
            if "slot" in req:
                frames.append(H.scene(running, clear=bool(req.get("clear"))))
            self._send(frames)
            return dict(frames=len(frames), warnings=self.disp["warnings"])
        return self._guarded(run)


# ----------------------------------------------------------------------------
# Live view: snapshots read while somebody watches, streamed to the page
# ----------------------------------------------------------------------------
class Live:
    """Reads display frames at a steady rate while /api/live has viewers.

    Each frame is one byte per cell, {class[1:0], code[5:0]}; the page draws
    it through the palette from /api/scenes. Stream: messages of
    <u32 length><payload>, payload = <u8 kind = 3><u32 step><u8 slot>
    <u16 nx><u16 ny><nx * ny bytes>. Length 0 is a keepalive."""

    FRAME = 3

    def __init__(self, board, fps):
        self.board = board
        self.period = 1.0 / fps
        self.cond = threading.Condition()
        self.viewers = 0
        self.msg = (0, None)            # (seq, message)
        self.fps = 0.0
        self.drops = 0
        self.error = ""
        self.last_seq = None
        self.res = ""
        threading.Thread(target=self._run, name="live", daemon=True).start()

    # -- reader thread ----------------------------------------------------------
    def _run(self):
        times = collections.deque(maxlen=31)
        nxt = time.monotonic()
        while True:
            with self.cond:
                while self.viewers == 0:
                    self.fps = 0.0
                    times.clear()
                    self.cond.wait()
            if self.board.state != "connected" or not self.board.link.has_snap:
                self.error = "" if self.board.state != "connected" else \
                    "the bitstream on the board has no snapshot node"
                self.last_seq = None
                time.sleep(0.5)
                continue
            try:
                hdr, body = self.board.snapshot()
            except Exception as e:      # link trouble: the supervisor reconnects
                self.error = str(e)
                self.last_seq = None
                time.sleep(0.5)
                continue
            self.error = ""
            if hdr["magic"] != H.SNAP_MAGIC or hdr["busy"] or body is None or hdr["seq"] == self.last_seq:
                self.drops += 1         # size changed, or the request was not seen: try again
                self.last_seq = None
                continue
            self.last_seq = hdr["seq"]
            self.res = f"{hdr['nx']}x{hdr['ny']}" + (" (half res)" if hdr.get("half") else "")
            msg = struct.pack("<BIBHH", self.FRAME, hdr["step_count"], hdr["scene"],
                              hdr["nx"], hdr["ny"]) + body
            with self.cond:
                self.msg = (self.msg[0] + 1, msg)
                self.cond.notify_all()
            now = time.monotonic()
            times.append(now)
            if len(times) > 1:
                self.fps = (len(times) - 1) / (times[-1] - times[0])
            nxt = max(nxt + self.period, now - self.period)
            if nxt > now:
                time.sleep(nxt - now)

    # -- viewers ------------------------------------------------------------------
    def stream(self, write):
        """Feed one viewer until its connection drops."""
        with self.cond:
            self.viewers += 1
            self.cond.notify_all()
        seen = 0
        try:
            while True:
                with self.cond:
                    self.cond.wait_for(lambda: self.msg[0] != seen and self.msg[1], timeout=5)
                    out = None
                    if self.msg[0] != seen and self.msg[1]:
                        seen, out = self.msg
                write(struct.pack("<I", len(out)) + out if out else struct.pack("<I", 0))
        finally:
            with self.cond:
                self.viewers -= 1

    def stats(self):
        return dict(viewers=self.viewers, fps=round(self.fps, 1), drops=self.drops, error=self.error,
                    res=self.res)


def steer_phase(degrees, wavelength):
    """Per-row source phase step (degrees) that turns a column of sources' beam
    `degrees` off +x (+ toward larger y): sin(theta) = -dphi * lambda / (360 * d)
    for sources d rows apart, and dphi = d * the per-row step."""
    return -360.0 * math.sin(math.radians(degrees)) / wavelength


def clamp_wavelength(v):
    return max(4.0, min(256.0, float(v)))


def clamp_amp(v):
    return max(0, min((1 << 19) - 1, int(v)))


def scene_list():
    out = []
    for m in scenes.ALL:
        out.append(dict(id=scene_id(m), name=m.NAME, doc=(m.__doc__ or "").strip(),
                        amp=m.SRC_AMP, builtin=m in scenes.SCENES,
                        steerable=getattr(m, "STEERABLE", False),
                        params=[dict(name=k, default=d, min=lo, max=hi, doc=doc)
                                for k, (d, lo, hi, doc) in m.PARAMS.items()]))
    return out


# ----------------------------------------------------------------------------
# HTTP
# ----------------------------------------------------------------------------
def make_handler(board, live):
    page = open(os.path.join(HERE, "web", "index.html"), "rb").read()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            if not self.path.startswith("/api/status"):
                sys.stderr.write("%s %s\n" % (self.address_string(), fmt % args))

        def _json(self, obj, code=200):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _body(self):
            n = int(self.headers.get("Content-Length") or 0)
            return json.loads(self.rfile.read(n) or b"{}")

        def _guard(self, fn):
            try:
                self._json(fn())
            except (LinkError, OSError) as e:
                self._json(dict(error=f"board link: {e}"), 503)
            except (KeyError, ValueError, TypeError) as e:
                self._json(dict(error=f"bad request: {e}"), 400)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.end_headers()
                self.wfile.write(page)
            elif self.path == "/api/scenes":
                self._json(dict(scenes=scene_list(), n_slots=N_SLOTS,
                                default_wavelength=P.WAVELENGTH, grid=P.N,
                                palette=P.snap_palette()))
            elif self.path == "/api/status":
                self._guard(lambda: {**board.status(), "live": live.stats()})
            elif self.path == "/api/live":
                self.send_response(200)
                self.send_header("Content-Type", "application/octet-stream")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()

                def write(data):
                    self.wfile.write(data)
                    self.wfile.flush()
                try:
                    live.stream(write)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_error(404)

        def do_POST(self):
            if self.path == "/api/preview":
                def preview():
                    req = self._body()
                    m = scenes.by_id(req["scene"]).build(**req.get("params", {}))
                    ids = bytes(v for row in m for v in row)
                    nx, ny = scenes.dims(m)
                    return dict(ids=base64.b64encode(ids).decode(), nx=nx, ny=ny)
                self._guard(preview)
            elif self.path == "/api/apply":
                def apply():
                    req = self._body()
                    mode = req.get("mode", "swap")
                    if mode not in ("swap", "restart", "edit"):
                        raise ValueError(f"mode {mode}")
                    return board.apply_scene(req["scene"], req.get("params", {}),
                                             clamp_amp(req.get("amp", 24576)), mode)
                self._guard(apply)
            elif self.path == "/api/settings":
                self._guard(lambda: board.settings(self._body()))
            elif self.path == "/api/program":
                self._guard(board.request_program)
            else:
                self.send_error(404)

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--dry-run", action="store_true", help="no board: simulate the link")
    ap.add_argument("--no-program", action="store_true",
                    help="never load the .sof on its own (the page still offers a button)")
    ap.add_argument("--live-fps", type=float, default=30.0,
                    help="live view frame rate while a page is open (JTAG allows up to ~40 at 256 x 256)")
    ap.add_argument("--live-res", choices=("auto", "full", "half"), default="auto",
                    help="live view resolution: auto reads grids larger than 256 x 256 at half "
                         "resolution (JTAG: 512 x 512 runs ~11 frames/s full, ~40 half)")
    a = ap.parse_args()
    link = DryLink() if a.dry_run else JtagLink()
    board = Board(link, auto_program=not a.no_program, live_res=a.live_res)
    threading.Thread(target=board.supervise, name="supervisor", daemon=True).start()
    live = Live(board, a.live_fps)
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(board, live))
    print(f"fdtd2d control: http://{a.host}:{a.port}/  ({link.info if a.dry_run else 'JTAG'})",
          flush=True)
    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)   # kill/systemd: clean up like Ctrl-C
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        link.close()


if __name__ == "__main__":
    main()

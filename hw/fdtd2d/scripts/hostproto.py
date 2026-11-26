"""Host link frames (see rtl/host_if.sv for the hardware side).

A frame is FRAME_W bits, shifted LSB first into the Virtual JTAG data register:
  [3:0] op, [31:4] addr, [287:32] data
Frames are plain Python ints here; the same encoder feeds the board
(tools/fdtd2d-server via host_jtag.tcl) and the Verilator test (events file),
and decode() drives the reference model, so `make test-live` checks the
encoding end to end.
"""
import params as P

FRAME_W = 288
STATUS_W = 168
MAGIC = 0xFD2D
VERSION = 7            # host-link protocol (rtl/host_if.sv host_pkg::VERSION); 4 adds rtl/snap.sv, 5 the material table,
                       # 6 PHASE_ROW, 7 grids in DDR: per-slot DIMS, 28-bit addresses, display-frame snapshots
SYNC = 0xB5E7          # starts the frames in every scan (rtl/host_if.sv)
SYNC_W = 16
PAD_W = 32             # trailing zeros: push the last frame through the hub's TDI delay

OP_NOP, OP_MAP, OP_REG = 0, 1, 2
REG_SCENE, REG_CLEAR, REG_PHASE_INC, REG_CTRL, REG_MAT_COMMIT, REG_PHASE_ROW, REG_AMP, REG_MAT, REG_DIMS = \
    0, 1, 2, 3, 4, 5, 16, 32, 48
MAX_SLOTS = 8
SLOT_SHIFT = 13            # map write address: {slot, word}, word < MAX_CELLS / MAP_CELLS

STEPS_MODES = (1, 4, 32, 0)    # CTRL[2:1] -> steps per video frame (0 = unlimited)


def frame(op, addr, data=0):
    assert 0 <= addr < (1 << 28) and 0 <= data < (1 << 256)
    return op | (addr << 4) | (data << 32)


def decode(f):
    return f & 0xF, (f >> 4) & 0xFFFFFFF, f >> 32


def reg(index, value):
    return frame(OP_REG, index, value)


def scene(slot, clear=False):
    return reg(REG_SCENE, slot | (int(clear) << 8))


def clear():
    return reg(REG_CLEAR, 1)


def amp(slot, value):
    return reg(REG_AMP + slot, value)


def dims(slot, nx, ny):
    """Grid size of a slot. Switching the running grid to a different size clears the fields."""
    P.check_dims(nx, ny)
    return reg(REG_DIMS + slot, nx | (ny << 16))


def phase_inc_for(wavelength):
    """Phase step per time step for a source wavelength in cells (period = wavelength / S steps)."""
    return round(2**32 * P.S / wavelength) & 0xFFFFFFFF


def phase_inc(wavelength):
    return reg(REG_PHASE_INC, phase_inc_for(wavelength))


def phase_row_for(degrees):
    """Per-row phase offset for a source phase step of `degrees` between adjacent grid rows."""
    return round(2**32 * degrees / 360) & 0xFFFFFFFF


def phase_row(degrees):
    """REG_PHASE_ROW frame: row y's source runs `degrees` * y ahead (0 = all rows in phase)."""
    return reg(REG_PHASE_ROW, phase_row_for(degrees))


def ctrl(override=True, steps=32, pause=False, bright=False):
    mode = STEPS_MODES.index(steps)
    return reg(REG_CTRL, int(override) | (mode << 1) | (int(pause) << 3) | (int(bright) << 4))


def mat_frames(table):
    """Replace the whole material table: 16 entries into the back bank, then commit.

    `table` is params.material_table()-style (16 dicts). The board swaps banks
    between time steps, so the running scene never sees half a table. Send the
    full table every time: the back bank holds whatever the table was two
    commits ago."""
    assert len(table) == 16
    return [reg(REG_MAT + i, P.pack_mat(e)) for i, e in enumerate(table)] + [reg(REG_MAT_COMMIT, 1)]


def pack_words(m):
    """ny x nx map of 4-bit IDs -> map words of MAP_CELLS cells, raster order
    (cell i of word w = flat cell w * 64 + i, cell 0 in the low bits)."""
    flat = [c for row in m for c in row]
    assert len(flat) % P.MAP_CELLS == 0
    out = []
    for w in range(len(flat) // P.MAP_CELLS):
        v = 0
        for i in range(P.MAP_CELLS):
            v |= flat[w * P.MAP_CELLS + i] << (4 * i)
        out.append(v)
    return out


def map_frames(slot, words, old=None):
    """Map-write frames for one slot; with `old` (the slot's current words) only changed words."""
    return [frame(OP_MAP, (slot << SLOT_SHIFT) | w, v)
            for w, v in enumerate(words) if old is None or w >= len(old) or old[w] != v]


def upload_frames(slot, m, old=None, old_dims=None):
    """DIMS (if the size changes) + map frames: everything to put map m into a slot."""
    nx, ny = len(m[0]), len(m)
    pre = [] if old_dims == (nx, ny) else [dims(slot, nx, ny)]
    return pre + map_frames(slot, pack_words(m), old=old if old_dims == (nx, ny) else None)


def to_hex(f):
    return f"{f:0{FRAME_W // 4}x}"


def scan_bits(n_frames):
    return SYNC_W + n_frames * FRAME_W + PAD_W


def scan_value(frames):
    """One DR scan for a list of frames: SYNC, the frames (first one shifted first), zero padding."""
    v = SYNC
    for i, f in enumerate(frames):
        v |= f << (SYNC_W + i * FRAME_W)
    return v


def stream_hex(frames):
    """scan_value() as the hex string device_virtual_dr_shift takes (scan_bits() long)."""
    return f"{scan_value(frames):0{scan_bits(len(frames)) // 4}x}"


def decode_status(v):
    gray = (v >> 32) & 0xFFFFFFFF
    steps = 0
    while gray:            # Gray -> binary
        steps ^= gray
        gray >>= 1
    c = (v >> 72) & 0xFF
    d = (v >> 136) & 0xFFFF
    return dict(magic=v & 0xFFFF, frames=(v >> 16) & 0xFFFF, applied=(v >> 96) & 0xFF,
                step_count=steps,
                scene=(v >> 64) & 0xFF, ctrl=c, n_slots=(v >> 80) & 0xFF, version=(v >> 88) & 0xFF,
                override=bool(c & 1), steps=STEPS_MODES[(c >> 1) & 3],
                pause=bool(c & 8), bright=bool(c & 16),
                build_id=(v >> 104) & 0xFFFFFFFF,
                ddr_state=d & 0xF, ddr_ok=bool(d & 0x10), maps_loaded=bool(d & 0x20),
                ddr_retries=(d >> 8) & 0xFF)


DDR_STATES = ("probe write", "probe wait", "probe read", "probe check", "load maps", "idle", "pass", "guard")


# --- Live snapshots: the second Virtual JTAG node (rtl/snap.sv) ---------------
# The core writes a display frame (1 byte per cell: {class[1:0], code[5:0]},
# params.snap_code) to DDR on every pass. A REQ scan (IR 2) pins the newest
# finished frame; a READ scan (IR 1) then shifts out a 256-bit header and the
# frame, 32 cells per 256-bit word. Nothing waits for the core. JTAG moves
# ~23 Mbit/s, so a 512 x 512 frame (2.1 Mbit) takes ~91 ms; IR 3 asks for
# the frame at half resolution instead (a quarter of the bits).
SNAP_MAGIC = 0xF1D6
SNAP_IR_READ, SNAP_IR_REQ, SNAP_IR_REQ_HALF = 1, 2, 3   # REQ_HALF: every 2nd cell of every 2nd row
SNAP_WORD_W = 256
SNAP_WORD_BYTES = SNAP_WORD_W // 8
SNAP_REQ_BITS = 64


def snap_read_bits(nx, ny):
    """Length of the READ scan for an nx x ny frame: header word + the frame."""
    return SNAP_WORD_W + nx * ny * 8


def decode_snap_header(v):
    """The 256-bit header word that a READ scan captures (int, bit 0 first)."""
    return dict(magic=v & 0xFFFF, seq=(v >> 16) & 0xFF, busy=bool(v >> 24 & 1),
                half=bool(v >> 25 & 1), step_count=(v >> 32) & 0xFFFFFFFF,
                scene=(v >> 64) & 0xFF, map_writes=(v >> 72) & 0xFF, version=(v >> 80) & 0xFF,
                nx=(v >> 96) & 0xFFFF, ny=(v >> 112) & 0xFFFF)


def split_snapshot(raw):
    """READ scan result as little-endian bytes -> (header dict, frame bytes).

    Byte y * nx + x is cell (x, y): class in bits 7:6, the 6-bit code in 5:0.
    At half resolution (header "half") nx and ny are already halved and cell
    (x, y) is grid cell (2x, 2y)."""
    hdr = decode_snap_header(int.from_bytes(raw[:SNAP_WORD_BYTES], "little"))
    body = raw[SNAP_WORD_BYTES:SNAP_WORD_BYTES + hdr["nx"] * hdr["ny"]]
    return hdr, body

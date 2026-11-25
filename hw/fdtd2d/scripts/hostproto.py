"""Host link frames (see rtl/host_if.sv for the hardware side).

A frame is FRAME_W bits, shifted LSB first into the Virtual JTAG data register:
  [3:0] op, [15:4] addr, [271:16] data
Frames are plain Python ints here; the same encoder feeds the board
(tools/fdtd2d-server via host_jtag.tcl) and the Verilator test (events file),
and decode() drives the reference model, so `make test-live` checks the
encoding end to end.
"""
import params as P

FRAME_W = 272
STATUS_W = 136
MAGIC = 0xFD2D
VERSION = 6            # host-link protocol (rtl/host_if.sv host_pkg::VERSION); 4 adds rtl/snap.sv, 5 the material table, 6 PHASE_ROW
SYNC = 0xB5E7          # starts the frames in every scan (rtl/host_if.sv)
SYNC_W = 16
PAD_W = 32             # trailing zeros: push the last frame through the hub's TDI delay

OP_NOP, OP_MAP, OP_REG = 0, 1, 2
REG_SCENE, REG_CLEAR, REG_PHASE_INC, REG_CTRL, REG_MAT_COMMIT, REG_PHASE_ROW, REG_AMP, REG_MAT = 0, 1, 2, 3, 4, 5, 16, 32

STEPS_MODES = (1, 4, 32, 0)    # CTRL[2:1] -> steps per video frame (0 = unlimited)


def frame(op, addr, data=0):
    assert 0 <= addr < (1 << 12) and 0 <= data < (1 << 256)
    return op | (addr << 4) | (data << 16)


def decode(f):
    return f & 0xF, (f >> 4) & 0xFFF, f >> 16


def reg(index, value):
    return frame(OP_REG, index, value)


def scene(slot, clear=False):
    return reg(REG_SCENE, slot | (int(clear) << 8))


def clear():
    return reg(REG_CLEAR, 1)


def amp(slot, value):
    return reg(REG_AMP + slot, value)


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
    """N x N map of 4-bit IDs -> WORDS ints, lane l of word w = cell w*LANES + l (lane 0 = LSBs)."""
    flat = [m[y][x] for y in range(P.N) for x in range(P.N)]
    out = []
    for w in range(P.WORDS):
        v = 0
        for l in range(P.LANES):
            v |= flat[w * P.LANES + l] << (4 * l)
        out.append(v)
    return out


def map_frames(slot, words, old=None):
    """Map-write frames for one slot; with `old` (the slot's current words) only changed words."""
    return [frame(OP_MAP, (slot << 10) | w, v)
            for w, v in enumerate(words) if old is None or old[w] != v]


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
    return dict(magic=v & 0xFFFF, frames=(v >> 16) & 0xFFFF, applied=(v >> 96) & 0xFF,
                step_count=steps,
                scene=(v >> 64) & 0xFF, ctrl=c, n_slots=(v >> 80) & 0xFF, version=(v >> 88) & 0xFF,
                override=bool(c & 1), steps=STEPS_MODES[(c >> 1) & 3],
                pause=bool(c & 8), bright=bool(c & 16),
                build_id=(v >> 104) & 0xFFFFFFFF)


# --- Live snapshots: the second Virtual JTAG node (rtl/snap.sv) ---------------
SNAP_MAGIC = 0xF1D5
SNAP_IR_READ, SNAP_IR_FIELD, SNAP_IR_CLASS = 1, 2, 3
SNAP_WORD_W = 384              # one snapshot word: 64 cells x 6-bit code, or 64 x 2-bit class
SNAP_WORDS = P.WORDS
SNAP_READ_BITS = SNAP_WORD_W * (1 + SNAP_WORDS)    # header word, then the snapshot
SNAP_WORD_BYTES = SNAP_WORD_W // 8


def decode_snap_header(v):
    """The 384-bit header word that a READ scan captures (int, bit 0 first)."""
    return dict(magic=v & 0xFFFF, seq=(v >> 16) & 0xFF, busy=bool(v >> 24 & 1),
                mode="class" if v >> 25 & 1 else "field", step_count=(v >> 32) & 0xFFFFFFFF,
                scene=(v >> 64) & 0xFF, map_writes=(v >> 72) & 0xFF, version=(v >> 80) & 0xFF)


def split_snapshot(raw):
    """READ scan result as little-endian bytes -> (header dict, payload bytes).

    Field payload: 64 cells x 6 bits per word, LSB first (49152 bytes, the
    words back to back). Class payload: the low 128 bits of each word, 64 cells
    x 2 bits (16384 bytes). Cell p = word * 64 + lane is grid row p // 256,
    column p % 256."""
    hdr = decode_snap_header(int.from_bytes(raw[:SNAP_WORD_BYTES], "little"))
    body = raw[SNAP_WORD_BYTES:SNAP_WORD_BYTES * (1 + SNAP_WORDS)]
    if hdr["mode"] == "class":
        body = b"".join(body[i:i + 16] for i in range(0, len(body), SNAP_WORD_BYTES))
    return hdr, body

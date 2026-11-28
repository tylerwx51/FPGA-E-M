"""Shared constants for the 2D TMz FDTD design.

Everything the RTL hard-codes or loads from a .hex file is defined here, so the
table generator, the NumPy reference model and the RTL agree on one source.
"""
import math

# --- Grid -------------------------------------------------------------------
# Grids live in the HPS DDR3 (rtl/fdtd_core.sv streams them through the step
# engines), so the size is a per-slot setting rather than a constant. N is the
# default size of a scene; every slot has its own NX x NY.
N = 256                    # default grid is N x N, indexed [y][x] (row, column)
MAX_NX = 512               # widest row the engines' line buffers hold
MAX_NY = 704               # tallest grid that still fits the 720-line screen
NX_STEP = 64               # NX must be a multiple of this (one map word); NY even
MIN_NX = 128               # the shared source generator needs >= 64 words per row

# --- Parallelism ------------------------------------------------------------
# NENG step engines in a chain, each LANES cells wide: one trip through DDR
# runs up to NENG time steps (engines past the requested count pass the data
# through unchanged). 3 multipliers per cell -> 1.5 DSP blocks per lane.
LANES = 2                  # cells per clock per engine
NENG = 32                  # chained step engines = time steps per DDR pass
MAP_CELLS = 64             # cells per material map word (256 bits, one DDR beat)

# --- DDR layout (byte addresses as the FPGA-to-SDRAM bridge sees them) ---------
DDR_BASE = 0x2000_0000     # 512 MB up: clear of U-Boot (relocated to the top of RAM)
FIELD_OFF = 0x000_0000     # fields: 8 bytes per cell {4'b0, Hy, Hx, Ez}, raster order
MAP_OFF = 0x040_0000       # map slot s at MAP_OFF + s * MAP_STRIDE, 4 bits per cell
MAP_STRIDE = 0x4_0000
DISP_OFF = 0x060_0000      # display frames: 4 buffers, 1 byte {cls, code} per cell
DISP_STRIDE = 0x8_0000
DISP_BUFS = 4
MAX_CELLS = MAX_NX * 1024  # what each region is sized for
assert MAX_CELLS * 8 <= MAP_OFF - FIELD_OFF and MAX_CELLS // 2 <= MAP_STRIDE
assert MAX_CELLS <= DISP_STRIDE


def check_dims(nx, ny):
    assert MIN_NX <= nx <= MAX_NX and nx % NX_STEP == 0, nx
    assert 2 <= ny <= MAX_NY and ny % 2 == 0, ny


def disp_scale(nx, ny):
    """Pixels per cell on the 1280x720 screen (rtl/video.sv)."""
    return 2 if 2 * nx <= 1280 and 2 * ny <= 704 else 1

# --- Fixed point ------------------------------------------------------------
FIELD_W = 20               # Ez, Hx, Hy: signed 20-bit
ACC_FRAC = 17              # update accumulator: field * 2^17
K_FRAC = 18                # loss / dielectric coefficient: 1.0 == 1 << 18 (all are < 0.5)
K_W = 18                   # coefficient: signed 18-bit (DSP "two independent 18x18" mode)
OP_W = 18                  # multiplier data operand: signed 18-bit, saturated (2 multipliers per DSP block)

# --- Physics ----------------------------------------------------------------
S = 0.5                    # Courant number c*dt/dx (2D stability limit is 1/sqrt(2))
WAVELENGTH = 16            # cells per wavelength of the source
PERIOD = WAVELENGTH / S    # time steps per source period (32)

# --- Source waveform --------------------------------------------------------
SINE_BITS = 10             # sine table has 1 << SINE_BITS entries
SINE_ONE = 1 << 16         # table full scale (signed 18-bit)
RAMP_LEN = 256             # raised-cosine ramp-up length in time steps
RAMP_ONE = 1 << 16
PHASE_INC = round(2**32 / PERIOD)   # phase accumulator step per time step
# The source amplitude is per scene: SRC_AMP in each scenes/*.py module.

# Source table (rtl/fdtd_srcgen.sv): every grid row y has its own phase step
# inc[y] (frequency), phase offset off[y] and gain[y] (amplitude, on top of the
# slot's). Its source cells run at phase acc[y] + off[y] * 2^16, where acc[y]
# starts at 0 on a clear and gains inc[y] every time step, so a frequency
# change continues the wave without a jump. Two banks like the material
# table: the host fills the back one, then commits.
SRC_ROWS = 1024            # table rows (>= MAX_NY), 4 per 256-bit word
SRC_PER_WORD = 4
SRC_WORDS = SRC_ROWS // SRC_PER_WORD
assert SRC_ROWS >= MAX_NY and SRC_ROWS & (SRC_ROWS - 1) == 0
SRC_GAIN_FRAC = 12         # gain: unsigned 16-bit, 1.0 == 1 << 12 (up to x16)
SRC_GAIN_ONE = 1 << SRC_GAIN_FRAC


def pack_src(inc, off, gain=SRC_GAIN_ONE):
    """One source table entry, 64 bits: [31:0] phase step, [47:32] phase
    offset (the top 16 bits of a 32-bit phase), [63:48] gain."""
    return (inc & 0xFFFFFFFF) | ((off & 0xFFFF) << 32) | ((gain & 0xFFFF) << 48)


def src_word(entries):
    """SRC_PER_WORD (inc, off, gain) entries -> one 256-bit table word, row 4w + i at bits [64i +: 64]."""
    assert len(entries) == SRC_PER_WORD
    return sum(pack_src(*e) << (64 * k) for k, e in enumerate(entries))


def glass_eps_of(e):
    """eps_r of a material_table() entry: 1 unless it is a lossless dielectric
    (ke holds m = (1 - 1/eps_r) / 2, see material_table)."""
    if e["lossy"] or e["pec"] or e["ke"] == 0:
        return 1.0
    m = e["ke"] / (1 << K_FRAC)
    return 1.0 / (1.0 - 2.0 * m)

# --- Display ----------------------------------------------------------------
DISP_SHIFT = (8, 6)        # round(Ez / 2^shift) -> 8-bit display value; (SW3=0, SW3=1)

# --- Materials (4-bit IDs) --------------------------------------------------
ID_VACUUM = 0
ID_PEC = 1
ID_SOURCE = 2              # vacuum + soft-source flag
ID_GLASS0 = 3              # 3..6: glass filling 1/4, 1/2, 3/4, all of the cell
GLASS_LEVELS = 4
ID_GLASS = ID_GLASS0 + GLASS_LEVELS - 1   # 6: solid glass, eps_r = GLASS_EPS
ID_ABS0 = ID_GLASS0 + GLASS_LEVELS        # 7..15: 9 graded absorber levels
ABS_LEVELS = 9
ABS_CELLS = 24             # absorber thickness in cells (2-3 cells per level)
ABS_GMAX = 0.25            # max sigma*dt/(2*eps0) at the outer edge
ABS_ORDER = 3              # polynomial grading
assert ID_ABS0 + ABS_LEVELS == 16, "material IDs must fill exactly 4 bits"

# Fiber core permittivity: n = 1.5 glass in vacuum (10.7 cells per wavelength in
# the core). Real fiber has an index step under 1% to its cladding; the bigger
# step here keeps the guided mode a few cells wide so it fits a 256-cell grid.
GLASS_EPS = 2.25

# Curved glass edges are anti-aliased: a cell the surface cuts through gets the
# glass level nearest the fraction of its area that lies inside. Ez is normal to
# the grid plane, so it runs parallel to every glass surface. For a field
# parallel to an interface, the right average is plain area-weighted eps, so a
# cell that is fraction f glass gets eps_r = 1 + f * (GLASS_EPS - 1). Cells at
# least half full draw with the glass tint, so the outline you see is the
# 50% contour.


def glass_eps(level):
    """Effective eps_r of glass level 1..GLASS_LEVELS (fill fraction level / GLASS_LEVELS)."""
    return 1 + (GLASS_EPS - 1) * level / GLASS_LEVELS


def glass_id(frac):
    """Fill fraction in [0, 1] -> ID_VACUUM or the nearest graded glass ID."""
    lvl = int(min(max(frac, 0.0), 1.0) * GLASS_LEVELS + 0.5)
    return ID_VACUUM if lvl == 0 else ID_GLASS0 + lvl - 1

# Display classes stored next to the 8-bit field value
CLASS_FIELD, CLASS_PEC, CLASS_ABSORBER, CLASS_GLASS = 0, 1, 2, 3
GLASS_FLOOR = (0x10, 0x30, 0x2C)   # glass cells draw at least this bright (per channel)

# --- Scenes ------------------------------------------------------------------
# Scene layouts live in scenes/ (one module each); scenes.SCENES sets the order.


def qk(x):
    """Real coefficient in [0, 0.5) -> signed K_W-bit fixed point (positive)."""
    v = round(x * (1 << K_FRAC))
    assert 0 <= v < (1 << (K_W - 1)), x
    return v


def material_table():
    """16 entries of dict(kh, ke, lossy, pec, src, cls).

    This is the table the bitstream loads at reset (gen/mat_lut ROM). The host
    can replace it at run time over JTAG (hostproto.mat_frames), so changing a
    coefficient here needs neither a fit nor even a rebuild to try it out.

    With S = 0.5 the standard update coefficients collapse to one multiply each:
      matched loss g = sigma*dt/(2 eps0), k = 1 - Ca = 2g/(1+g):
        Hx' = Hx - dEz/2 - k*(Hx - dEz/4)          (Da = 1-k, Db = (1+Da)/4)
        Ez' = Ez + curl/2 - k*(Ez + curl/4)         (same for E)
      dielectric eps_r, m = (1 - 1/eps_r)/2:
        Ez' = Ez + curl/2 - m*curl                  (Cb = S/eps_r)
      PEC: Ez' = 0.
    Vacuum is k = m = 0: a pure shift-and-add, no multiply needed.
    kh is the H-update k, ke is the E-update k or m, lossy selects which.
    """
    t = [None] * 16
    t[ID_VACUUM] = dict(kh=0, ke=0, lossy=1, pec=0, src=0, cls=CLASS_FIELD)
    t[ID_PEC] = dict(kh=0, ke=0, lossy=1, pec=1, src=0, cls=CLASS_PEC)
    t[ID_SOURCE] = dict(kh=0, ke=0, lossy=1, pec=0, src=1, cls=CLASS_FIELD)
    for lvl in range(1, GLASS_LEVELS + 1):
        cls = CLASS_GLASS if 2 * lvl >= GLASS_LEVELS else CLASS_FIELD
        t[ID_GLASS0 + lvl - 1] = dict(kh=0, ke=qk((1 - 1 / glass_eps(lvl)) / 2), lossy=0, pec=0, src=0, cls=cls)
    for lvl in range(1, ABS_LEVELS + 1):
        g = ABS_GMAX * (lvl / ABS_LEVELS) ** ABS_ORDER
        k = qk(2 * g / (1 + g))
        t[ID_ABS0 + lvl - 1] = dict(kh=k, ke=k, lossy=1, pec=0, src=0, cls=CLASS_ABSORBER)
    return t


MAT_W = 41                 # packed entry: {cls[1:0], src, pec, lossy, kh[17:0], ke[17:0]}


def pack_mat(e):
    """material_table() entry -> MAT_W-bit word (gen/mat_lut ROM, REG_MAT frames)."""
    return ((e["cls"] << 39) | (e["src"] << 38) | (e["pec"] << 37) | (e["lossy"] << 36)
            | (e["kh"] << 18) | e["ke"])


def unpack_mat(w):
    """Inverse of pack_mat."""
    return dict(kh=(w >> 18) & 0x3FFFF, ke=w & 0x3FFFF, lossy=(w >> 36) & 1, pec=(w >> 37) & 1,
                src=(w >> 38) & 1, cls=(w >> 39) & 3)


def absorber_level(x, y, nx, ny):
    """Graded absorber level 1..ABS_LEVELS at cell (x, y), or 0 inside the frame."""
    d = min(x, y, nx - 1 - x, ny - 1 - y)     # distance to the nearest edge
    if d >= ABS_CELLS:
        return 0
    lvl = -(-(ABS_CELLS - d) * ABS_LEVELS // ABS_CELLS)   # integer ceil
    return min(lvl, ABS_LEVELS)


def background(x, y, nx, ny):
    """Default cell ID: vacuum inside the graded absorber frame. The map loader
    (rtl/fdtd_core.sv) computes this itself, so the built-in maps only store
    what differs from it (gen_tables.rle_encode)."""
    lvl = absorber_level(x, y, nx, ny)
    return ID_ABS0 + lvl - 1 if lvl else ID_VACUUM


def absorber_box(nx=N, ny=None):
    """ny x nx map of vacuum inside the graded absorber frame; scenes draw on it."""
    ny = nx if ny is None else ny
    return [[background(x, y, nx, ny) for x in range(nx)] for y in range(ny)]


def abs_depth_table():
    """Absorber ID by distance to the edge, d = 0 .. ABS_CELLS-1 (the loader's table)."""
    return [ID_ABS0 + absorber_level(d, d, 2 * ABS_CELLS + 2, 2 * ABS_CELLS + 2) - 1
            for d in range(ABS_CELLS)]


def sine_table():
    n = 1 << SINE_BITS
    return [round(SINE_ONE * math.sin(2 * math.pi * i / n)) for i in range(n)]


def ramp_table():
    return [round(RAMP_ONE * 0.5 * (1 - math.cos(math.pi * i / (RAMP_LEN - 1))))
            for i in range(RAMP_LEN)]


def _ramp3(t, c1, c2, c3):
    # piecewise-linear black -> c1 -> c2 -> c3 over t in [0, 1]
    pts = [(0, (0, 0, 0)), (0.45, c1), (0.8, c2), (1.0, c3)]
    for (t0, a), (t1, b) in zip(pts, pts[1:]):
        if t <= t1:
            u = (t - t0) / (t1 - t0)
            return tuple(round(a[i] + (b[i] - a[i]) * u) for i in range(3))
    return c3


def field_colour(t, negative):
    """Colour at brightness t in [0, 1] (t = sqrt(|v| / 127)), either sign."""
    if negative:
        return _ramp3(t, (10, 40, 210), (0, 200, 255), (230, 255, 255))
    return _ramp3(t, (200, 20, 10), (255, 190, 0), (255, 255, 230))


def colormap():
    """256 RGB entries indexed by the 8-bit two's-complement display value.

    Zero is black; positive goes black -> red -> yellow -> white, negative goes
    black -> blue -> cyan -> white. A sqrt curve lifts the weak diffracted waves.
    """
    out = []
    for i in range(256):
        v = i - 256 if i >= 128 else i
        out.append(field_colour(math.sqrt(min(abs(v), 127) / 127), v < 0))
    return out


def class_colour(rgb, cls):
    """The video block's per-class rule (rtl/video.sv) applied to a field colour."""
    if cls == CLASS_PEC:
        return (176, 176, 176)
    if cls == CLASS_ABSORBER:
        return tuple(c >> 1 for c in rgb)
    if cls == CLASS_GLASS:
        return tuple(max(c, f) for c, f in zip(rgb, GLASS_FLOOR))
    return rgb


# --- Live snapshots (rtl/snap.sv) ---------------------------------------------
# The host reads the field back as 6-bit codes, companded in the colormap's own
# sqrt space: code = sign * round(31 * sqrt(|v| / 127)), so the weak waves the
# colormap lifts keep their levels (|v| = 1, 2, 3 all get distinct codes).
SNAP_CODE_BITS = 6
SNAP_CODE_MAX = 31


def snap_code(v):
    """8-bit two's-complement display value -> 6-bit two's-complement code."""
    v = v - 256 if v >= 128 else v
    c = round(SNAP_CODE_MAX * math.sqrt(min(abs(v), 127) / 127))
    return (-c if v < 0 else c) & ((1 << SNAP_CODE_BITS) - 1)


def snap_palette():
    """256 RGB entries indexed by {class[1:0], code[5:0]}: how the host draws a snapshot."""
    out = []
    for cls in range(4):
        for code in range(64):
            c = code - 64 if code >= 32 else code
            t = min(abs(c), SNAP_CODE_MAX) / SNAP_CODE_MAX
            out.append(class_colour(field_colour(t, c < 0), cls))
    return out

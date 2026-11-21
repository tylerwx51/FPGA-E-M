"""Shared constants for the 2D TMz FDTD design.

Everything the RTL hard-codes or loads from a .hex file is defined here, so the
table generator, the NumPy reference model and the RTL agree on one source.
"""
import math

# --- Grid -------------------------------------------------------------------
N = 256                    # grid is N x N, indexed [y][x] (row, column)

# --- Parallelism ------------------------------------------------------------
LANES = 64                 # cells updated per clock (one 1280-bit word per field)
WORDS = N * N // LANES     # 1024 words per field
WPR = N // LANES           # words per grid row (4)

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
SRC_AMP = 32768            # f(t) peak per step, in field LSBs (peak |Ez| ~80k of 524k full scale)

# --- Display ----------------------------------------------------------------
DISP_SHIFT = (8, 6)        # round(Ez / 2^shift) -> 8-bit display value; (SW3=0, SW3=1)

# --- Materials (4-bit IDs) --------------------------------------------------
ID_VACUUM = 0
ID_PEC = 1
ID_SOURCE = 2              # vacuum + soft-source flag
ID_GLASS = 3               # eps_r = 2.25 (unused by the double slit; kept for experiments)
ID_ABS0 = 4                # 4..15: 12 graded absorber levels
ABS_LEVELS = 12
ABS_CELLS = 24             # absorber thickness in cells (2 cells per level)
ABS_GMAX = 0.25            # max sigma*dt/(2*eps0) at the outer edge
ABS_ORDER = 3              # polynomial grading

# Display classes stored next to the 8-bit field value
CLASS_FIELD, CLASS_PEC, CLASS_ABSORBER, CLASS_SOURCE = 0, 1, 2, 3

# --- Double slit geometry ---------------------------------------------------
SRC_X = 40                 # vertical line source at this column
WALL_X0, WALL_X1 = 90, 94  # PEC wall columns [x0, x1)
SLIT_W = 6                 # slit opening in cells
SLIT_CENTERS = (108, 148)  # slit centre rows (separation 40 cells = 2.5 wavelengths)


def qk(x):
    """Real coefficient in [0, 0.5) -> signed K_W-bit fixed point (positive)."""
    v = round(x * (1 << K_FRAC))
    assert 0 <= v < (1 << (K_W - 1)), x
    return v


def material_table():
    """16 entries of dict(kh, ke, lossy, pec, src, cls).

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
    t[ID_SOURCE] = dict(kh=0, ke=0, lossy=1, pec=0, src=1, cls=CLASS_SOURCE)
    t[ID_GLASS] = dict(kh=0, ke=qk((1 - 1 / 2.25) / 2), lossy=0, pec=0, src=0, cls=CLASS_FIELD)
    for lvl in range(1, ABS_LEVELS + 1):
        g = ABS_GMAX * (lvl / ABS_LEVELS) ** ABS_ORDER
        k = qk(2 * g / (1 + g))
        t[ID_ABS0 + lvl - 1] = dict(kh=k, ke=k, lossy=1, pec=0, src=0, cls=CLASS_ABSORBER)
    return t


def material_map():
    """N x N list-of-lists of 4-bit IDs for the double slit."""
    m = [[ID_VACUUM] * N for _ in range(N)]
    for y in range(N):
        for x in range(N):
            d = min(x, y, N - 1 - x, N - 1 - y)     # distance to the nearest edge
            if d < ABS_CELLS:
                lvl = math.ceil((ABS_CELLS - d) / (ABS_CELLS / ABS_LEVELS))
                m[y][x] = ID_ABS0 + min(lvl, ABS_LEVELS) - 1
    # Wall spans the full height (through the absorber) so nothing leaks round its ends.
    for y in range(N):
        open_ = any(c - SLIT_W // 2 <= y < c + SLIT_W // 2 for c in SLIT_CENTERS)
        if not open_:
            for x in range(WALL_X0, WALL_X1):
                m[y][x] = ID_PEC
    for y in range(ABS_CELLS, N - ABS_CELLS):
        m[y][SRC_X] = ID_SOURCE
    return m


def sine_table():
    n = 1 << SINE_BITS
    return [round(SINE_ONE * math.sin(2 * math.pi * i / n)) for i in range(n)]


def ramp_table():
    return [round(RAMP_ONE * 0.5 * (1 - math.cos(math.pi * i / (RAMP_LEN - 1))))
            for i in range(RAMP_LEN)]


def colormap():
    """256 RGB entries indexed by the 8-bit two's-complement display value.

    Zero is black; positive goes black -> red -> yellow -> white, negative goes
    black -> blue -> cyan -> white. A sqrt curve lifts the weak diffracted waves.
    """
    def ramp3(t, c1, c2, c3):
        # piecewise-linear black -> c1 -> c2 -> c3 over t in [0, 1]
        pts = [(0, (0, 0, 0)), (0.45, c1), (0.8, c2), (1.0, c3)]
        for (t0, a), (t1, b) in zip(pts, pts[1:]):
            if t <= t1:
                u = (t - t0) / (t1 - t0)
                return tuple(round(a[i] + (b[i] - a[i]) * u) for i in range(3))
        return c3

    out = []
    for i in range(256):
        v = i - 256 if i >= 128 else i
        t = math.sqrt(min(abs(v), 127) / 127)
        if v >= 0:
            out.append(ramp3(t, (200, 20, 10), (255, 190, 0), (255, 255, 230)))
        else:
            out.append(ramp3(t, (10, 40, 210), (0, 200, 255), (230, 255, 255)))
    return out

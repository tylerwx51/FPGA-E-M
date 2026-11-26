"""8-slit diffraction grating.

The plane wave hits a PEC wall with 8 slits, 8 cells open in every 24. With
pitch 24 > lambda 16 the +-1 orders leave at asin(16/24) ~ 42 degrees on
either side of the straight-through zeroth order; +-2 would need sin > 1 and
are evanescent. More slits won't fit at this wavelength: the 8 already span
176 of the 208 rows inside the absorber, and a shorter wavelength drops to
too few cells per wave.
"""
import params as P
from ._util import SIZE, resolve

NAME = "grating"
SRC_AMP = 24576

PARAMS = {
    "size":   SIZE,
    "slits":  (8, 1, 80, "number of slits"),
    "pitch":  (24, 2, 240, "slit period in cells"),
    "open":   (8, 1, 120, "open cells per period"),
    "wall_x": (60, 30, 470, "wall's first column (close to the source leaves room for the orders)"),
    "wall_t": (4, 1, 20, "wall thickness in cells"),
    "src_x":  (36, 25, 240, "column of the vertical line source"),
}


def build(**kw):
    p = resolve(PARAMS, kw)
    N = p["size"]
    slits, pitch, open_w = p["slits"], p["pitch"], min(p["open"], p["pitch"])
    y0 = N // 2 - (slits * pitch - (pitch - open_w)) // 2   # first slit's top row (40 at 256)
    m = P.absorber_box(N)
    # Full-height wall, like the double slit
    for y in range(N):
        k = y - y0
        open_ = 0 <= k < slits * pitch and k % pitch < open_w
        if not open_:
            for x in range(p["wall_x"], min(N, p["wall_x"] + p["wall_t"])):
                m[y][x] = P.ID_PEC
    for y in range(P.ABS_CELLS, N - P.ABS_CELLS):
        m[y][p["src_x"]] = P.ID_SOURCE
    return m

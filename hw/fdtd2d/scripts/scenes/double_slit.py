"""Double slit: a plane wave (lambda = 16 cells) hits a PEC wall with two slits."""
import params as P
from ._util import SIZE, resolve

NAME = "double slit"
SRC_AMP = 32768            # line source peaks near |Ez| ~80k of 524k full scale

PARAMS = {
    "size":       SIZE,
    "slit_w":     (6, 1, 60, "slit opening in cells"),
    "separation": (40, 2, 400, "slit centre-to-centre distance (40 = 2.5 wavelengths)"),
    "slits":      (2, 1, 12, "number of slits"),
    "wall_x":     (90, 30, 470, "wall's first column"),
    "wall_t":     (4, 1, 20, "wall thickness in cells"),
    "src_x":      (40, 25, 240, "column of the vertical line source"),
}


def build(**kw):
    p = resolve(PARAMS, kw)
    N = p["size"]
    m = P.absorber_box(N)
    w, sep, n = p["slit_w"], p["separation"], p["slits"]
    centers = [N // 2 + round((i - (n - 1) / 2) * sep) for i in range(n)]
    # Wall spans the full height (through the absorber) so nothing leaks round its ends.
    for y in range(N):
        open_ = any(c - w // 2 <= y < c - w // 2 + w for c in centers)
        if not open_:
            for x in range(p["wall_x"], min(N, p["wall_x"] + p["wall_t"])):
                m[y][x] = P.ID_PEC
    for y in range(P.ABS_CELLS, N - P.ABS_CELLS):
        m[y][p["src_x"]] = P.ID_SOURCE
    return m

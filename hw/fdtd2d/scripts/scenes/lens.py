"""Glass lens: a plane wave focused by a biconvex n = 1.5 lens.

The lens is the overlap of two discs of radius R. For a thin symmetric
biconvex lens 1/f = (n - 1) * 2 / R, so with n = 1.5 the focus sits about R
cells behind it (a little closer here, the lens is thick). Glass draws with a
teal tint.
"""
import params as P
from ._util import resolve

NAME = "lens"
SRC_AMP = 24576

PARAMS = {
    "radius":    (140, 40, 400, "surface radius of curvature in cells (focal length ~ radius)"),
    "thickness": (32, 4, 80, "centre thickness in cells"),
    "lens_x":    (70, 30, 220, "column of the lens centre"),
    "src_x":     (34, 25, 120, "column of the vertical line source"),
}


def build(**kw):
    p = resolve(PARAMS, kw)
    r, t, cx, cy = p["radius"], p["thickness"], p["lens_x"], P.N // 2
    m = P.absorber_box()
    # Disc centres sit R - t/2 either side of the lens centre.
    off = r - t / 2
    for y in range(P.ABS_CELLS, P.N - P.ABS_CELLS):
        for x in range(P.ABS_CELLS, P.N - P.ABS_CELLS):
            dy = y + 0.5 - cy
            if ((x + 0.5 - (cx - off)) ** 2 + dy * dy <= r * r and
                    (x + 0.5 - (cx + off)) ** 2 + dy * dy <= r * r):
                m[y][x] = P.ID_GLASS
    for y in range(P.ABS_CELLS, P.N - P.ABS_CELLS):
        m[y][p["src_x"]] = P.ID_SOURCE
    return m

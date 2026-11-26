"""Glass lens: a plane wave focused by a biconvex n = 1.5 lens.

The lens is the overlap of two discs of radius R. For a thin symmetric
biconvex lens 1/f = (n - 1) * 2 / R, so with n = 1.5 the focus sits about R
cells behind it (a little closer here, the lens is thick). Glass draws with a
teal tint.

A square grid can only draw the curved surfaces as steps, and the steps
scatter light and smear the focus. With smooth = 1, each cell the surface cuts
through gets the graded glass level (params.glass_id) nearest the fraction of
its area that lies inside the lens. So the surface sits where it should to
within about 1/8 of a cell, not 1/2. smooth = 0 draws the plain staircase,
for comparison.
"""
import math

import params as P
from ._util import SIZE, coverage, resolve

NAME = "lens"
SRC_AMP = 24576

PARAMS = {
    "size":      SIZE,
    "radius":    (140, 40, 800, "surface radius of curvature in cells (focal length ~ radius)"),
    "thickness": (32, 4, 160, "centre thickness in cells"),
    "lens_x":    (70, 30, 470, "column of the lens centre"),
    "src_x":     (34, 25, 240, "column of the vertical line source"),
    "smooth":    (1, 0, 1, "1: grade the glass at the curved surfaces; 0: plain staircase"),
}

# A cell whose centre is at least this far inside or outside both surfaces lies
# entirely on one side of them (half the cell diagonal is ~0.707).
EDGE = 0.75


def build(**kw):
    p = resolve(PARAMS, kw)
    N = p["size"]
    r, t, cx, cy = p["radius"], p["thickness"], p["lens_x"], N // 2
    m = P.absorber_box(N)
    # Disc centres sit R - t/2 either side of the lens centre.
    off = r - t / 2
    xl, xr = cx - off, cx + off

    def depth(px, py):
        # > 0 inside the lens: distance inside the nearer of the two surfaces.
        dy = py - cy
        return min(r - math.hypot(px - xl, dy), r - math.hypot(px - xr, dy))

    def inside(px, py):
        return depth(px, py) >= 0

    for y in range(P.ABS_CELLS, N - P.ABS_CELLS):
        for x in range(P.ABS_CELLS, N - P.ABS_CELLS):
            d = depth(x + 0.5, y + 0.5)
            if not p["smooth"]:
                frac = 1.0 if d >= 0 else 0.0
            elif d >= EDGE:
                frac = 1.0
            elif d <= -EDGE:
                frac = 0.0
            else:
                frac = coverage(inside, x, y)
            m[y][x] = P.glass_id(frac)
    for y in range(P.ABS_CELLS, N - P.ABS_CELLS):
        m[y][p["src_x"]] = P.ID_SOURCE
    return m

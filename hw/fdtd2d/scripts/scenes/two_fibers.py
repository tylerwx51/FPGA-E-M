"""Two fibers.

Two straight, parallel n = 1.5 fiber cores run the width of the grid (absorber
to absorber). The source sits inside the upper one and fills its core
cross-section, like a laser diode butted onto a fiber: ~14% of its power
escapes into free space, half what a single-cell point source loses (~28%),
because it matches the guided mode's shape. The lower fiber is far enough
away that only ~2% of the guided light leaks across to it (with a 6-cell gap
~90% crosses over, and with 8 about 20%). Cores draw with a teal tint.
"""
import params as P
from ._util import resolve

NAME = "two fibers"
SRC_AMP = 24576

PARAMS = {
    "fiber_w": (6, 1, 40, "core width in cells (6 is single mode at n = 1.5)"),
    "gap":     (12, 0, 120, "vacuum between the two cores"),
    "src_x":   (P.ABS_CELLS + 16, 25, 200, "source column, across the upper core"),
}


def build(**kw):
    p = resolve(PARAMS, kw)
    w, gap = p["fiber_w"], p["gap"]
    a_y = P.N // 2 - gap // 2 - w          # upper core rows [a_y, a_y + w)
    b_y = P.N // 2 + gap - gap // 2        # lower core rows [b_y, b_y + w)
    m = P.absorber_box()
    for y0 in (a_y, b_y):
        for y in range(max(0, y0), min(P.N, y0 + w)):
            for x in range(P.ABS_CELLS, P.N - P.ABS_CELLS):
                m[y][x] = P.ID_GLASS
    for y in range(max(0, a_y), min(P.N, a_y + w)):
        m[y][p["src_x"]] = P.ID_SOURCE
    return m

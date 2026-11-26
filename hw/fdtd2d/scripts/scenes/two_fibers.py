"""Two fibers.

Two straight, parallel n = 1.5 fiber cores run the full width of the grid,
through the absorber to the grid edges. The glass itself is lossless, but the
guided mode's evanescent tail runs through the lossy cladding cells there, so
the light is damped on its way to the edge and back. What returns is weaker
than the reflection off a core that ends abruptly at the absorber's inner face
(standing-wave ratio along the core ~1.3 against ~1.6). The source is a short
vertical bar buried inside the upper core, with src_inset rows of glass
between it and each core edge, so it is surrounded by fiber on all sides
rather than cutting across the core and touching the vacuum (source cells
themselves are vacuum + source flag, so a full-width bar would also cut the
core with a vacuum slice). The lower fiber is far enough away that only ~2% of
the guided light leaks across to it (with a 6-cell gap ~90% crosses over, and
with 8 about 20%). Cores draw with a teal tint.
"""
import params as P
from ._util import SIZE, resolve

NAME = "two fibers"
SRC_AMP = 24576

PARAMS = {
    "size":    SIZE,
    "fiber_w": (6, 1, 40, "core width in cells (6 is single mode at n = 1.5)"),
    "gap":     (12, 0, 240, "vacuum between the two cores"),
    "src_x":   (P.ABS_CELLS + 16, 25, 400, "source column, inside the upper core"),
    "src_inset": (1, 0, 19, "glass rows between the source bar and each core edge"),
}


def build(**kw):
    p = resolve(PARAMS, kw)
    N = p["size"]
    w, gap = p["fiber_w"], p["gap"]
    a_y = N // 2 - gap // 2 - w          # upper core rows [a_y, a_y + w)
    b_y = N // 2 + gap - gap // 2        # lower core rows [b_y, b_y + w)
    m = P.absorber_box(N)
    for y0 in (a_y, b_y):
        for y in range(max(0, y0), min(N, y0 + w)):
            for x in range(N):
                m[y][x] = P.ID_GLASS
    # Source bar centred in the upper core, inset from both edges (at least 1 cell).
    h = max(1, w - 2 * p["src_inset"])
    s_y = a_y + (w - h) // 2
    for y in range(max(0, s_y), min(N, s_y + h)):
        m[y][p["src_x"]] = P.ID_SOURCE
    return m

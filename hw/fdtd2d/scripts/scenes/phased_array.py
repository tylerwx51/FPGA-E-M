"""Phased array: a column of point sources whose relative phases steer the beam.

Eight single-cell sources sit in one column, half a wavelength apart (8 cells
at lambda = 16). With every source in phase the wavefronts add up straight
ahead (+x) and the array sends out one beam about lambda / (N d) ~ 14 degrees
wide. If each source runs a fixed phase step dphi ahead of the one above it,
the wavefronts add up where the path difference d sin(theta) cancels that
step, so the beam turns to

    sin(theta) = -dphi * lambda / (2 pi d)

The phase step is not part of the layout. The hardware gives grid row y the
source phase phase + y * PHASE_ROW (rtl/fdtd_core.sv), and the server's
*steer* control sets PHASE_ROW = -360 deg * sin(theta) / lambda per row, so
the same angle holds at any spacing or wavelength. Steer 0 is the plain
in-phase array.

Spacing at lambda / 2 or below keeps a single beam at any angle. Wider spacing
narrows the beam but lets grating lobes in: at d = lambda there are already
extra beams at +-90 degrees with no steering, and they swing round as you
steer.
"""
import params as P
from ._util import SIZE, resolve

NAME = "phased array"
STEERABLE = True           # the server's page shows a live "peak angle" slider with this scene
SRC_AMP = 196608           # 8 point sources: each needs far more drive than a line source cell

PARAMS = {
    "size":    SIZE,
    "sources": (8, 1, 48, "number of point sources"),
    "spacing": (8, 1, 40, "rows between neighbouring sources (8 = half a wavelength)"),
    "src_x":   (40, 25, 400, "column of the array"),
}


def rows(**kw):
    """Grid rows of the sources, centred on the grid."""
    p = resolve(PARAMS, kw)
    n, d = p["sources"], p["spacing"]
    return [p["size"] // 2 + round((i - (n - 1) / 2) * d) for i in range(n)]


def build(**kw):
    p = resolve(PARAMS, kw)
    N = p["size"]
    m = P.absorber_box(N)
    for y in rows(**kw):
        if P.ABS_CELLS <= y < N - P.ABS_CELLS:
            m[y][p["src_x"]] = P.ID_SOURCE
    return m

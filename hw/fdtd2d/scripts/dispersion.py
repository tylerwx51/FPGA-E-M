"""Numerical dispersion of the Yee scheme this design runs (2D TMz).

The grid is not exact: a sine of wavelength lambda travels at a slightly
wrong speed that also depends on its direction. Both errors come from the two
discretisations at once, the space step dx and the time step dt, and they pull
opposite ways (space makes waves slower, time faster), so they are computed
together from the 2D Yee dispersion relation rather than looked up for the
current settings:

    (dx / (c dt))^2 sin^2(w dt / 2) = sin^2(kx dx / 2) + sin^2(ky dx / 2)

With S = c dt / dx (params.S) and N = lambda / dx (cells per wavelength, in
the medium: lambda_vacuum / sqrt(eps_r)), this is solved for the numerical
wavenumber k along a direction, and v_num / c = k_exact / k.

The warning threshold is an accuracy level, not a wavelength: the worst-
direction speed error that lambda = 12 cells has at the design's S = 0.5
(about 1%), the point below which the earlier analysis found the patterns
visibly distorted over a large grid. Any S, dx or medium is judged against it.
"""
import math

import params as P

WARN_REF_CELLS = 12        # reference: the error at 12 cells per wavelength...
WARN_REF_S = 0.5           # ...with the time step this design was tuned for


def speed_error(cells, S, angle):
    """v_num / c - 1 for a wave `cells` cells per wavelength (in the medium)
    travelling `angle` radians off the x axis; None if the grid cannot carry
    it at all (beyond the grid's cutoff in that direction, or S unstable)."""
    if cells <= 0 or S <= 0:
        return None
    w = 2 * math.pi * S / cells                 # w dt, with dx = 1 and c = 1
    lhs = (math.sin(w / 2) / S) ** 2
    ca, sa = abs(math.cos(angle)), abs(math.sin(angle))
    def f(k):
        return math.sin(k * ca / 2) ** 2 + math.sin(k * sa / 2) ** 2
    # f rises monotonically from 0 to its maximum at k = pi / max(ca, sa)
    k_hi = math.pi / max(ca, sa)
    if lhs > f(k_hi):
        return None
    lo, hi = 0.0, k_hi
    for _ in range(100):
        k = (lo + hi) / 2
        lo, hi = (k, hi) if f(k) < lhs else (lo, k)
    return (2 * math.pi / cells) / ((lo + hi) / 2) - 1


def analyse(wavelength, eps_r=1.0, S=None):
    """Dispersion of a source of `wavelength` cells (vacuum) in a medium of eps_r.

    Returns dict(cells, axis, diag, worst, aniso) with errors as fractions
    (axis: along x or y, diag: at 45 degrees; worst = the larger magnitude),
    or worst = None when the wave cannot propagate on this grid."""
    S = P.S if S is None else S
    cells = wavelength / math.sqrt(eps_r)
    axis, diag = speed_error(cells, S, 0.0), speed_error(cells, S, math.pi / 4)
    if axis is None or diag is None:
        return dict(cells=cells, axis=axis, diag=diag, worst=None, aniso=None)
    return dict(cells=cells, axis=axis, diag=diag, worst=max(abs(axis), abs(diag)),
                aniso=abs(axis - diag))


def threshold():
    """Worst-direction speed error that triggers a warning (a fraction)."""
    return analyse(WARN_REF_CELLS, 1.0, WARN_REF_S)["worst"]


def check(wavelength, eps_r=1.0, S=None, span=None):
    """analyse() plus a verdict: dict(..., warn, msg). `span`, the grid size in
    cells, adds how far out of step the slowest and fastest directions get
    across it (degrees of phase)."""
    a = analyse(wavelength, eps_r, S)
    medium = "vacuum" if eps_r == 1.0 else f"eps_r {eps_r:.2f}"
    lim = threshold()
    if a["worst"] is None:
        a.update(warn=True, msg=f"lambda {wavelength:g} cells in {medium} ({a['cells']:.1f} cells/lambda): "
                               "beyond what the grid can carry at all")
        return a
    a["warn"] = a["worst"] > lim
    drift = ""
    if span:
        drift = f", directions drift {a['aniso'] * span / a['cells'] * 360:.0f} deg apart over {span} cells"
    a["msg"] = (f"lambda {wavelength:g} cells in {medium} ({a['cells']:.1f} cells/lambda): "
                f"speed error up to {a['worst'] * 100:.2f}% (warn above {lim * 100:.2f}%){drift}")
    return a


if __name__ == "__main__":
    import sys
    lams = [float(v) for v in sys.argv[1:]] or [8, 12, 16, 24, 32, 64]
    print(f"S = {P.S}, warn above {threshold() * 100:.3f}% "
          f"(lambda = {WARN_REF_CELLS} cells at S = {WARN_REF_S})")
    for lam in lams:
        for eps in (1.0, P.GLASS_EPS):
            r = check(lam, eps, span=512)
            print(("WARN " if r["warn"] else "ok   ") + r["msg"])

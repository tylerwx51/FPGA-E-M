"""Helpers shared by the scene modules."""
import params as P

# Every scene takes a "size" knob: the grid is size x size cells. The map, the
# fields and the display frames all live in DDR, so any multiple of 64 from
# 128 to 512 runs; 256 and below draws 2x on the screen, larger 1x.
SIZE = (P.N, P.MIN_NX, P.MAX_NX, "grid size in cells (square, multiple of 64)")


def resolve(spec, kw):
    """Fill defaults and clamp to range: {name: (default, lo, hi, doc)}, kw -> {name: int}."""
    unknown = set(kw) - set(spec)
    if unknown:
        raise ValueError(f"unknown parameter(s): {', '.join(sorted(unknown))}")
    out = {}
    for name, (default, lo, hi, _doc) in spec.items():
        out[name] = min(hi, max(lo, int(kw.get(name, default))))
    if "size" in out:
        out["size"] -= out["size"] % P.NX_STEP
    return out


def coverage(inside, x, y, n=16):
    """Fraction of cell [x, x+1) x [y, y+1) where inside(px, py) holds, from n x n samples."""
    hits = 0
    for j in range(n):
        py = y + (j + 0.5) / n
        for i in range(n):
            hits += bool(inside(x + (i + 0.5) / n, py))
    return hits / (n * n)


class Variant:
    """A scene module with other defaults (e.g. a built-in 512 x 512 version).

    Looks like a scene module to everything else: NAME, SRC_AMP, PARAMS,
    build() and a __name__ for scenes.by_id()."""

    def __init__(self, base, ident, name, src_amp=None, **defaults):
        self.__name__ = f"scenes.{ident}"
        self.__doc__ = base.__doc__
        self.NAME = name
        self.SRC_AMP = base.SRC_AMP if src_amp is None else src_amp
        self.STEERABLE = getattr(base, "STEERABLE", False)
        self.PARAMS = {k: ((defaults[k],) + v[1:] if k in defaults else v) for k, v in base.PARAMS.items()}
        unknown = set(defaults) - set(base.PARAMS)
        assert not unknown, unknown
        self._base = base

    def build(self, **kw):
        return self._base.build(**{**{k: v[0] for k, v in self.PARAMS.items()}, **kw})

    def rows(self, **kw):
        return self._base.rows(**{**{k: v[0] for k, v in self.PARAMS.items()}, **kw})

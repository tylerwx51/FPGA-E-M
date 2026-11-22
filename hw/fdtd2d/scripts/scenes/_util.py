"""Helpers shared by the scene modules."""


def resolve(spec, kw):
    """Fill defaults and clamp to range: {name: (default, lo, hi, doc)}, kw -> {name: int}."""
    unknown = set(kw) - set(spec)
    if unknown:
        raise ValueError(f"unknown parameter(s): {', '.join(sorted(unknown))}")
    out = {}
    for name, (default, lo, hi, _doc) in spec.items():
        out[name] = min(hi, max(lo, int(kw.get(name, default))))
    return out


def coverage(inside, x, y, n=16):
    """Fraction of cell [x, x+1) x [y, y+1) where inside(px, py) holds, from n x n samples."""
    hits = 0
    for j in range(n):
        py = y + (j + 0.5) / n
        for i in range(n):
            hits += bool(inside(x + (i + 0.5) / n, py))
    return hits / (n * n)

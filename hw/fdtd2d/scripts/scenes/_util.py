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

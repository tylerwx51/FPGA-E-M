"""Scene layouts.

Each scene is a module with:
  NAME     display name (printed by compare.py, shown by server.py)
  SRC_AMP  default source f(t) peak per step, in field LSBs
  PARAMS   {name: (default, min, max, description)}: integer layout knobs
  build(**params) -> N x N list-of-lists of 4-bit material IDs (see params.py).
           Missing params take their defaults, out-of-range ones are clamped.

SCENES are the built-in slots: their default layouts are baked into the
bitstream and KEY1 cycles through them. ALL is everything the host
(scripts/server.py) can upload at run time into either slot.

To add a built-in scene, write a module here, append it to SCENES, then run
`make test build program`. Changing the number of scenes or any SRC_AMP
touches gen/fdtd_pkg.sv and so needs a full fit; a layout-only change does not.
"""
from . import double_slit, grating, lens, phased_array, two_fibers
from ._util import resolve  # noqa: F401  (re-export)

SCENES = (double_slit, grating)
ALL = (double_slit, grating, lens, two_fibers, phased_array)


def material_map(scene=0):
    """N x N list-of-lists of 4-bit IDs for the given built-in slot (default layout)."""
    return SCENES[scene].build()


def by_id(scene_id):
    """Look a scene module up by its module name (e.g. "double_slit")."""
    for s in ALL:
        if s.__name__.rsplit(".", 1)[-1] == scene_id:
            return s
    raise KeyError(scene_id)

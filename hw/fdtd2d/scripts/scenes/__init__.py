"""Scene layouts.

Each scene is a module with:
  NAME     display name (printed by compare.py, shown by server.py)
  SRC_AMP  default source f(t) peak per step, in field LSBs
  PARAMS   {name: (default, min, max, description)}: integer layout knobs
  build(**params) -> size x size list-of-lists of 4-bit material IDs (see
           params.py). Missing params take their defaults, out-of-range ones are
           clamped. Every scene has a "size" knob (grid size, 128..512).

SCENES are the built-in slots: their default layouts are baked into the
bitstream and KEY1 cycles through them. ALL is everything the host
(scripts/server.py) can upload at run time into either slot.

To add a built-in scene, write a module here, append it to SCENES, then run
`make test build program`. Changing the number of scenes or any SRC_AMP
touches gen/fdtd_pkg.sv and so needs a full fit; a layout-only change does not.
"""
from . import double_slit, grating, lens, phased_array, two_fibers
from ._util import Variant, resolve  # noqa: F401  (re-export)

# 512 x 512 versions of three scenes, with room for what 256 cells can't hold:
# 16 grating slits (the 256 grid fits 8), a lens twice the size with its focus
# still inside the absorber frame, and a 16-source array with half the beam width.
grating_big = Variant(grating, "grating_big", "grating 512",
                      size=512, slits=16, wall_x=100, src_x=50)
lens_big = Variant(lens, "lens_big", "lens 512",
                   size=512, radius=280, thickness=64, lens_x=130, src_x=50)
phased_array_big = Variant(phased_array, "phased_array_big", "phased array 512",
                           size=512, sources=16, src_x=60)

SCENES = (double_slit, grating, grating_big, lens_big, phased_array_big)
ALL = SCENES + (lens, two_fibers, phased_array)


def material_map(scene=0):
    """List-of-lists of 4-bit IDs for the given built-in slot (default layout)."""
    return SCENES[scene].build()


def dims(m):
    """(nx, ny) of a map."""
    return len(m[0]), len(m)


def by_id(scene_id):
    """Look a scene module up by its module name (e.g. "double_slit")."""
    for s in ALL:
        if s.__name__.rsplit(".", 1)[-1] == scene_id:
            return s
    raise KeyError(scene_id)

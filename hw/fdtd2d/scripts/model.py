"""Bit-exact fixed-point reference model of the RTL FDTD core.

The RTL streams the grid from DDR through a chain of step engines, each one
time step, 2 cells per clock in raster order. Within a step neither half has
dependencies inside itself (H only reads Ez, Ez only reads H), so whole-array
NumPy updates give exactly the same integers.

Per time step n (all integer; acc is the new field scaled by 2^17):
  H pass:  d  = Ez[y+1][x] - Ez[y][x]
           Hx = sat(rnd(Hx*2^17 - d*2^16 - kh * op(4*Hx - d)))
           d  = Ez[y][x+1] - Ez[y][x]
           Hy = sat(rnd(Hy*2^17 + d*2^16 - kh * op(4*Hy + d)))
  E pass:  c  = (Hy[y][x]-Hy[y][x-1]) - (Hx[y][x]-Hx[y-1][x])
           Ez = sat(rnd(Ez*2^17 + c*2^16 - ke * (op(4*Ez + c) if lossy else sat18(c >> 1))))
           Ez = 0 at PEC cells;  Ez = sat(Ez + f(n, y)) at source cells, f's amplitude per slot
  f(n, y) = round(round(sine[phase + y * phase_row] * ramp[n]) * amp): each grid row
           can run at its own phase (beam steering; phase_row = 0 is the plain source)
  op(v)  = sat18(v >> 3)  (the multiplier's 18-bit data operand)
  rnd(v) = v / 2^17 rounded half-to-even, sat = clamp to signed 20 bits.
Fields outside the grid read as 0 (a PEC box behind the absorber).

Host frames (hostproto.py) are applied between steps with apply(), with the
same meaning the hardware gives them: map slots with their own grid size, a
source amplitude per slot, a phase step (wavelength), a per-row phase offset
and clears. A slot's map is a flat run of cells in DDR that its NX x NY
reinterprets, so a size change without a new upload reads it differently, as
the hardware does. Running a grid of a different size clears the fields.
"""
import numpy as np

import hostproto as H
import params as P
import scenes

LO = -(1 << (P.FIELD_W - 1))
HI = (1 << (P.FIELD_W - 1)) - 1
HALF = 1 << (P.ACC_FRAC - 1)
OP_LO = -(1 << (P.OP_W - 1))
OP_HI = (1 << (P.OP_W - 1)) - 1


def sat(a):
    return np.clip(a, LO, HI)


def sat18(a):
    return np.clip(a, OP_LO, OP_HI)


def rnd(v):
    """Arithmetic shift right by ACC_FRAC, rounding half to even."""
    q = v >> P.ACC_FRAC
    rem = v & ((1 << P.ACC_FRAC) - 1)
    return q + ((rem > HALF) | ((rem == HALF) & ((q & 1) == 1)))


class Model:
    def __init__(self, scene=0):
        # Material table: two banks (rtl/host_if.sv), both loaded with the
        # defaults at reset; MAT writes go to the back bank, MAT_COMMIT swaps.
        self.banks = [P.material_table(), P.material_table()]
        self.bank = 0
        self.maps, self.dims = [], []
        for i in range(len(scenes.SCENES)):
            m = scenes.material_map(i)
            flat = np.zeros(P.MAX_CELLS, dtype=np.int64)
            flat[:len(m) * len(m[0])] = np.array(m, dtype=np.int64).reshape(-1)
            self.maps.append(flat)
            self.dims.append(scenes.dims(m))
        self.amps = [s.SRC_AMP for s in scenes.SCENES]
        self.inc = P.PHASE_INC
        self.row = 0
        self.scene = scene
        self.live_dims = self.dims[scene]
        self.sine = P.sine_table()
        self.ramp = P.ramp_table()
        self.clear()

    @property
    def nx(self):
        return self.live_dims[0]

    @property
    def ny(self):
        return self.live_dims[1]

    def clear(self):
        self.ez = np.zeros((self.ny, self.nx), dtype=np.int64)
        self.hx = np.zeros_like(self.ez)
        self.hy = np.zeros_like(self.ez)
        self.n = 0
        self.phase = 0

    def _materials(self):
        """Per-cell coefficient arrays for the running slot's map."""
        m = self.maps[self.scene][:self.nx * self.ny].reshape(self.ny, self.nx)
        lut = self.banks[self.bank]
        def col(key, dtype=np.int64):
            return np.array([e[key] for e in lut], dtype=dtype)[m]
        self.mat = m
        self.kh, self.ke = col("kh"), col("ke")
        self.lossy, self.pec, self.src = col("lossy", bool), col("pec", bool), col("src", bool)
        self.cls = col("cls")

    def apply(self, frame):
        """One host frame, applied between time steps (as the hardware sees it)."""
        self._apply(frame)
        # The live grid follows the running slot's size; a new size restarts.
        if self.dims[self.scene] != self.live_dims:
            self.live_dims = self.dims[self.scene]
            self.clear()

    def _apply(self, frame):
        op, addr, data = H.decode(frame)
        if op == H.OP_MAP:
            slot, w = addr >> H.SLOT_SHIFT, addr & ((1 << H.SLOT_SHIFT) - 1)
            if slot < len(self.maps):
                for i in range(P.MAP_CELLS):
                    self.maps[slot][w * P.MAP_CELLS + i] = (data >> (4 * i)) & 0xF
        elif op == H.OP_REG:
            if addr == H.REG_SCENE and (data & 0xFF) < len(self.maps):
                self.scene = data & 0xFF
                if data & 0x100:
                    self.clear()
            elif addr == H.REG_CLEAR:
                self.clear()
            elif addr == H.REG_PHASE_INC:
                self.inc = data & 0xFFFFFFFF
            elif addr == H.REG_PHASE_ROW:
                self.row = data & 0xFFFFFFFF
            elif addr == H.REG_MAT_COMMIT:
                self.bank ^= 1
            elif H.REG_AMP <= addr < H.REG_AMP + len(self.amps):
                self.amps[addr - H.REG_AMP] = data & 0xFFFFF
            elif H.REG_DIMS <= addr < H.REG_DIMS + len(self.dims):
                self.dims[addr - H.REG_DIMS] = (data & 0xFFFF, (data >> 16) & 0xFFFF)
            elif H.REG_MAT <= addr < H.REG_MAT + 16:
                back = self.banks[self.bank ^ 1]
                back[addr - H.REG_MAT] = P.unpack_mat(data & ((1 << P.MAT_W) - 1))

    def f(self, n):
        """Source value per grid row: an (N, 1) column that broadcasts across x."""
        y = np.arange(self.ny, dtype=np.int64)
        idx = ((self.phase + y * self.row) & 0xFFFFFFFF) >> (32 - P.SINE_BITS)
        s = np.array(self.sine, dtype=np.int64)[idx]
        env = self.ramp[min(n, P.RAMP_LEN - 1)]
        t1 = (s * env + (1 << 15)) >> 16
        return ((t1 * self.amps[self.scene] + (1 << 15)) >> 16)[:, None]

    def step(self):
        self._materials()
        ez, hx, hy = self.ez, self.hx, self.hy
        ez_up = np.zeros_like(ez); ez_up[:-1, :] = ez[1:, :]
        ez_rt = np.zeros_like(ez); ez_rt[:, :-1] = ez[:, 1:]
        d = ez_up - ez
        hx = sat(rnd((hx << 17) - (d << 16) - self.kh * sat18((4 * hx - d) >> 3)))
        d = ez_rt - ez
        hy = sat(rnd((hy << 17) + (d << 16) - self.kh * sat18((4 * hy + d) >> 3)))
        hy_l = np.zeros_like(hy); hy_l[:, 1:] = hy[:, :-1]
        hx_d = np.zeros_like(hx); hx_d[1:, :] = hx[:-1, :]
        curl = (hy - hy_l) - (hx - hx_d)
        op = np.where(self.lossy, sat18((4 * ez + curl) >> 3), sat18(curl >> 1))
        ez = sat(rnd((ez << 17) + (curl << 16) - self.ke * op))
        ez = np.where(self.pec, 0, ez)
        ez = np.where(self.src, sat(ez + self.f(self.n)), ez)
        self.ez, self.hx, self.hy = ez, hx, hy
        self.n += 1
        self.phase = (self.phase + self.inc) & 0xFFFFFFFF

    def display_bytes(self, shift):
        """Display frame byte per cell, as the RTL writes it to DDR:
        {class[1:0], snap_code(round(Ez / 2^shift) saturated to 8 bits)}."""
        self._materials()
        v = np.clip((self.ez + (1 << (shift - 1))) >> shift, -128, 127) & 0xFF
        return SNAP_LUT[v] | (self.cls << 6)


SNAP_LUT = np.array([P.snap_code(v) for v in range(256)], dtype=np.int64)
PALETTE = np.array(P.snap_palette(), dtype=np.uint8)


def render(disp, scale=None):
    """Display frame bytes (ny x nx) -> RGB image array, same palette as rtl/video.sv."""
    ny, nx = disp.shape
    scale = P.disp_scale(nx, ny) if scale is None else scale
    rgb = PALETTE[disp]
    return np.kron(rgb, np.ones((scale, scale, 1), dtype=np.uint8))


if __name__ == "__main__":
    import sys
    from PIL import Image

    steps = int(sys.argv[1]) if len(sys.argv) > 1 else 600
    out = sys.argv[2] if len(sys.argv) > 2 else "model.png"
    scene = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    m = Model(scene)
    for _ in range(steps):
        m.step()
    print(f"steps={steps} |Ez|max={np.abs(m.ez).max()} |Hx|max={np.abs(m.hx).max()} "
          f"|Hy|max={np.abs(m.hy).max()}")
    Image.fromarray(render(m.display_bytes(P.DISP_SHIFT[0]))).save(out)
    print("wrote", out)

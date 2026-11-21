"""Bit-exact fixed-point reference model of the RTL FDTD core.

The RTL streams the grid 64 cells per clock in raster order, but neither pass
has dependencies inside itself (H only reads Ez, Ez only reads H), so
whole-array NumPy updates give exactly the same integers.

Per time step n (all integer; acc is the new field scaled by 2^17):
  H pass:  d  = Ez[y+1][x] - Ez[y][x]
           Hx = sat(rnd(Hx*2^17 - d*2^16 - kh * op(4*Hx - d)))
           d  = Ez[y][x+1] - Ez[y][x]
           Hy = sat(rnd(Hy*2^17 + d*2^16 - kh * op(4*Hy + d)))
  E pass:  c  = (Hy[y][x]-Hy[y][x-1]) - (Hx[y][x]-Hx[y-1][x])
           Ez = sat(rnd(Ez*2^17 + c*2^16 - ke * (op(4*Ez + c) if lossy else sat18(c >> 1))))
           Ez = 0 at PEC cells;  Ez = sat(Ez + f(n)) at source cells
  op(v)  = sat18(v >> 3)  (the multiplier's 18-bit data operand)
  rnd(v) = v / 2^17 rounded half-to-even, sat = clamp to signed 20 bits.
Fields outside the grid read as 0 (a PEC box behind the absorber).
"""
import numpy as np

import params as P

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
    def __init__(self):
        lut = P.material_table()
        m = np.array(P.material_map(), dtype=np.int64)
        self.mat = m
        def col(key, dtype=np.int64):
            return np.array([e[key] for e in lut], dtype=dtype)[m]
        self.kh, self.ke = col("kh"), col("ke")
        self.lossy, self.pec, self.src = col("lossy", bool), col("pec", bool), col("src", bool)
        self.cls = col("cls")
        self.sine = P.sine_table()
        self.ramp = P.ramp_table()
        self.ez = np.zeros((P.N, P.N), dtype=np.int64)
        self.hx = np.zeros_like(self.ez)
        self.hy = np.zeros_like(self.ez)
        self.n = 0

    def f(self, n):
        phase = (n * P.PHASE_INC) & 0xFFFFFFFF
        s = self.sine[phase >> (32 - P.SINE_BITS)]
        env = self.ramp[min(n, P.RAMP_LEN - 1)]
        t1 = (s * env + (1 << 15)) >> 16
        return (t1 * P.SRC_AMP + (1 << 15)) >> 16

    def step(self):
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

    def display_bytes(self, shift):
        """8-bit display value + 2-bit class, as the RTL writes the display buffer."""
        v = np.clip((self.ez + (1 << (shift - 1))) >> shift, -128, 127) & 0xFF
        return v | (self.cls << 8)


def render(disp10, scale=2):
    """10-bit display words (N x N) -> RGB image array, same rules as the RTL."""
    cmap = np.array(P.colormap(), dtype=np.uint8)
    v = disp10 & 0xFF
    cls = disp10 >> 8
    rgb = cmap[v].copy()
    rgb[cls == P.CLASS_PEC] = (176, 176, 176)
    rgb[cls == P.CLASS_ABSORBER] >>= 1
    return np.kron(rgb, np.ones((scale, scale, 1), dtype=np.uint8))


if __name__ == "__main__":
    import sys
    from PIL import Image

    steps = int(sys.argv[1]) if len(sys.argv) > 1 else 600
    out = sys.argv[2] if len(sys.argv) > 2 else "model.png"
    m = Model()
    for _ in range(steps):
        m.step()
    print(f"steps={steps} |Ez|max={np.abs(m.ez).max()} |Hx|max={np.abs(m.hx).max()} "
          f"|Hy|max={np.abs(m.hy).max()} src_f_max={max(abs(m.f(k)) for k in range(400))}")
    Image.fromarray(render(m.display_bytes(P.DISP_SHIFT[0]))).save(out)
    print("wrote", out)

"""Write the ROM init files and the SV parameter package from params.py.

Usage: python3 gen_tables.py <out_dir>
Writes: map_rle.hex, mat_lut.hex, srctab.hex, sine.hex, ramp.hex, pal.hex (and .mif of each), fdtd_pkg.sv
"""
import os
import sys

import params as P
import scenes

# Built-in maps, run-length coded (rtl/fdtd_core.sv map loader), 16-bit words:
#   11 cccccccccccccc   row record: the runs that follow make one row, emitted c times
#   10 llllllllllllll   l cells of background (vacuum inside the absorber frame, computed by the loader)
#   0 iiii lllllllllll  l cells of material ID i
# Every slot is NY row records' worth of rows; the loader knows each slot's size.
RLE_DEPTH = 4096           # fixed, so a layout change stays a ROM-contents-only rebuild
RLE_ROW, RLE_BG = 0xC000, 0x8000


def rle_encode(m):
    """ny x nx map -> list of 16-bit RLE words (see above)."""
    ny, nx = len(m), len(m[0])
    rows = []
    for y in range(ny):
        toks, x = [], 0
        while x < nx:
            x1 = x
            if m[y][x] == P.background(x, y, nx, ny):
                while x1 < nx and x1 - x < 0x3FFF and m[y][x1] == P.background(x1, y, nx, ny):
                    x1 += 1
                toks.append(RLE_BG | (x1 - x))
            else:
                c = m[y][x]
                while (x1 < nx and x1 - x < 0x7FF and m[y][x1] == c
                       and c != P.background(x1, y, nx, ny)):
                    x1 += 1
                toks.append((c << 11) | (x1 - x))
            x = x1
        rows.append(tuple(toks))
    out, i = [], 0
    while i < ny:
        j = i
        while j < ny and rows[j] == rows[i] and j - i < 0x3FFF:
            j += 1
        out += [RLE_ROW | (j - i)] + list(rows[i])
        i = j
    return out


def rle_decode(words, nx, ny):
    """Inverse of rle_encode (what the loader does); returns (map, words used)."""
    m, i = [], 0
    while len(m) < ny:
        count = words[i] & 0x3FFF
        i += 1
        runs, n = [], 0             # (id or None for background, length)
        while n < nx:
            w = words[i]
            i += 1
            if w & 0x8000:
                runs.append((None, w & 0x3FFF))
            else:
                runs.append(((w >> 11) & 0xF, w & 0x7FF))
            n += runs[-1][1]
        for _ in range(count):      # background depends on the row: recompute per copy
            y, row = len(m), []
            for c, length in runs:
                row += [P.background(len(row) + k, y, nx, ny) if c is None else c for k in range(length)]
            m.append(row)
    return m, i


def write_hex(path, values, width_bits, depth=None):
    """Write ROM contents twice: path (.hex, $readmemh, for Verilator) and the
    same name with .mif (Quartus ram_init_file, patchable with --update_mif)."""
    values = list(values) + [0] * ((depth or len(values)) - len(values))
    digits = (width_bits + 3) // 4
    mask = (1 << width_bits) - 1
    with open(path, "w") as f:
        for v in values:
            f.write(f"{v & mask:0{digits}x}\n")
    with open(path[:-len(".hex")] + ".mif", "w") as f:
        f.write(f"WIDTH={width_bits};\nDEPTH={len(values)};\n"
                "ADDRESS_RADIX=HEX;\nDATA_RADIX=HEX;\nCONTENT BEGIN\n")
        for a, v in enumerate(values):
            f.write(f"  {a:x} : {v & mask:0{digits}x};\n")
        f.write("END;\n")


def main(out):
    os.makedirs(out, exist_ok=True)
    # Every built-in scene's map back to back, run-length coded
    words, dims = [], []
    for scene in scenes.SCENES:
        m = scene.build()
        nx, ny = scenes.dims(m)
        P.check_dims(nx, ny)
        dims.append((nx, ny))
        words += rle_encode(m)
    assert len(words) <= RLE_DEPTH, f"built-in maps need {len(words)} RLE words, ROM holds {RLE_DEPTH}"
    write_hex(f"{out}/map_rle.hex", words, 16, RLE_DEPTH)

    write_hex(f"{out}/sine.hex", P.sine_table(), 18)
    write_hex(f"{out}/ramp.hex", P.ramp_table(), 17)
    write_hex(f"{out}/pal.hex", [(r << 16) | (g << 8) | b for r, g, b in P.snap_palette()], 24)

    # Material table loaded at reset (rtl/host_if.sv); the host can rewrite it.
    write_hex(f"{out}/mat_lut.hex", [P.pack_mat(e) for e in P.material_table()], P.MAT_W)

    # Source table, both banks (rtl/fdtd_srcgen.sv): every row at the default
    # wavelength, all in phase, gain 1. The host replaces it at run time.
    write_hex(f"{out}/srctab.hex", [P.src_word([(P.PHASE_INC, 0, P.SRC_GAIN_ONE)] * P.SRC_PER_WORD)] * (2 * P.SRC_WORDS),
              64 * P.SRC_PER_WORD)

    sw = max(1, (len(scenes.SCENES) - 1).bit_length())
    snap = [f"      8'h{v:02x}: return 6'h{P.snap_code(v):02x};" for v in range(256)]
    amps = [f"      {sw}'d{i}: return 20'd{s.SRC_AMP};" for i, s in enumerate(scenes.SCENES)]
    dim_cases = [f"      {sw}'d{i}: return {{16'd{ny}, 16'd{nx}}};" for i, (nx, ny) in enumerate(dims)]
    absd = [f"      5'd{d}: return 4'd{v};" for d, v in enumerate(P.abs_depth_table())]

    with open(f"{out}/fdtd_pkg.sv", "w") as f:
        f.write(f"""// Generated by scripts/gen_tables.py from scripts/params.py. Do not edit.
package fdtd_pkg;
  localparam int N         = {P.N};
  localparam int LANES     = {P.LANES};
  localparam int NENG      = {P.NENG};
  localparam int MAX_NX    = {P.MAX_NX};
  localparam int MAX_NY    = {P.MAX_NY};
  localparam int MAP_CELLS = {P.MAP_CELLS};
  localparam int FIELD_W   = {P.FIELD_W};
  localparam int ACC_FRAC  = {P.ACC_FRAC};
  localparam int K_W       = {P.K_W};
  localparam int OP_W      = {P.OP_W};
  localparam int SINE_BITS = {P.SINE_BITS};
  localparam int RAMP_LEN  = {P.RAMP_LEN};
  localparam logic [31:0] PHASE_INC = 32'd{P.PHASE_INC};
  localparam int SRC_ROWS  = {P.SRC_ROWS};
  localparam int SRC_WORDS = {P.SRC_WORDS};
  localparam int N_SCENES  = {len(scenes.SCENES)};
  localparam int MAT_W     = {P.MAT_W};
  localparam int SCENE_W   = {sw};
  localparam int RLE_DEPTH = {RLE_DEPTH};
  localparam int ABS_CELLS = {P.ABS_CELLS};

  // DDR layout: byte addresses as the FPGA-to-SDRAM bridge sees them
  localparam logic [31:0] DDR_BASE    = 32'h{P.DDR_BASE:08x};
  localparam logic [31:0] FIELD_OFF   = 32'h{P.FIELD_OFF:08x};
  localparam logic [31:0] MAP_OFF     = 32'h{P.MAP_OFF:08x};
  localparam logic [31:0] MAP_STRIDE  = 32'h{P.MAP_STRIDE:08x};
  localparam logic [31:0] DISP_OFF    = 32'h{P.DISP_OFF:08x};
  localparam logic [31:0] DISP_STRIDE = 32'h{P.DISP_STRIDE:08x};

  localparam int DISP_SHIFT_LO = {P.DISP_SHIFT[0]};
  localparam int DISP_SHIFT_HI = {P.DISP_SHIFT[1]};
  localparam logic [1:0] CLASS_PEC      = 2'd{P.CLASS_PEC};
  localparam logic [1:0] CLASS_ABSORBER = 2'd{P.CLASS_ABSORBER};
  localparam logic [1:0] CLASS_GLASS    = 2'd{P.CLASS_GLASS};

  // Source amplitude per built-in scene
  function automatic logic [19:0] src_amp(input logic [SCENE_W-1:0] scene);
    case (scene)
{chr(10).join(amps)}
      default: return '0;
    endcase
  endfunction

  // Grid size of each built-in scene: {{ny, nx}}
  function automatic logic [31:0] scene_dims(input logic [SCENE_W-1:0] scene);
    case (scene)
{chr(10).join(dim_cases)}
      default: return {{16'd{P.N}, 16'd{P.N}}};
    endcase
  endfunction

  // Absorber cell ID by distance to the nearest grid edge (params.background)
  function automatic logic [3:0] abs_id(input logic [4:0] d);
    case (d)
{chr(10).join(absd)}
      default: return 4'd0;
    endcase
  endfunction

  // Display value -> 6-bit snapshot code (params.snap_code)
  function automatic logic [5:0] snap_code(input logic [7:0] v);
    case (v)
{chr(10).join(snap)}
      default: return '0;
    endcase
  endfunction
endpackage
""")
    print(f"wrote tables to {out} ({len(words)} of {RLE_DEPTH} RLE words)")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "gen")

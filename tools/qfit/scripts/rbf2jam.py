#!/usr/bin/env python3
"""Turn a qfit .rbf into a JAM (STAPL) file that configures the DE10-Nano's
FPGA over JTAG, played by `quartus_jli -c 1 -a CONFIGURE out.jam`.

Quartus's programmer only takes .sof files and its .sof layout is not the
.rbf one. JTAG configuration shifts the same stream as passive serial,
except the option header at the start (and its CRC) and some padding, so the
JTAG stream is taken from an SVF of the base .sof
(`quartus_cpf -c -q 10MHz -g 3.3 -n p base.sof base.svf`) and the .rbf body
after the header is spliced in. qfit never changes the header.

The board's JTAG chain is TDI -> HPS (IR 4) -> FPGA (IR 10) -> TDO, so the
HPS gets the postamble (BYPASS) in every scan.

usage: rbf2jam.py <base.svf> <base.rbf> <new.rbf> <out.jam>
"""
import re
import sys

HEADER = 512  # bytes of option header (and slack) taken from the SVF stream


def svf_stream(path):
    """The PROGRAM data scan of a Quartus SVF and its other commands."""
    t = open(path).read()
    m = re.search(r"SDR (\d+) TDI \(([0-9A-Fa-f\s]+)\);", t)
    n = int(m.group(1))
    h = re.sub(r"\s", "", m.group(2))
    return n, int(h, 16).to_bytes((n + 7) // 8, "little")


def main():
    svf, base_rbf, new_rbf, out = sys.argv[1:5]
    n, s = svf_stream(svf)
    base = open(base_rbf, "rb").read()
    new = open(new_rbf, "rb").read()
    if len(new) != len(base):
        sys.exit("new .rbf is %d bytes, base %d" % (len(new), len(base)))
    if new[:HEADER] != base[:HEADER]:
        sys.exit("option header differs from the base; cannot splice")
    # Where the .rbf sits in the JTAG stream: past the header they agree.
    off = None
    for o in range(0, 64):
        if s[o + HEADER:o + HEADER + 4096] == base[HEADER:HEADER + 4096]:
            off = o
            break
    if off is None:
        sys.exit("base .rbf not found in the SVF stream")
    if s[off + HEADER:off + len(base)] != base[HEADER:]:
        sys.exit("SVF stream body differs from the base .rbf")
    stream = s[:off + HEADER] + new[HEADER:] + s[off + len(base):]
    assert len(stream) == len(s)
    hexdata = "%x" % int.from_bytes(stream, "little")
    hexdata = hexdata.rjust((n + 3) // 4, "0")
    with open(out, "w") as f:
        f.write('NOTE "CREATOR" "qfit rbf2jam";\n')
        f.write('NOTE "STAPL_VERSION" "JESD71";\n')
        f.write('NOTE "JAM_VERSION" "2.0";\n')
        f.write("ACTION CONFIGURE = DO_CONFIGURE;\n")
        f.write("DATA CFG;\n")
        f.write("BOOLEAN bits[%d] = $" % n)
        for i in range(0, len(hexdata), 4096):
            f.write(hexdata[i:i + 4096] + "\n")
        f.write(";\nENDDATA;\n")
        f.write("""PROCEDURE DO_CONFIGURE USES CFG;
  BOOLEAN st[1];
  POSTIR 4;
  POSTDR 1;
  STATE RESET;
  STATE IDLE;
  IRSCAN 10, $002;
  WAIT IDLE, 10000 CYCLES, IDLE;
  DRSCAN %d, bits[%d..0];
  IRSCAN 10, $004;
  WAIT IDLE, 50 CYCLES, IDLE;
  IRSCAN 10, $003;
  WAIT IDLE, 40960 CYCLES, IDLE;
  WAIT IDLE, 512 CYCLES, IDLE;
  IRSCAN 10, $3FF;
  WAIT IDLE, 10000 CYCLES, IDLE;
  STATE IDLE;
ENDPROC;
""" % (n, n - 1))
    print("wrote %s (%d bits)" % (out, n))


if __name__ == "__main__":
    main()

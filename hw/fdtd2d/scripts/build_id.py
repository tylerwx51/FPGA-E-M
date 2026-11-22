"""Build ID: a 32-bit fingerprint of everything that goes into the bitstream.

usage: python3 build_id.py [<gen dir>]     write <gen dir>/build_id.{hex,mif} if it changed
       python3 build_id.py --print         print the ID of the current sources

The ID is a hash of fdtd2d.qsf, every *_FILE it lists and every ROM init file
in gen/ (except build_id.* itself). It sits in a tiny ROM (rtl/host_if.sv)
and is reported in the host-link status word, so tools/fdtd2d-server can tell
whether the board runs the .sof on disk (`make build` copies the ID next to
it as output_files/fdtd2d.build_id). Being a ROM init file, a scene-only
change still takes the dev shell's no-fitter path.
"""
import glob
import hashlib
import os
import re
import sys

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
QSF = "fdtd2d.qsf"
SOF_ID = os.path.join("output_files", "fdtd2d.build_id")


def inputs(root=ROOT):
    files = {QSF}
    for line in open(os.path.join(root, QSF)):
        m = re.match(r'\s*set_global_assignment\s+-name\s+[A-Z_]*_FILE\s+"?([^"\s]+)', line)
        if m:
            files.add(m.group(1))
    for ext in ("mif", "hex"):
        files.update(os.path.relpath(p, root) for p in glob.glob(os.path.join(root, "gen", "*." + ext)))
    return sorted(f for f in files if not os.path.basename(f).startswith("build_id."))


def compute(root=ROOT):
    h = hashlib.sha256()
    for f in inputs(root):
        h.update(f.encode() + b"\0")
        with open(os.path.join(root, f), "rb") as fh:
            h.update(hashlib.sha256(fh.read()).digest())
    v = int.from_bytes(h.digest()[:4], "big")
    return v if v not in (0, 0xFFFFFFFF) else 1      # never look like an empty/missing ROM


def read_id(path):
    """ID from a build_id.hex-style file (first line), or None."""
    try:
        return int(open(path).readline().strip(), 16)
    except (OSError, ValueError):
        return None


def sof_id(root=ROOT):
    """ID of the .sof in output_files/, as recorded by `make build`."""
    return read_id(os.path.join(root, SOF_ID))


def main():
    if sys.argv[1:] == ["--print"]:
        print(f"{compute():08x}")
        return
    gen = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "gen")
    v = compute()
    if read_id(os.path.join(gen, "build_id.hex")) == v and os.path.exists(os.path.join(gen, "build_id.mif")):
        return                                   # unchanged: keep the mtime
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from gen_tables import write_hex
    write_hex(os.path.join(gen, "build_id.hex"), [v, v], 32)
    print(f"build id {v:08x}")


if __name__ == "__main__":
    main()

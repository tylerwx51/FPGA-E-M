#!/usr/bin/env bash
# B4: the decoded PLL in simulation. Takes the altera_pll cell that unfit
# wrote, instantiates the stand-in (src/blocks/pll/altera_pll_sim.v) with its
# parameters and a 50 MHz reference, and measures every output's period,
# phase (from the rising edge of locked) and duty cycle against the
# parameters.
#   sim_pll.sh <unfit netlist.json> <workdir>
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
json=$1 work=$2
[ -f "$json" ] || { echo "$json not present: skipped"; exit 77; }
mkdir -p "$work"
python3 - "$json" "$work/tb.v" "$work/expect.txt" <<'PY'
import json, sys, re
j = json.load(open(sys.argv[1]))
m = list(j['modules'].values())[0]
cells = [(n, c) for n, c in m['cells'].items() if c['type'] == 'altera_pll']
if not cells:
    sys.exit("no altera_pll cell in the netlist")
name, c = cells[0]
p = c['parameters']
def val(v):
    if re.fullmatch(r'[01]+', v):
        return str(int(v, 2))
    return '"%s"' % v
nclk = int(p['number_of_clocks'], 2)
params = ",\n    ".join(".%s(%s)" % (k, val(v)) for k, v in sorted(p.items()))
ref = float(p['reference_clock_frequency'].split()[0])
with open(sys.argv[2], 'w') as f:
    f.write(f"""`timescale 1ps/1fs
module tb;
  reg refclk = 0, rst = 0;
  wire [{nclk-1}:0] outclk;
  wire locked;
  always #({1e6/ref/2:.6f}) refclk = ~refclk;
  altera_pll #(
    {params}
  ) u (.refclk(refclk), .rst(rst), .outclk(outclk), .locked(locked), .fbclk(1'b0), .fboutclk());
  realtime tl, r[0:{nclk-1}][0:3], fall[0:{nclk-1}];
  integer cnt[0:{nclk-1}];
  integer i;
  initial for (i = 0; i < {nclk}; i = i + 1) cnt[i] = 0;
  always @(posedge locked) tl = $realtime;
""")
    for i in range(nclk):
        f.write(f"""  always @(posedge outclk[{i}]) begin if (cnt[{i}] < 4) r[{i}][cnt[{i}]] = $realtime; cnt[{i}] = cnt[{i}] + 1; end
  always @(negedge outclk[{i}]) if (cnt[{i}] == 1) fall[{i}] = $realtime;
""")
    f.write("  initial begin\n    #(5000000);\n")
    for i in range(nclk):
        f.write(f'    $display("out{i} period %.3f phase %.3f high %.3f", r[{i}][3]-r[{i}][2], r[{i}][0]-tl, fall[{i}]-r[{i}][0]);\n')
    f.write('    $display("locked %0d at %.0f", locked, tl);\n    $finish;\n  end\nendmodule\n')
with open(sys.argv[3], 'w') as f:
    for i in range(nclk):
        mhz = float(p['output_clock_frequency%d' % i].split()[0])
        ps = float(p.get('phase_shift%d' % i, '0 ps').split()[0])
        duty = int(p.get('duty_cycle%d' % i, '0' * 26 + '110010'), 2)
        f.write("%d %.6f %.3f %d\n" % (i, mhz, ps, duty))
print("cell", name, "outputs", nclk)
PY
iverilog -g2012 -o "$work/sim" "$work/tb.v" "$here/../../src/blocks/pll/altera_pll_sim.v"
vvp -n "$work/sim" | tee "$work/sim.txt"
python3 - "$work/sim.txt" "$work/expect.txt" <<'PY'
import sys, re
got = {}
locked = False
for l in open(sys.argv[1]):
    m = re.match(r'out(\d+) period ([\d.]+) phase ([-\d.]+) high ([\d.]+)', l)
    if m:
        got[int(m.group(1))] = tuple(float(x) for x in m.group(2, 3, 4))
    if l.startswith('locked 1'):
        locked = True
ok = locked
for l in open(sys.argv[2]):
    i, mhz, ps, duty = l.split()
    i, mhz, ps, duty = int(i), float(mhz), float(ps), int(duty)
    per = 1e6 / mhz
    if i not in got:
        ok = False; continue
    gp, gph, gh = got[i]
    good = abs(gp - per) < 0.01 and abs(gph - ps) < 0.01 and abs(gh - per * duty / 100) < 0.01
    print("out%d: %.6f MHz (want %.6f), phase %.3f ps (want %.0f), duty %.1f%% -> %s"
          % (i, 1e6 / gp, mhz, gph, ps, 100 * gh / gp, "ok" if good else "BAD"))
    ok &= good
print("pll simulation:", "PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
PY

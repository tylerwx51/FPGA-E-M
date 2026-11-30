#!/usr/bin/env python3
"""Compare `qcvfitter sta` on unfit Quartus fits with Quartus's own timing.

  compare.py <qcvfitter> <workdir> [--designs a,b] [--timing k=v,...] [--fit] [--max-err PCT]

For each design: unfit the Quartus bitstream (once, into <workdir>), run sta
on the unfit files, and compare per clock with the Quartus report of the same
fit (Slow 1100mV 100C model): worst setup slack, the worst-path delay it
implies (setup relationship - slack), and worst hold slack.

Quartus lists no fabric path in detail for these designs (fdtd2d's detailed
panels are all DDR/PHY paths), so the comparison is per clock.

--fit: grid-search route_scale (setup) and ff_th (hold) on the calibration
designs only and report the fdtd2d design with those values as held out.
--max-err: exit 1 if any setup path-delay error exceeds PCT percent (ctest).
Every qcvfitter run is capped at 8 GB virtual memory.
"""
import os
import re
import subprocess
import sys

FITLAB = '/tmp/fitlab'
BASE_TH = 270  # nextpnr-mistral's hold time, the starting point of the fit
MAIN = os.environ.get('QCV_MAIN_CHECKOUT', '/home/tyler/.t3/projects/fpga-cpu')
HERE = os.path.dirname(os.path.abspath(__file__))
DESIGNS = os.path.join(HERE, '..', 'designs')

# name: (rbf, pin, sdc, quartus sta.summary, {quartus clock: our clock}, role)
CONFIG = {
    'calib1': (f'{FITLAB}/calib1/output_files/calib.rbf', f'{FITLAB}/calib1/output_files/calib.pin',
               f'{DESIGNS}/calib1/calib.sdc', f'{FITLAB}/calib1/output_files/calib.sta.summary', {'clk': 'clk'}, 'fit'),
    'calib_logic': (f'{FITLAB}/calib_logic/output_files/calib.rbf', f'{FITLAB}/calib_logic/output_files/calib.pin',
                    f'{DESIGNS}/calib_logic/calib.sdc', f'{FITLAB}/calib_logic/output_files/calib.sta.summary',
                    {'clk': 'clk'}, 'fit'),
    'calib_arith': (f'{FITLAB}/calib_arith/output_files/calib.rbf', f'{FITLAB}/calib_arith/output_files/calib.pin',
                    f'{DESIGNS}/calib_arith/calib.sdc', f'{FITLAB}/calib_arith/output_files/calib.sta.summary',
                    {'clk': 'clk'}, 'fit'),
    'fdtd2d': (f'{MAIN}/hw/fdtd2d/build/qfit-base/base.rbf', f'{MAIN}/hw/fdtd2d/output_files/fdtd2d.pin',
               f'{MAIN}/hw/fdtd2d/fdtd2d.sdc', f'{MAIN}/hw/fdtd2d/output_files/fdtd2d.sta.summary',
               {'u_pll|general[0].gpll~PLL_OUTPUT_COUNTER|divclk': ('FPLL_0_14|outclk[0]', 'FPLL_0_14|C7'), 'clk50': 'clk50'}, 'test'),
    # A second, distinct fdtd2d fit (sof f3cdad..., rbf 53a845...; its report is
    # /tmp/fitlab/base/output_files, the uncompressed rbf is in /tmp/fitlab/e2e).
    # unfit decodes it with 4 LAB self-check differences (exit 3, K6), files complete.
    'fdtd2d_b': (f'{FITLAB}/e2e/hw/fdtd2d/build/qfit-base/base.rbf', f'{FITLAB}/base/output_files/fdtd2d.pin',
                 f'{MAIN}/hw/fdtd2d/fdtd2d.sdc', f'{FITLAB}/base/output_files/fdtd2d.sta.summary',
                 {'u_pll|general[0].gpll~PLL_OUTPUT_COUNTER|divclk': ('FPLL_0_14|outclk[0]', 'FPLL_0_14|C7'), 'clk50': 'clk50'}, 'test'),
}


def run(cmd):
    return subprocess.run(['sh', '-c', 'ulimit -v 8000000; exec "$@"', 'sh'] + cmd,
                          capture_output=True, text=True)


def quartus(summary):
    """{(kind, clock): slack_ns} for the Slow 1100mV 100C model."""
    out, t = {}, None
    for line in open(summary):
        m = re.match(r"Type\s*:\s*Slow 1100mV 100C Model (Setup|Hold) '(.*)'", line)
        if m:
            t = (m[1].lower(), m[2])
            continue
        m = re.match(r'Slack\s*:\s*(\S+)', line)
        if m and t:
            out[t] = float(m[1])
            t = None
    return out


def ours(sta_file):
    """{clock: (period_ps, wns_ps, whs_ps)} from a .sta file."""
    per, res = {}, {}
    hold, mod = {}, {}
    for line in open(sta_file):
        f = line.split()
        if not f:
            continue
        if f[0] == 'clock':
            per[f[1]] = int(f[2])
        elif f[0] == 'summary':
            res[f[1]] = int(f[2])
        elif f[0] == 'meta' and f[1] == 'hold':
            hold[f[2]] = int(f[3])
        elif f[0] == 'meta' and f[1] == 'modelled':
            mod[f[2]] = (int(f[3]), int(f[4]))
    return {c: (per[c], res[c], hold.get(c), mod.get(c, (None, None))) for c in res}


def analyse(q, work, name, timing):
    rbf, pin, sdc, summ, clocks, role = CONFIG[name]
    pre = os.path.join(work, name)
    if not os.path.exists(pre + '.route'):
        r = run([q, 'unfit', rbf, '--pin', pin, '-o', pre])
        if r.returncode not in (0, 3) or not os.path.exists(pre + '.route'):
            raise SystemExit(f'unfit {name} failed:\n{r.stderr}')
    cmd = [q, 'sta', pre + '.json', pre + '.pack', pre + '.place', pre + '.route', '--sdc', sdc,
           '-o', pre + '.sta', '--report', pre + '.rpt', '--threads', '4', '--delay-cache', os.path.join(work, 'delays.bin')]
    if timing:
        cmd += ['--timing', timing]
    r = run(cmd)
    if r.returncode:
        raise SystemExit(f'sta {name} failed:\n{r.stdout}{r.stderr}')
    qs, us = quartus(summ), ours(pre + '.sta')
    rows = []
    for qc, ucs in clocks.items():
        # our name: altera_pll output (unfit decodes the PLL) or FPLL counter (opaque PLL)
        ucs = (ucs,) if isinstance(ucs, str) else ucs
        uc = next((u for u in ucs if u in us), None)
        if uc is None or ('setup', qc) not in qs:
            continue
        period, wns, whs_all, (wns_mod, whs) = us[uc]   # modelled logic only: no placeholder block
        qslack = qs[('setup', qc)] * 1000
        qdelay = period - qslack   # same-clock worst path: relationship = period
        udelay = period - wns
        rows.append(dict(design=name, role=role, clock=uc, period=period, q_setup=qslack, u_setup=wns,
                         q_delay=qdelay, u_delay=udelay, err=(udelay - qdelay) / qdelay * 100,
                         err_mod=((period - wns_mod) - qdelay) / qdelay * 100 if wns_mod is not None else float('nan'),
                         q_hold=qs.get(('hold', qc), float('nan')) * 1000, u_hold=whs, u_hold_all=whs_all))
    return rows


def table(rows):
    print(f"{'design':12} {'role':5} {'clock':20} {'Q setup':>8} {'ours':>8} {'Q path':>8} {'ours':>8} {'err %':>7} {'(mod.)':>7} "
          f"{'Q hold':>7} {'ours':>7} {'ours incl. placeholders':>24}")
    for r in rows:
        print(f"{r['design']:12} {r['role']:5} {r['clock']:20} {r['q_setup']/1000:8.3f} {r['u_setup']/1000:8.3f} "
              f"{r['q_delay']/1000:8.3f} {r['u_delay']/1000:8.3f} {r['err']:7.1f} {r['err_mod']:7.1f} {r['q_hold']/1000:7.3f} "
              f"{(r['u_hold'] or 0)/1000:7.3f} {(r['u_hold_all'] or 0)/1000:24.3f}")


def main():
    a = sys.argv[1:]
    if len(a) < 2:
        raise SystemExit(__doc__)
    q, work = a[0], a[1]
    designs, timing, fit, max_err = list(CONFIG), '', False, None
    i = 2
    while i < len(a):
        if a[i] == '--designs':
            designs = a[i + 1].split(','); i += 2
        elif a[i] == '--timing':
            timing = a[i + 1]; i += 2
        elif a[i] == '--fit':
            fit = True; i += 1
        elif a[i] == '--max-err':
            max_err = float(a[i + 1]); i += 2
        else:
            raise SystemExit('unknown argument ' + a[i])
    designs = [d for d in designs if os.path.exists(CONFIG[d][0]) and os.path.exists(CONFIG[d][3])]
    if not designs:
        print('skipped: no reference data')
        sys.exit(77)
    os.makedirs(work, exist_ok=True)
    if fit:
        fitset = [d for d in designs if CONFIG[d][4] and CONFIG[d][5] == 'fit']
        best = None
        for rs in [x / 100 for x in range(100, 151, 2)]:
            rows = sum((analyse(q, work, d, f'route_scale={rs},ff_th={BASE_TH}') for d in fitset), [])
            sse = sum(r['err'] ** 2 for r in rows)
            print(f'route_scale {rs:.2f}: errors ' + ' '.join(f"{r['err']:+.1f}" for r in rows))
            if best is None or sse < best[0]:
                best = (sse, rs, rows)
        rs = best[1]
        # hold: shift ff_th by the mean hold error on the fit set
        rows = best[2]
        dth = sum(r['u_hold'] - r['q_hold'] for r in rows) / len(rows)
        th = int(round(BASE_TH + dth))
        timing = f'route_scale={rs},ff_th={th}'
        print(f'fitted on {",".join(fitset)}: {timing}')
    rows = sum((analyse(q, work, d, timing) for d in designs), [])
    print(f'timing overrides: {timing or "(defaults)"}')
    table(rows)
    for role in ('fit', 'test'):
        e = [abs(r['err']) for r in rows if r['role'] == role]
        if e:
            print(f'{role}: {len(e)} clocks, mean |err| {sum(e)/len(e):.1f} %, max {max(e):.1f} %')
    if max_err is not None and any(abs(r['err']) > max_err for r in rows):
        print(f'FAIL: path-delay error above {max_err} %')
        sys.exit(1)
    print('PASS')


if __name__ == '__main__':
    main()

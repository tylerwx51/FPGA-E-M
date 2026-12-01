# Quartus reference: per DSP block, the LAB tiles it talks to directly.
import sys, collections, statistics
route = sys.argv[1]
nets = []
cur = None
for line in open(route):
    t = line.split()
    if not t or t[0].startswith('#'): continue
    if t[0] == 'net':
        cur = {'root': [], 'pins': []}; nets.append(cur); continue
    if cur is None: continue
    if t[0] == 'pin':
        p = t[1]; bt, rest = p.split('.', 1); xy = rest.split(':')[0].split('.')
        cur['pins'].append((bt, int(xy[0]), int(xy[1])))
    elif len(t) == 2 and t[1] == '-':
        n = t[0].split('.'); cur['root'].append((n[0], int(n[1]), int(n[2])))
# tiles touched by each net
dspnb = collections.defaultdict(set)
for n in nets:
    tiles = set((x, y) for _, x, y in n['pins']) | set((x, y) for _, x, y in n['root'])
    if len(tiles) > 12: continue
    dsps = [(x, y) for bt, x, y in n['pins'] if bt == 'DSP']
    dsps += [(x, y) for _, x, y in n['root'] if x in (20, 32, 54, 86)]
    for d in set(dsps):
        dy = d[1] - (d[1] % 2 == (1 if d[1] > 32 else 0))  # not exact; fine for spread
        for t in tiles:
            if t[0] not in (20, 32, 54, 86): dspnb[d].add(t)
rows = []
for d, ts in sorted(dspnb.items()):
    xs = [t[0] for t in ts]; ys = [t[1] for t in ts]
    rows.append((d, min(xs), max(xs), min(ys), max(ys), len(ts)))
w = [r[2] - r[1] + 1 for r in rows]; h = [r[4] - r[3] + 1 for r in rows]
print('dsp blocks with neighbours', len(rows), 'bbox width median', statistics.median(w), 'height median', statistics.median(h))
for col in (20, 32, 54, 86):
    rr = [r for r in rows if r[0][0] == col]
    print('col', col, 'n', len(rr), 'x range median', statistics.median([r[1] for r in rr]), '..', statistics.median([r[2] for r in rr]))

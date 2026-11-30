# D2 budget (docs/tiles.md 1): LAB/M10K/DSP capacity of candidate tile shapes.
# Device column model from gates/G2/REPORT.md (matches Mistral's 4,191 LAB tiles).
M10K={5,14,26,38,41,49,58,69,76}; DSP={20,32,54,86}
MLAB={3,6,8,15,21,25,28,34,39,47,52,59,65,72,78,82,84,87}
def exists(x,y):
    if x<1 or x>88 or y<1 or y>80 or x==44: return False
    if x<=9 and not (1<=y<=14 or 32<=y<=55 or 73<=y<=80): return False
    if 45<=x<=50 and y==37: return False
    if x>=51 and y>36: return False
    return True
def lab(x,y): return exists(x,y) and x not in M10K and x not in DSP
tot=sum(lab(x,y) for x in range(1,89) for y in range(1,81)); print('LAB tiles',tot)
def labs(x0,x1,y0,y1): return sum(lab(x,y) for x in range(x0,x1+1) for y in range(y0,y1+1))
def m10k(x0,x1,y0,y1): return sum(exists(x,y) for x in range(x0,x1+1) if x in M10K for y in range(y0,y1+1))
def mlabcols(x0,x1): return [x for x in range(x0,x1+1) if x in MLAB]
for name,(x0,x1) in {'x20 band 10..26':(10,26),'x20 band 11..26':(11,26),'x32 band 27..43':(27,43),'x32 band 27..50':(27,50),'x54 band 45..66':(45,66),'x86 band 67..88':(67,88),'x54 band 45..70':(45,70),'x86 band 71..88':(71,88)}.items():
    for h in (6,8,12):
        print(f'{name:18s} h={h:2d} LAB={labs(x0,x1,2,1+h):4d} M10K={m10k(x0,x1,2,1+h):3d} MLABcols={len(mlabcols(x0,x1))}  upper LAB={labs(x0,x1,39,38+h)}')
print('left x1..50 rows', labs(1,50,1,80), ' right x51..88', labs(51,88,1,36), ' x45..50', labs(45,50,1,80))
print()
import itertools
def plan(bands, label):
    # bands: list of (x0,x1, [row starts], h)
    tiles=[]
    for x0,x1,starts,h in bands:
        for s in starts: tiles.append((x0,x1,s,s+h-1,labs(x0,x1,s,s+h-1),m10k(x0,x1,s,s+h-1)))
    n=len(tiles); L=[t[4] for t in tiles]
    used=set()
    for x0,x1,y0,y1,_,_ in tiles:
        for x in range(x0,x1+1):
            for y in range(y0,y1+1): used.add((x,y))
    rest=sum(lab(x,y) for x in range(1,89) for y in range(1,81) if (x,y) not in used)
    print(f'{label}: {n} tiles, LABs/tile min {min(L)} mean {sum(L)/n:.0f} max {max(L)}, M10K/tile min {min(t[5] for t in tiles)}; LABs left for glue {rest}')
    for A in (1004,923,880,800):
        f=[A/10/l for l in L]
        print(f'   engine {A} ALMs: fill max {max(f)*100:.0f}% mean {sum(f)/n*100:.0f}%  tiles over 90%: {sum(x>0.9 for x in f)}, over 100%: {sum(x>1 for x in f)}')
    return tiles
low=list(range(2,27,6)); up=list(range(33,76,6))
plan([(1,26,low+up,6),(27,50,low+up,6),(45,70,low[:3],6),(71,88,low[:3],6)],'P1 6-row, x20: 1..26, x32: 27..50, 3+3 right')
plan([(1,26,low+up,6),(27,50,low+up,6),(51,70,low[:3],6),(71,88,low[:3],6)],'P1b x54: 51..70')
plan([(1,26,low+up,6),(27,43,low+up,6),(45,66,low,6),(67,88,low[:1],6)],'P2 26 left (x32: 27..43) + 5+1 right')
plan([(1,26,low+up[:7],6),(27,50,low+up[:6],6),(45,66,low,6),(67,88,low[:4],6)],'P3 G2 slots: 12+11 left, 5+4 right')
plan([(1,26,[2,14,26-0][:2]+[33,45,57,69][:4],12),(27,50,[2,14]+[33,45,57][:3],12),(45,66,[2,14],12),(67,88,[2],12)],'P4 12-row 2-engine tiles (16 tiles)')
print()
def plan2(bands,label):
    tiles=[]
    for x0,x1,starts,h in bands:
        for s in starts: tiles.append((x0,x1,s,s+h-1))
    used=set((x,y) for x0,x1,y0,y1 in tiles for x in range(x0,x1+1) for y in range(y0,y1+1))
    L=[labs(*t[:2],*t[2:]) for t in tiles]
    restL=sum(lab(x,y) for x in range(1,89) for y in range(1,81) if (x,y) not in used)
    restM=sum(exists(x,y) for x in M10K for y in range(1,81) if (x,y) not in used)
    def dspb(x,y): # block bottoms
        if x in (20,32): return (y%2==0 and 2<=y<=30) or (y%2==1 and 33<=y<=79)
        if x in (54,86): return (y%2==0 and 2<=y<=30) or y in (33,35)
        return False
    restD=sum(dspb(x,y) for x in DSP for y in range(1,81) if (x,y) not in used)
    print(f'{label}: {len(tiles)} tiles; LABs/tile {sorted(set(L))}; outside tiles: LABs {restL}, M10K {restM}, DSP blocks {restD}')
    for A in (1004,923,880,800):
        f=[A/10/l for l in L]; print(f'   {A} ALMs/engine: tile fill {min(f)*100:.0f}..{max(f)*100:.0f}%; glue 5944 ALMs -> {5944/10/restL*100:.0f}% of the LABs outside tiles')
lo=[2,8,14,20,26]
plan2([(11,29,lo+[33,39,45,51,57,63,69],6),(30,50,lo+[39,45,51,57,63,69],6),(51,70,lo,6),(71,88,lo[:4],6)],'P5 (chosen): x20 11..29, x32 30..50, x54 51..70, x86 71..88; 12+11+5+4')
plan2([(11,29,lo+[33,39,45,51,57,63,69],6),(30,50,lo+[39,45,51,57,63,69],6),(51,70,lo[:4],6),(71,88,lo[:4],6)],'P5 with 31 engines')

import sys, json; sys.path.insert(0, '/home/claude/aero2/tc')
import polars as P
out = []
for c in map(float, sys.argv[2:]):
    o = P.rig_polar(c / 1.25, (4,), rots=(-16, -12, -8, -4, -2, 0, 2, 4, 8, 12), V=15, ncrit=5, split=(1.0,), te=(3,), names=('m4_%.3f' % c,))
    k = 1.25; o['cx'] *= k; o['dz'] *= k; o['ct'] *= k; o['chord'] = c
    for q in o['pol']: q['Clc'] *= k; q['Cdc'] *= k; q['My'] *= k * k
    out.append(o); print(c, [(q['rot'], round(q['Clc'], 4), round(q['Cdc'], 4)) for q in o['pol']], flush=True)
json.dump(out, open(sys.argv[1], 'w'), default=float)

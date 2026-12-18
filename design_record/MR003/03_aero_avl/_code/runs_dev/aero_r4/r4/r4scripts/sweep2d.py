"""FW r4 2-D section sweep (21 Nov 2026): free-air viscous rig polars (section.analyse, V 15, ncrit 9, the rev B / r3 method),
each rig scaled so its streamwise extent is CX_MM at car scale; polars at ct = c/1.25 (the r3 Reynolds convention), Clc reported x1.25 (car scale, per m span)."""
import sys, json, time, numpy as np
sys.path.insert(0, '/home/claude/aero2/tc')
import rig as R, section as S
CX_MM = 579.0; K = 1.25
def run(split, ang, rots=(-6, -2, 2)):
    names = ('m', 'f1', 'f2')[:len(split)]; te = (3, 2, 2)[:len(split)]
    E, a, les, ext, X = R.rig(tuple(split), ang, te_mm=te, names=tuple('u' + n for n in names))
    cxu = ext['xmax'] - ext['xmin']; c = CX_MM / 1000 / cxu; ct = c / K
    E, a, les, ext, X = R.rig(tuple(s * ct for s in split), ang, te_mm=te, names=tuple('%s_%.4f' % (n, ct) for n in names))
    cx = ext['xmax'] - ext['xmin']; L = R.at_height(les, ext, 5.0); out = []
    for rot in rots:
        r = S.analyse(E, list(ang), L, V=15, ncrit=9, ground=False, pitch_deg=rot, pivot=(0.25 * cx, 5.0), xref=0.0, zref=5.0)
        out.append(dict(rot=rot, Clc=K * r['Cl'], Cdc=K * r['Cd'], res=r['resid'], aeq=list(map(float, r['aeq']))))
    return dict(split=list(split), ang=list(ang), c_mm=1000 * K * ct, cx_mm=1000 * K * cx, dz_mm=1000 * K * (ext['zmax'] - ext['zmin']), pol=out)
if __name__ == '__main__':
    jobs = json.load(open(sys.argv[1])); res = []
    for sp, an in jobs:
        t = time.time()
        try: o = run(sp, an)
        except Exception as e: print('FAIL', sp, an, e, flush=True); continue
        res.append(o); json.dump(res, open(sys.argv[2], 'w'), default=float)
        print('%s %s c %.0f dz %.0f | %s | %.0fs' % (sp, an, o['c_mm'], o['dz_mm'], ' '.join('%+d:%.3f/%.4f' % (q['rot'], q['Clc'], q['Cdc']) for q in o['pol']), time.time() - t), flush=True)

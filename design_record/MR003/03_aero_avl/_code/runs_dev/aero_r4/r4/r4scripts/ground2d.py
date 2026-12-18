"""2-D in-ground cross-check (section.analyse ground=True, moving-ground image, same viscous decambering): r4 hole-M section vs r3 hole-M
section, both with the low point at true static 80.4 mm, polar-scale similarity (h_pol = h / (1.25 s))."""
import sys, json, numpy as np; sys.path.insert(0, '/home/claude/aero2/tc'); sys.path.insert(0, '/home/claude/aero_r4')
import rig as R, section as S, polar4 as P4, panel2d as p, r4def as D
def run(E, ang, les, pitch0, piv_rel, h_pol, rots, tag):
    X = [p.inverted_element(e.xy, e.chord, a, l) for e, a, l in zip(E, ang, les)]
    allx = np.vstack(X); cx = np.ptp(allx[:, 0]); out = []
    for rot in rots:
        for ground in (False, True):
            pv = np.array(piv_rel); Xr = [S.rotate_about(x, pv, pitch0 + rot) for x in X]; zmin = np.vstack(Xr)[:, 1].min()
            les2 = [(l[0], l[1] - zmin + h_pol) for l in les]; pv2 = (pv[0], pv[1] - zmin + h_pol)
            r = S.analyse(E, ang, les2, V=15, ncrit=9, ground=ground, pitch_deg=pitch0 + rot, pivot=pv2, xref=0.0, zref=0.0)
            out.append(dict(rot=rot, ground=ground, Clc=1.25 * r['Cl'], Cdc=1.25 * r['Cd'], res=r['resid'], cl_el=list(map(float, r['Cl_el']))))
            print('%s rot %+d %s Clc %.4f Cdc %.4f res %.0e cl_el %s' % (tag, rot, 'ground' if ground else 'free  ', 1.25 * r['Cl'], 1.25 * r['Cd'], r['resid'], np.round(r['Cl_el'], 2)), flush=True)
    return out
o = D.entries()['M']
El, ang0, les0, piv, ct = P4.geometry('D', [0.57, 0.43], [4, 28], 579)
_, _, Xm, ext = P4.setting(El, ang0, les0, piv, 0)
pv_pol = np.array(o['pv']) / 1.25 + [ext['xmin'], 0.0]           # rotscale pivot back to rig metres
res = dict(r4=run(El, ang0, les0, D.DELTA, pv_pol, 0.0804 / (1.25 * o['s']), (-6, -3, 0, 3), 'r4M'))
E3, a3, les3, ext3, X3 = R.rig((0.57 * 0.4, 0.43 * 0.4), (4, 24), te_mm=(3, 2), names=('fwmain', 'fwflap'))
res['r3'] = run(E3, [4, 24], les3, 0.0, (0.25 * (ext3['xmax'] - ext3['xmin']), 0.0), 0.0804 / 1.25, (-6, -3, 0, 3), 'r3M')
json.dump(res, open('ground2d.json', 'w'), default=float)

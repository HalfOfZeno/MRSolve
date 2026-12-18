"""FW r4 2-D free-air viscous polars (section.analyse, V 15, ncrit 9 = rev B / r3 FW method), polars at ct = c/1.25 then scaled x1.25
(the r3 Reynolds convention). Base rig by the rig gap / overlap rule; other flap settings by rotating the LAST element about its camber
point at 12 % chord with the other elements fixed (the r3 CAD pivot method, fw_pol_r3.py). Output entries at CAR scale."""
import sys, json, numpy as np
sys.path.insert(0, '/home/claude/aero2/tc')
import rig as R, section as S, panel2d as p
K = 1.25; ROTS = (-16, -12, -8, -4, -2, 0, 2, 4, 8)
def camber_unit(xy, f):
    xy = np.asarray(xy); i0 = int(np.argmin(xy[:, 0])); up, lo = xy[:i0 + 1][::-1], xy[i0:]
    return np.array([f, 0.5 * (np.interp(f, up[:, 0], up[:, 1]) + np.interp(f, lo[:, 0], lo[:, 1]))])
def to_elem(u, chord, ang, le):
    v = np.array([u[0], -u[1]]) * chord; a = np.radians(ang); Rm = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]); return Rm @ v + np.asarray(le)
def geometry(tag, split, ang, cx_mm):
    n = len(split); names = tuple('%s_%s%d' % (tag, 'e', k) for k in range(n)); te = (3, 2, 2)[:n]
    E, a, les, ext, X = R.rig(tuple(split), ang, te_mm=te, names=tuple(x + 'u' for x in names))
    ct = cx_mm / 1000.0 / (ext['xmax'] - ext['xmin']) / K
    E, a, les, ext, X = R.rig(tuple(s * ct for s in split), ang, te_mm=te, names=names)
    piv = to_elem(camber_unit(E[-1].xy, 0.12), E[-1].chord, ang[-1], les[-1])
    return E, list(ang), les, piv, ct
def setting(E, ang, les, piv, d):
    les2 = list(les[:-1]) + [tuple(S.rotate_about(np.array([les[-1]]), piv, d)[0])]; ang2 = list(ang[:-1]) + [ang[-1] + d]
    X = [p.inverted_element(e.xy, e.chord, a_, l_) for e, a_, l_ in zip(E, ang2, les2)]; allx = np.vstack(X)
    ext = dict(xmin=allx[:, 0].min(), xmax=allx[:, 0].max(), zmin=allx[:, 1].min(), zmax=allx[:, 1].max())
    return ang2, les2, X, ext
def polar(tag, split, ang, cx_mm, dflap=(0,), rots=ROTS):
    E, ang0, les0, piv, ct = geometry(tag, split, ang, cx_mm); out = []
    for d in dflap:
        ang2, les2, X, ext = setting(E, ang0, les0, piv, d); cx = ext['xmax'] - ext['xmin']; L = R.at_height(les2, ext, 5.0)
        gaps = [1000 * K * min(np.min(np.linalg.norm(X[k] - q, axis=1)) for q in X[k + 1]) for k in range(len(X) - 1)]
        pol = []
        for rot in rots:
            r = S.analyse(E, ang2, L, V=15, ncrit=9, ground=False, pitch_deg=rot, pivot=(0.25 * cx, 5.0), xref=0.0, zref=5.0)
            pol.append(dict(rot=rot, Clc=K * r['Cl'], Cdc=K * r['Cd'], My=K * K * r['My'], aeq=list(map(float, r['aeq'])), cl_el=list(map(float, r['Cl_el'])), res=float(r['resid'])))
            print('%s d%+g rot %+d Clc %.4f Cdc %.4f res %.0e' % (tag, d, rot, pol[-1]['Clc'], pol[-1]['Cdc'], r['resid']), flush=True)
        # low point x from the main LE (rig origin) and section geometry at car scale (main LE = rig (0,0))
        allx = np.vstack(X); il = int(np.argmin(allx[:, 1]))
        out.append(dict(tag=tag, split=list(split), ang=ang2, dflap=d, ct=K * ct, cx=K * cx, dz=K * (ext['zmax'] - ext['zmin']), pol=pol,
                        x_low_from_le=K * float(allx[il, 0]), xmin=K * ext['xmin'], xmax=K * ext['xmax'], zmin=K * ext['zmin'], zmax=K * ext['zmax'],
                        pivot=[K * float(piv[0]), K * float(piv[1])], gaps_mm=gaps, chords=[K * e.chord for e in E], les=[[K * l[0], K * l[1]] for l in les2]))
    return out
if __name__ == '__main__':
    spec = json.loads(sys.argv[2]); res = []
    for s in spec:
        res += polar(*s); json.dump(res, open(sys.argv[1], 'w'), default=float)

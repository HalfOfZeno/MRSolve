"""MR003 aero map r3 (21 Nov 2026): 2-D viscous polars of the FRONT wing with the flap on the r3 CAD pivot (main fixed).
rev B (fw_pol.json) placed the flap for each hole by the rig gap / overlap rule (main moved, TE re-anchored at -346).
r3 CAD: flap rotates about its camber point at 12 % chord (car X -514.21, Z 163.20 at hFW0 90); base = rig (4, 24) = rev B M.
Polars at ct 0.400 like rev B (scaled x1.25 in the map, as rev B). Same solver as polars.rig_polar with V 15, ncrit 9: these reproduce the rev B fw_pol.json M row exactly (checked: rot 0 1.0672, rot -8 0.8142)."""
import sys, json, numpy as np
sys.path.insert(0, '/home/claude/aero2/tc')
import rig as R, section as S, panel2d as p, polars as PO
CT = 0.4; SPL = (0.57, 0.43); ROTS = (-12, -8, -4, -2, 0, 2, 4, 8)      # the rev B fw_pol.json rotation list
ch = tuple(s * CT for s in SPL)
E, a24, les24, ext24, X24 = R.rig(ch, (4, 24), te_mm=(3, 2), names=('fwmain', 'fwflap'))
def camber_unit(xy, f):
    xy = np.asarray(xy); i0 = int(np.argmin(xy[:, 0])); up, lo = xy[:i0 + 1][::-1], xy[i0:]
    return np.array([f, 0.5 * (np.interp(f, up[:, 0], up[:, 1]) + np.interp(f, lo[:, 0], lo[:, 1]))])
def to_elem(u, chord, ang, le):
    v = np.array([u[0], -u[1]]) * chord; a = np.radians(ang); Rm = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]); return Rm @ v + np.asarray(le)
PIV = to_elem(camber_unit(E[1].xy, 0.12), E[1].chord, 24, les24[1])
def geom(af):
    le1 = S.rotate_about(np.array([les24[1]]), PIV, af - 24)[0]; les = [les24[0], tuple(le1)]
    X = [p.inverted_element(E[0].xy, E[0].chord, 4, les[0]), p.inverted_element(E[1].xy, E[1].chord, af, les[1])]
    allx = np.vstack(X); ext = dict(xmin=allx[:, 0].min(), xmax=allx[:, 0].max(), zmin=allx[:, 1].min(), zmax=allx[:, 1].max())
    return les, ext, X
if __name__ == '__main__':
    # check 1: flap(24) == rig(4,24); check 2: rotating the 24 deg flap nodes about PIV equals the rebuilt flap
    les, ext, X = geom(24); print('check 24 vs rig: %.2e m' % np.abs(X[1] - X24[1]).max())
    for af in (20, 32):
        les, ext, X = geom(af); Xr = S.rotate_about(X24[1], PIV, af - 24); print('check %d rot vs rebuilt: %.2e m; gap to main %.2f mm (x1.25)' % (af, np.abs(X[1] - Xr).max(), 1250 * min(np.min(np.linalg.norm(X[0] - q, axis=1)) for q in X[1])))
    print('pivot (rig, ct 0.4) x %.5f z %.5f' % tuple(PIV), flush=True)
    out = []
    for af in [float(a) for a in sys.argv[2:]]:
        les, ext, X = geom(af); cx = ext['xmax'] - ext['xmin']; L = R.at_height(les, ext, 5.0)
        # xref: main LE (rig origin) at height 5 -> moments about the fixed main LE, as rev B (main LE = rig origin)
        zsh = 5.0 - ext['zmin']; pol = []
        for rot in ROTS:
            r = S.analyse(E, [4, af], L, V=15, ncrit=9, ground=False, pitch_deg=rot, pivot=(0.25 * cx, 5.0), xref=0.0, zref=5.0)
            pol.append(dict(rot=rot, Clc=r['Cl'], Cdc=r['Cd'], My=r['My'], aeq=list(r['aeq']), cl_el=list(r['Cl_el']), res=r['resid']))
            print('flap %g rot %+d Clc %.4f Cdc %.4f res %.0e' % (af, rot, r['Cl'], r['Cd'], r['resid']), flush=True)
        out.append(dict(ct=CT, ang=[4, af], cx=cx, dz=ext['zmax'] - ext['zmin'], split=list(SPL), pol=pol, pivot_rig=list(map(float, PIV)), xmin_rig=float(ext['xmin']), xmax_rig=float(ext['xmax']), zmin_rig=float(ext['zmin']), note='r3 pivot geometry'))
        json.dump(out, open(sys.argv[1], 'w'), default=float)

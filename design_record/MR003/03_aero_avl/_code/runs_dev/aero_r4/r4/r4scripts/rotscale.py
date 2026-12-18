"""rigidly re-incidenced (delta deg, nose-down +) and scaled (s) copy of a polar4 entry: same 2-D section, read at rot + delta."""
import sys, json, numpy as np; sys.path.insert(0, '/home/claude/aero_r4'); sys.path.insert(0, '/home/claude/aero2/tc')
import polar4 as P4, section as S
def geom_nodes(e):
    E, ang0, les0, piv, ct = P4.geometry(e['tag'], e['split'], [a - (e['dflap'] if k == len(e['ang']) - 1 else 0) for k, a in enumerate(e['ang'])], e['cx'] * 1000 * (1 if e['dflap'] == 0 else 1))
    return E, ang0, les0, piv, ct
def nodes(e):
    # rebuild the section at polar (ct) scale with the setting, return car-scale node list (main LE at origin)
    base = [a for a in e['ang']]; base[-1] -= e['dflap']
    E, ang0, les0, piv, ct = P4.geometry(e['tag'], e['split'], base, e['base_cx_mm'] if 'base_cx_mm' in e else None)
    ang2, les2, X, ext = P4.setting(E, ang0, les0, piv, e['dflap']); return [1.25 * x for x in X]
def rotscale(e, X, delta, dzmax=0.250, cxmax=0.579, pv=None, s_fix=None, ref=None):
    c = np.vstack(X); cx0 = c[:, 0].max() - c[:, 0].min()
    if pv is None: pv = np.array([c[:, 0].min() + 0.25 * cx0, 0.0])
    Xr = [S.rotate_about(x, pv, delta) for x in X]       # inverted section: nose-down incidence + = LE down
    a = np.vstack(Xr); cx, dz = np.ptp(a[:, 0]), np.ptp(a[:, 1])
    s = s_fix if s_fix else min(dzmax / dz, cxmax / cx)
    o0 = np.array([a[:, 0].min(), a[:, 1].min()]) if ref is None else np.asarray(ref)
    o = json.loads(json.dumps(e)); o['tag'] = '%s_d%g' % (e['tag'], delta); o['delta'] = delta; o['s'] = s
    o['cx'], o['dz'] = s * cx, s * dz; o['xmin'] = s * (a[:, 0].min() - o0[0]); o['xmax'] = s * (a[:, 0].max() - o0[0]); o['zmin'] = s * (a[:, 1].min() - o0[1]); o['zmax'] = s * (a[:, 1].max() - o0[1]); il = int(np.argmin(a[:, 1])); o['x_low_from_le'] = s * (a[il, 0] - o0[0]); o['pv'] = list(map(float, pv)); o['o0'] = list(map(float, o0))
    o['chords'] = [s * ch for ch in e['chords']]; o['nodes'] = [(s * (x - o0)).tolist() for x in Xr]
    rot = np.array([q['rot'] for q in e['pol']], float); newp = []
    for q in e['pol']:
        r2 = q['rot'] - delta
        newp.append(dict(rot=r2, Clc=s * q['Clc'], Cdc=s * q['Cdc'], My=s * s * q['My']))
    o['pol'] = newp; return o

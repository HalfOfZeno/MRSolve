"""FSG 2006 autocross: centreline (midline of the pylon boundaries) and the
supplied ideal (racing) line.  python3 -I build_fsg2006.py"""
import os, sys
import numpy as np
from scipy.spatial import cKDTree
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import geom, trackstats as TS
from build_segment_tracks import meta_common

ROOT = os.path.dirname(HERE)
D = '/mnt/user-data/uploads/Track_Layout_AutoX_2006/'
LIC = 'user-supplied FSG 2006 autocross layout files (origin: FSG / team survey; no licence stated) - internal use'


def readdat(fn):
    rows = []
    for line in open(fn):
        p = line.split()
        try: rows.append([float(p[0]), float(p[1])])
        except (ValueError, IndexError): rows.append(None)
    return rows


def seg_intersect(P, d, A, B):
    """ray P + t d with segment polylines A->B (arrays); returns min |t| hit"""
    e = B - A
    den = d[0] * e[:, 1] - d[1] * e[:, 0]
    ok = np.abs(den) > 1e-12
    w = A - P
    t = np.where(ok, (w[:, 0] * e[:, 1] - w[:, 1] * e[:, 0]) / np.where(ok, den, 1), np.nan)
    u = np.where(ok, (w[:, 0] * d[1] - w[:, 1] * d[0]) / np.where(ok, den, 1), np.nan)
    hit = ok & (u >= 0) & (u <= 1) & (np.abs(t) < 8)
    if not hit.any(): return None
    i = np.argmin(np.where(hit, np.abs(t), np.inf))
    return t[i]


def main():
    raw = readdat(D + 'ideal line.dat')
    pyl = [r for r in raw[:8] if r is not None]
    ideal = np.array([r for r in raw[8:] if r is not None])
    inner = np.array([r for r in readdat(D + 'inner boundary.dat') if r is not None])
    outer = np.array([r for r in readdat(D + 'outer boundary.dat') if r is not None])
    # closed polylines
    Ai, Bi = inner, np.roll(inner, -1, axis=0); Ao, Bo = outer, np.roll(outer, -1, axis=0)
    ref = geom.fit_xy(ideal, True, 0.05, ds_fine=1.0)
    mids = []; widths = []
    for it in range(2):
        mids = []; widths = []
        for x, y, th in zip(ref['x'], ref['y'], ref['theta']):
            P = np.array([x, y]); n = np.array([-np.sin(th), np.cos(th)])
            t1 = seg_intersect(P, n, Ai, Bi); t2 = seg_intersect(P, n, Ao, Bo)
            if t1 is None or t2 is None: continue
            mids.append(P + n * 0.5 * (t1 + t2)); widths.append(abs(t2 - t1))
        mids = np.array(mids)
        ref = geom.fit_xy(mids, True, 0.10, ds_fine=1.0)     # iterate with the centreline's own normals
    widths = np.array(widths)
    cl = geom.xy_to_track(mids, True, 0.10)
    # pylon spacing (slalom)
    P = np.array(pyl); sp = np.hypot(*np.diff(P, axis=0).T)
    # the 4-pylon slalom sits ON the lane centreline, so the centreline runs straight
    # through it; superpose the generator's driven slalom path (generateRuleTrack
    # slalomSegs: y = A(cos(pi u/p) - 1), A = 1.2 m, nHalf = number of cones = 4)
    # centred on the pylons. Zero net heading/offset -> closure unaffected.
    from scipy.spatial import cKDTree
    _, ip = cKDTree(np.column_stack([cl['x'], cl['y']])).query(P)
    s_mid = cl['s'][ip].mean(); p_sl = float(sp.mean()); A_sl = 1.2; nH = 4
    u = cl['s'] + 0.5 * (cl['s'][1] - cl['s'][0]) - (s_mid - nH * p_sl / 2)
    inside = (u >= 0) & (u <= nH * p_sl)
    cl['kappa_noslalom'] = cl['kappa'].copy()
    cl['kappa'] = cl['kappa'] + np.where(inside, -A_sl * (np.pi / p_sl) ** 2 * np.cos(np.pi * u / p_sl), 0.0)
    cl['kappa'], ci2 = geom.close_loop(cl['s'], cl['kappa'], cl['L'])
    cl['x'], cl['y'], _h, _e = geom.xy_from_kappa(cl['s'], cl['kappa'], True, cl['L'], theta0=np.arctan2(cl['y'][1] - cl['y'][0], cl['x'][1] - cl['x'][0]), x0=cl['x'][0], y0=cl['y'][0])
    cl['info']['slalom_superposed'] = {'s_range_m': [float(s_mid - nH * p_sl / 2), float(s_mid + nH * p_sl / 2)], 'spacing_m': p_sl, 'A_m': A_sl, 'n_half_waves': nH,
                                       'closure_after': ci2}
    out = os.path.join(ROOT, 'data/fsg2006')
    res = {}
    cl['kappa_raw'] = cl['kappa_noslalom']
    for slug, tr, kind, noise in [('fsg2006_autocross', cl, 'centreline', 0.10)]:
        st, F, spx = TS.summarize(tr, (tr['x'], tr['y']))
        wmin = float(np.percentile(widths, 1))
        rc = TS.rule_check(st, 'autocross')
        rc['width_min_3m'] = {'value_m': wmin, 'pass': None, 'note': 'boundary separation median %.2f m, p1 %.2f m, min %.2f m; the .dat boundaries may be drivable-path limits rather than pylon lines, so not judged' % (np.median(widths), wmin, widths.min())}
        valid = {'centreline_fit_rms_m': tr['info']['fit_rms_m'], 'centreline_fit_max_m': tr['info']['fit_max_m'],
                 'kappa_to_xy_recon_rms_m': tr['info']['recon_rms_m'], 'kappa_to_xy_recon_max_m': tr['info']['recon_max_m'],
                 'closure': tr['info'].get('closure'), 'width_m_p1_p50_p99': np.percentile(widths, [1, 50, 99]).round(2).tolist(),
                 'pylon_slalom_spacing_m': sp.round(2).tolist(), 'n_midpoints': int(len(mids))}
        meta = meta_common('FSG 2006 Autocross (centreline)', 'Formula Student Germany (Hockenheim)', 2006, 'autocross', True, tr['L'], D, LIC,
                           'midline of inner/outer pylon boundaries: normals of the (smoothed) ideal line intersected with both boundary polylines, '
                           'iterated once with the centreline normals; quintic smoothing spline (noise 0.10 m); exact heading -> 1 m nodes; closure correction',
                           valid, 'H', 'none (files in metres)',
                           'layout drawn as a closed loop (start = finish at the origin); for a standing-start AX run open it at s = 0. '
                           'The 4-pylon slalom (cones on the centreline) is represented by the generator slalom weave superposed on the centreline (A = 1.2 m); '
                           'kappa_raw_1pm holds the centreline before the weave/closure. '
                           'Slalom: 4 pylons at %.2f m spacing (from the pylon list); width = boundary-to-boundary distance (median 3.2 m; 1.5-2 m at a few pinch points - the boundaries may be car-path limits, unverified)' % sp.mean(),
                           st, rc, {'width_m_min_p1': wmin, 'width_m_median': float(np.median(widths)), 'excluded': False,
                                    'slalom_pylons_xy_m': P.tolist()})
        geom.write_track(out, slug, tr, meta)
        res[slug] = meta
    # ideal line, separately (racing line: NOT for the centreline ensemble)
    il = geom.xy_to_track(ideal, True, 0.05)
    st, F, spx = TS.summarize(il, (il['x'], il['y']))
    rc = TS.rule_check(st, 'autocross')
    valid = {'fit_rms_m': il['info']['fit_rms_m'], 'recon_rms_m': il['info']['recon_rms_m'], 'closure': il['info'].get('closure')}
    meta = meta_common('FSG 2006 Autocross (supplied ideal line)', 'Formula Student Germany (Hockenheim)', 2006, 'autocross', True, il['L'], D + 'ideal line.dat', LIC,
                       'supplied racing line x,y -> smoothing spline (noise 0.05 m) -> 1 m nodes; closure correction', valid, 'H', 'none',
                       'RACING LINE, not centreline: use to validate optimize_racing_line.m, not as an ensemble course', st, rc,
                       {'variant': 'racing_line', 'excluded': True})
    geom.write_track(out, 'fsg2006_autocross_idealline', il, meta)
    print('centreline', round(cl['L'], 1), 'ideal', round(il['L'], 1), 'width p1/p50', np.percentile(widths, [1, 50]), 'pylons', sp,
          cl['info'], res['fsg2006_autocross']['stats']['vavg_proxyB_mps'], meta['stats']['vavg_proxyB_mps'])


if __name__ == '__main__':
    main()

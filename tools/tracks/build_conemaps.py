"""FS driverless cone maps (StarkStrom Augsburg fsd_racetrack_dataset, LGPL-3.0)
-> centrelines.  Left/right boundaries are ordered cone-ID lists; centreline
= midline of the two (linear) cone polylines found by intersecting normals of
a reference line with both, iterated once with the centreline's normals.
python3 -I build_conemaps.py"""
import os, sys, re
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import geom, trackstats as TS
from build_segment_tracks import meta_common
from build_fsg2006 import seg_intersect

ROOT = os.path.dirname(HERE)
DS = os.path.join(ROOT, 'ext/fsd_racetrack_dataset/dataset')
URL = 'https://github.com/iv461/fsd_racetrack_dataset'
LIC = 'LGPL-3.0 (fsd_racetrack_dataset, I. Ivanov & C. Markgraf, StarkStrom Augsburg; cite arXiv:2405.16369)'
DATES = {1: '2019-07-14', 2: '2021-07-04', 3: '2022-06-26', 4: '2022-07-17', 5: '2021-08-10', 6: '2022-08-13', 7: '2022-08-19', 8: '2023-08-06', 9: 'n/a'}


def load_yaml_simple(fn):
    """tiny parser for these files: 'id:' then '- x' '- y' (cone map) or 'left:'/'right:' lists"""
    d = {}; key = None
    for line in open(fn):
        line = line.rstrip()
        if not line: continue
        m = re.match(r'^(\w+):\s*$', line)
        if m:
            key = m.group(1); d[key] = []; continue
        m = re.match(r'^-\s*(\S+)', line.strip())
        if m and key is not None:
            d[key].append(float(m.group(1)))
    return d


def resample_closed(P, ds):
    Q = np.vstack([P, P[:1]]); s = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(Q, axis=0).T))])
    t = np.arange(0, s[-1], ds)
    return np.column_stack([np.interp(t, s, Q[:, 0]), np.interp(t, s, Q[:, 1])]), s[-1]


def centreline(Lc, Rc):
    A1, B1 = Lc, np.roll(Lc, -1, axis=0); A2, B2 = Rc, np.roll(Rc, -1, axis=0)
    # reference: midpoints of left cones' nearest right-polyline points
    l, _ = resample_closed(Lc, 0.5); r, _ = resample_closed(Rc, 0.5)
    from scipy.spatial import cKDTree
    _, j = cKDTree(r).query(l)
    ref_xy = 0.5 * (l + r[j])
    ref = geom.fit_xy(ref_xy, True, 0.5, ds_fine=1.0)
    for it in range(2):
        mids = []; w = []
        for x, y, th in zip(ref['x'], ref['y'], ref['theta']):
            P = np.array([x, y]); n = np.array([-np.sin(th), np.cos(th)])
            t1 = seg_intersect(P, n, A1, B1); t2 = seg_intersect(P, n, A2, B2)
            if t1 is None or t2 is None: continue
            mids.append(P + 0.5 * (t1 + t2) * n); w.append(abs(t1 - t2))
        mids = np.array(mids)
        ref = geom.fit_xy(mids, True, 0.25, ds_fine=1.0)
    return mids, np.array(w)


def main():
    out = os.path.join(ROOT, 'data/fsd_conemaps')
    res = []
    for k in range(1, 10):
        cm = load_yaml_simple(os.path.join(DS, 'cone_map_%d.yaml' % k))
        bd = load_yaml_simple(os.path.join(DS, 'boundaries_%d.yaml' % k))
        pos = {int(float(kk)): np.array(v) for kk, v in cm.items()}
        Lc = np.array([pos[int(i)] for i in bd['left']]); Rc = np.array([pos[int(i)] for i in bd['right']])
        if np.hypot(*(Lc[0] - Lc[-1])) < 1e-6: Lc = Lc[:-1]
        if np.hypot(*(Rc[0] - Rc[-1])) < 1e-6: Rc = Rc[:-1]
        mids, w = centreline(Lc, Rc)
        tr = geom.xy_to_track(mids, True, 0.25)
        # driving direction: left boundary must be on the left (+kappa side) -> check sign
        from scipy.spatial import cKDTree
        i = len(tr['x']) // 3
        n = np.array([-np.sin(np.arctan2(tr['y'][i + 1] - tr['y'][i], tr['x'][i + 1] - tr['x'][i])), np.cos(np.arctan2(tr['y'][i + 1] - tr['y'][i], tr['x'][i + 1] - tr['x'][i]))])
        dl = cKDTree(Lc).query(np.array([tr['x'][i], tr['y'][i]]) + 1.5 * n)[0]; dr = cKDTree(Rc).query(np.array([tr['x'][i], tr['y'][i]]) + 1.5 * n)[0]
        flipped = False
        if dr < dl:      # we are running backwards: reverse the centreline
            tr = geom.xy_to_track(mids[::-1], True, 0.25); flipped = True
        st, F, sp = TS.summarize(tr, (tr['x'], tr['y']))
        wmin = float(np.percentile(w, 2))
        rc = TS.rule_check(st, 'autocross', width_m=wmin)
        slug = 'fsd_track%d' % k
        valid = {'n_cones_left_right': [len(Lc), len(Rc)], 'cone_accuracy_m': '0.2-0.3 (dataset README)',
                 'centreline_fit_rms_m': tr['info']['fit_rms_m'], 'recon_rms_m': tr['info']['recon_rms_m'], 'closure': tr['info'].get('closure'),
                 'width_m_p2_p50_p98': np.percentile(w, [2, 50, 98]).round(2).tolist(), 'reversed_to_keep_left_boundary_on_left': flipped}
        meta = meta_common('FSD test track %d (%s)' % (k, DATES[k]), 'StarkStrom Augsburg driverless TEST layout (not a competition course)', DATES[k][:4] if k != 9 else None,
                           'other', True, tr['L'], URL + '/tree/main/dataset (cone_map_%d.yaml, boundaries_%d.yaml)' % (k, k), LIC,
                           'cone map + annotated left/right boundary IDs -> linear cone polylines -> normal-intersection midline (2 iterations) -> '
                           'quintic smoothing spline (noise 0.25 m) -> 1 m nodes -> closure correction', valid, 'M', 'none (metres)',
                           'Driverless test-day layout from SLAM maps: real FS-style cone course but NOT an event course; small loops (trackdrive-like). '
                           'Rule check run against the AX limits for information only.', st, rc,
                           {'width_m_p2': wmin, 'width_m_median': float(np.median(w)), 'excluded': True,
                            'left_cones_xy': Lc.round(3).tolist(), 'right_cones_xy': Rc.round(3).tolist()})
        geom.write_track(out, slug, tr, meta)
        res.append((slug, tr['L'], np.median(w), st['R_min_apex_m'], st['vavg_proxyB_mps'], tr['info']['closure']['raw_gap_m']))
    for r in res: print(r)


if __name__ == '__main__':
    main()

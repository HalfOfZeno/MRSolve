"""Shared geometry for the MRSolve real-track library.

Conventions (match track/build_track.m):
  * nodes every ds ~= 1 m (ds = L / round(L)); node i's curvature applies to
    the segment i -> i+1 and is the exact average of the heading change over
    that segment (boxcar of the heading, like build_track's transition code)
  * kappa > 0 = LEFT turn (counter-clockwise)
  * closed track: nodes s = 0 .. L - ds (ds wraps to node 1)
    open track:   nodes s = 0 .. L (last node is the finish, ds = 0)
  * x, y integrated from kappa with the midpoint heading (same as build_track)
"""
import json, os
import numpy as np
from scipy import interpolate


# ---------------------------------------------------------------- s/kappa
def heading_from_segments(L, k):
    """piecewise-constant curvature segments -> (s_b, theta_b) breakpoints"""
    sb = np.concatenate([[0.0], np.cumsum(L)])
    tb = np.concatenate([[0.0], np.cumsum(np.asarray(k) * np.asarray(L))])
    return sb, tb


def nodes_from_heading(sb, tb, closed, ds_target=1.0):
    """exact segment-averaged curvature on a uniform node mesh"""
    Ltot = sb[-1]
    N = max(2, int(round(Ltot / ds_target)))
    ds = Ltot / N
    s = np.arange(N + 1) * ds
    th = np.interp(s, sb, tb)
    kap = np.diff(th) / ds                      # N values, segment i -> i+1
    if closed:
        return s[:N], kap, ds, Ltot
    return s, np.append(kap, kap[-1]), ds, Ltot


def xy_from_kappa(s, kap, closed, Ltot, theta0=0.0, x0=0.0, y0=0.0):
    N = len(s)
    ds = np.diff(s)
    ds = np.append(ds, (Ltot - s[-1]) if closed else 0.0)
    x = np.zeros(N); y = np.zeros(N); h = np.zeros(N); h[0] = theta0; x[0] = x0; y[0] = y0
    for i in range(1, N):
        dth = kap[i - 1] * ds[i - 1]
        h[i] = h[i - 1] + dth
        x[i] = x[i - 1] + ds[i - 1] * np.cos(h[i - 1] + dth / 2)
        y[i] = y[i - 1] + ds[i - 1] * np.sin(h[i - 1] + dth / 2)
    if closed:
        dth = kap[-1] * ds[-1]
        xe = x[-1] + ds[-1] * np.cos(h[-1] + dth / 2); ye = y[-1] + ds[-1] * np.sin(h[-1] + dth / 2)
        he = h[-1] + dth
        return x, y, h, (xe, ye, he)
    return x, y, h, None


def closure_errors(s, kap, Ltot):
    x, y, h, end = xy_from_kappa(s, kap, True, Ltot)
    turn = end[2]
    target = 2 * np.pi * np.sign(turn) if abs(turn) > 0.5 else 0.0
    return np.array([end[0] - x[0], end[1] - y[0], turn - target]), turn


def close_loop(s, kap, Ltot, iters=8):
    """minimum-norm curvature correction dk so that a CLOSED track closes in
    heading (total = +-360 deg) and position. Gauss-Newton on the 3 closure
    equations; J rows: d(theta_end)/dk_i = ds_i, d(x_end)/dk_i = -ds_i (y_end - y_mid_i),
    d(y_end)/dk_i = ds_i (x_end - x_mid_i). Returns corrected kappa and info."""
    ds = np.append(np.diff(s), Ltot - s[-1])
    k = kap.copy()
    e0, turn0 = closure_errors(s, k, Ltot)
    for _ in range(iters):
        x, y, h, end = xy_from_kappa(s, k, True, Ltot)
        e, _t = closure_errors(s, k, Ltot)
        if np.all(np.abs(e[:2]) < 1e-4) and abs(e[2]) < 1e-7:
            break
        xm = x + 0.5 * ds * np.cos(h); ym = y + 0.5 * ds * np.sin(h)
        J = np.vstack([-ds * (end[1] - ym), ds * (end[0] - xm), ds])
        dk = J.T @ np.linalg.solve(J @ J.T, -e)
        k = k + dk
    e1, turn1 = closure_errors(s, k, Ltot)
    d = k - kap
    info = {'raw_gap_m': float(np.hypot(e0[0], e0[1])), 'raw_turn_deg': float(np.degrees(turn0)),
            'raw_heading_error_deg': float(np.degrees(e0[2])),
            'corr_rms_1pm': float(np.sqrt(np.mean(d ** 2))), 'corr_max_1pm': float(np.max(np.abs(d))),
            'corr_equiv_radius_m': float(1 / max(np.max(np.abs(d)), 1e-12)),
            'final_gap_m': float(np.hypot(e1[0], e1[1])), 'final_heading_error_deg': float(np.degrees(e1[2]))}
    return k, info


# ---------------------------------------------------------------- x,y -> s/kappa
def dedupe(xy, closed):
    xy = np.asarray(xy, float)
    keep = np.r_[True, np.hypot(*np.diff(xy, axis=0).T) > 1e-6]
    xy = xy[keep]
    if closed and np.hypot(*(xy[-1] - xy[0])) < 1e-6:
        xy = xy[:-1]
    return xy


def fit_xy(xy, closed, noise_m, ds_fine=0.25):
    """smoothing spline through x,y (s = N noise^2), returns dense uniform
    arc-length samples (x,y,theta unwrapped, s) of the smoothed curve."""
    xy = dedupe(xy, closed)
    if closed:
        pts = np.vstack([xy, xy[:1]])
    else:
        pts = xy
    seg = np.hypot(*np.diff(pts, axis=0).T)
    u = np.concatenate([[0], np.cumsum(seg)])
    n = len(pts)
    tck, _ = interpolate.splprep([pts[:, 0], pts[:, 1]], u=u, s=n * noise_m ** 2, per=1 if closed else 0, k=5 if n > 20 else 3)
    uu = np.linspace(u[0], u[-1], int(np.ceil(u[-1] / 0.05)) + 1)
    X, Y = interpolate.splev(uu, tck)
    sd = np.concatenate([[0], np.cumsum(np.hypot(np.diff(X), np.diff(Y)))])
    Ltot = sd[-1]
    M = int(np.ceil(Ltot / ds_fine))
    sf = np.linspace(0, Ltot, M + 1)
    uf = np.interp(sf, sd, uu)
    X, Y = interpolate.splev(uf, tck)
    dX, dY = interpolate.splev(uf, tck, der=1)
    th = np.unwrap(np.arctan2(dY, dX))
    # residual of the input points to the smoothed curve
    tree_pts = np.column_stack([X, Y])
    from scipy.spatial import cKDTree
    dist, _ = cKDTree(tree_pts).query(xy)
    return {'s': sf, 'x': X, 'y': Y, 'theta': th, 'L': Ltot, 'fit_rms_m': float(np.sqrt(np.mean(dist ** 2))),
            'fit_max_m': float(dist.max()), 'tck': tck}


def limit_curvature(k, kmax, closed):
    """heading-preserving curvature limiter: the excess over kmax at a node
    is moved half to each neighbour (repeat until none exceeds). The total
    heading change is unchanged; the corner is rounded to R >= 1/kmax."""
    k = k.copy(); n_hit = int(np.sum(np.abs(k) > kmax)); n = len(k)
    for _ in range(20000):
        idx = np.where(np.abs(k) > kmax + 1e-12)[0]
        if not len(idx): break
        for i in idx:
            ex = k[i] - np.sign(k[i]) * kmax; k[i] -= ex
            for j in (i - 1, i + 1):
                if closed: k[j % n] += ex / 2
                elif 0 <= j < n: k[j] += ex / 2
                else: k[i] += ex / 2
    return k, n_hit


RMIN_FLOOR = 3.0      # m, = import_gps_track.m default min_radius_m; FS 9 m outside dia with a 3 m lane


def xy_to_track(xy, closed, noise_m, ds_target=1.0, do_close=True):
    f = fit_xy(xy, closed, noise_m)
    s, kap, ds, L = nodes_from_heading(f['s'], f['theta'] - f['theta'][0], closed, ds_target)
    kap, nhit = limit_curvature(kap, 1 / RMIN_FLOOR, closed)
    info = {'fit_rms_m': f['fit_rms_m'], 'fit_max_m': f['fit_max_m'], 'smoothing_noise_m': noise_m,
            'curvature_floor_R_m': RMIN_FLOOR, 'nodes_over_floor_before_limiting': nhit}
    kraw = kap.copy()
    if closed and do_close:
        kap, ci = close_loop(s, kap, L)
        info['closure'] = ci
    # reconstruct x,y from kappa, anchored at the first input point/heading
    x, y, h, _ = xy_from_kappa(s, kap, closed, L, theta0=f['theta'][0], x0=f['x'][0], y0=f['y'][0])
    # fidelity: distance of reconstructed nodes to the smoothed input curve
    from scipy.spatial import cKDTree
    d, _ = cKDTree(np.column_stack([f['x'], f['y']])).query(np.column_stack([x, y]))
    info['recon_rms_m'] = float(np.sqrt(np.mean(d ** 2))); info['recon_max_m'] = float(d.max())
    return {'s': s, 'kappa': kap, 'kappa_raw': kraw, 'x': x, 'y': y, 'L': L, 'closed': closed, 'info': info,
            'fit': f}


def segments_to_track(L, k, closed, ds_target=1.0, do_close=True):
    sb, tb = heading_from_segments(L, k)
    s, kap, ds, Lt = nodes_from_heading(sb, tb, closed, ds_target)
    info = {}
    kraw = kap.copy()
    if closed and do_close:
        kap, ci = close_loop(s, kap, Lt)
        info['closure'] = ci
    x, y, h, _ = xy_from_kappa(s, kap, closed, Lt)
    return {'s': s, 'kappa': kap, 'kappa_raw': kraw, 'x': x, 'y': y, 'L': Lt, 'closed': closed, 'info': info}


# ---------------------------------------------------------------- output
def write_track(outdir, slug, tr, meta, with_xy=True):
    os.makedirs(outdir, exist_ok=True)
    cols = [tr['s'], tr['kappa']]
    hdr = 's_m,kappa_1pm'
    if with_xy:
        cols += [tr['x'], tr['y']]; hdr += ',x_m,y_m'
    if 'kappa_raw' in tr and not np.allclose(tr['kappa_raw'], tr['kappa']):
        cols.append(tr['kappa_raw']); hdr += ',kappa_raw_1pm'
    A = np.column_stack(cols)
    np.savetxt(os.path.join(outdir, slug + '.csv'), A, delimiter=',', header=hdr, comments='', fmt='%.6f')
    with open(os.path.join(outdir, slug + '.json'), 'w') as fh:
        json.dump(_clean(json.loads(json.dumps(meta, default=_js))), fh, indent=1, allow_nan=False)


def _clean(o):
    """NaN/Inf -> null (MATLAB jsondecode rejects NaN literals)"""
    if isinstance(o, float) and not np.isfinite(o): return None
    if isinstance(o, dict): return {k: _clean(v) for k, v in o.items()}
    if isinstance(o, list): return [_clean(v) for v in o]
    return o


def _js(o):
    if isinstance(o, (np.floating,)): return float(o)
    if isinstance(o, (np.integer,)): return int(o)
    if isinstance(o, (np.bool_,)): return bool(o)
    if isinstance(o, np.ndarray): return o.tolist()
    return str(o)

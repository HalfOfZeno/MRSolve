"""Digitise a single closed curve from an axis-calibrated MATLAB plot image
(used for 'FSG 2023 - Track Layout').  python3 -I digitise_plot.py

Steps: (1) find the axes box (dark full-length lines) and the major grid
lines (light grey full-length lines), fit pixel->metre per axis by least
squares on the known tick values; (2) colour-mask the MATLAB default blue
(0,114,189), drop the legend box; (3) close small gaps, skeletonise, prune
spurs, bridge the gap under the red start marker, trace the loop in order;
(4) pixel -> metre, smoothing spline, 1 m nodes (geom.xy_to_track).
Error estimate: tick-fit residuals + half the line width + skeleton jitter
(the spline fit RMS) - reported in the JSON."""
import os, sys, json
import numpy as np, cv2
from skimage.morphology import skeletonize
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import geom, trackstats as TS
from build_segment_tracks import meta_common

ROOT = os.path.dirname(HERE)
IMG = '/mnt/user-data/attachments/149d635b-071d-5bbd-ba76-238b1d74d076/58d60626-image.png'


def line_centres(profile, thr):
    idx = np.where(profile > thr)[0]
    groups = np.split(idx, np.where(np.diff(idx) > 2)[0] + 1)
    return [float(np.average(g, weights=profile[g])) for g in groups if len(g)]


def calibrate(im):
    b, g, r = [im[:, :, i].astype(int) for i in range(3)]
    dark = (r < 80) & (g < 80) & (b < 80)
    grey = (np.abs(r - g) < 8) & (np.abs(g - b) < 8) & (r > 180) & (r < 235)
    H, W = dark.shape
    xb = line_centres(dark.sum(0).astype(float), 0.75 * H)        # axis box verticals
    yb = line_centres(dark.sum(1).astype(float), 0.75 * W)
    x0, x1 = xb[0], xb[-1]; y0, y1 = yb[0], yb[-1]
    xg = [c for c in line_centres(grey.sum(0).astype(float), 0.3 * (y1 - y0)) if x0 + 20 < c < x1 - 20]
    yg = [c for c in line_centres(grey.sum(1).astype(float), 0.3 * (x1 - x0)) if y0 + 20 < c < y1 - 20]
    # major grids: X every 50 m (-50..250), Y every 20 m (120..-80)
    xv = np.arange(-50, 251, 50.0); yv = np.arange(120, -81, -20.0)
    # assign: keep the strongest lines nearest the uniform spacing
    def fit(px_box, grids, vals):
        p_lo, p_hi = px_box
        guess = np.linspace(p_lo, p_hi, len(vals))
        pts = [(p_lo, vals[0]), (p_hi, vals[-1])]
        for gv, val in zip(guess[1:-1], vals[1:-1]):
            c = min(grids, key=lambda q: abs(q - gv))
            if abs(c - gv) < 0.25 * (guess[1] - guess[0]): pts.append((c, val))
        P = np.array(pts)
        A = np.column_stack([P[:, 0], np.ones(len(P))])
        coef, *_ = np.linalg.lstsq(A, P[:, 1], rcond=None)
        resid = P[:, 1] - A @ coef
        return coef, resid, P
    cx, rx, Px = fit((x0, x1), xg, xv)
    cy, ry, Py = fit((y0, y1), yg, yv)
    return {'cx': cx, 'cy': cy, 'resid_x_m': rx, 'resid_y_m': ry, 'grid_px_x': Px.tolist(), 'grid_px_y': Py.tolist(),
            'box_px': [x0, x1, y0, y1]}


def trace_loop(mask, bridge_xy=None):
    sk = skeletonize(mask > 0)
    nb = lambda S: sum(np.roll(np.roll(S.astype(int), dy, 0), dx, 1) for dy in (-1, 0, 1) for dx in (-1, 0, 1)) - S.astype(int)
    # prune spurs: repeatedly delete end points (deg 1), up to 40 px
    S = sk.copy()
    for _ in range(40):
        N = nb(S); ends = S & (N <= 1)
        if not ends.any(): break
        S[ends] = False
    # restore the spur-pruned skeleton's remaining endpoints near the bridge: join them
    N = nb(S); ends = np.argwhere(S & (N == 1))
    if len(ends) >= 2:
        # join the two endpoints closest to each other with a straight pixel line
        d = np.hypot(*(ends[:, None, :] - ends[None, :, :]).transpose(2, 0, 1)); np.fill_diagonal(d, 1e9)
        i, j = np.unravel_index(np.argmin(d), d.shape)
        Si = S.astype(np.uint8)
        cv2.line(Si, tuple(ends[i][::-1].tolist()), tuple(ends[j][::-1].tolist()), 1, 1)
        S = skeletonize(Si > 0)
        for _ in range(40):
            N = nb(S); e = S & (N <= 1)
            if not e.any(): break
            S[e] = False
    pts = np.argwhere(S)
    # ordered walk along the loop
    from scipy.spatial import cKDTree
    tree = cKDTree(pts)
    start = np.argmin(pts[:, 1])
    order = [start]; used = np.zeros(len(pts), bool); used[start] = True
    cur = start
    while True:
        cand = [c for c in tree.query_ball_point(pts[cur], 1.5) if not used[c]]
        if not cand:
            cand = [c for c in tree.query_ball_point(pts[cur], 4.0) if not used[c]]
            if not cand: break
        c = min(cand, key=lambda q: np.hypot(*(pts[q] - pts[cur])))
        used[c] = True; order.append(c); cur = c
    return pts[order], int(used.sum()), len(pts)


def main():
    im = cv2.imread(IMG)
    cal = calibrate(im)
    b, g, r = [im[:, :, i].astype(int) for i in range(3)]
    blue = ((b - r > 40) & (b > g)).astype(np.uint8)          # anti-aliased MATLAB blue incl. its light fringe
    # remove legend (box at upper-left) - find the legend frame: it is inside x<-5 m, y>75 m
    cx, cy = cal['cx'], cal['cy']
    px = lambda xm: (xm - cx[1]) / cx[0]; py = lambda ym: (ym - cy[1]) / cy[0]
    lx1 = int(px(45)); ly1 = int(py(76))     # legend box: x < 45 m, y > 76 m (the course never enters it)
    blue[:ly1, :lx1] = 0
    blue = cv2.morphologyEx(blue, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(blue)
    keep = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
    comp = (lab == keep).astype(np.uint8)
    lw = float(blue.sum()) / 1.0
    pts, nused, nsk = trace_loop(comp)
    X = pts[:, 1] * cx[0] + cx[1]; Y = pts[:, 0] * cy[0] + cy[1]
    # thin the ordered pixels to ~0.5 m spacing
    xy = np.column_stack([X, Y])
    keep = [0]
    for i in range(1, len(xy)):
        if np.hypot(*(xy[i] - xy[keep[-1]])) >= 0.5: keep.append(i)
    xy = xy[keep]
    # start at the point nearest (0,0), direction: the arrow points to +x,+y from the start
    i0 = np.argmin(np.hypot(xy[:, 0], xy[:, 1])); xy = np.roll(xy, -i0, axis=0)
    if xy[5, 1] < xy[0, 1]: xy = xy[::-1]
    xy = np.roll(xy, -np.argmin(np.hypot(xy[:, 0], xy[:, 1])), axis=0)
    tr = geom.xy_to_track(xy, True, 0.20)
    # error budget
    mpp_x, mpp_y = abs(cx[0]), abs(cy[0])
    # line thickness in px: area / skeleton length
    thick_px = comp.sum() / max(nsk, 1)
    err = {'metres_per_px_x': mpp_x, 'metres_per_px_y': mpp_y, 'aspect_px_per_m_x_over_y': (1 / mpp_x) / (1 / mpp_y),
           'tick_fit_resid_max_m': float(max(np.abs(cal['resid_x_m']).max(), np.abs(cal['resid_y_m']).max())),
           'line_thickness_px': float(thick_px), 'half_line_width_m': float(0.5 * thick_px * max(mpp_x, mpp_y)),
           'spline_fit_rms_m': tr['info']['fit_rms_m'], 'spline_fit_max_m': tr['info']['fit_max_m'],
           'skeleton_pixels_used': nused, 'skeleton_pixels_total': nsk}
    err['position_error_1sigma_m_est'] = float(np.sqrt(err['tick_fit_resid_max_m'] ** 2 + (0.5 * max(mpp_x, mpp_y)) ** 2 + err['spline_fit_rms_m'] ** 2))
    err['length_error_est'] = 'scale error from tick fit < %.2f %%; skeleton jitter inflates raw polyline length, smoothing removes it' % (100 * err['tick_fit_resid_max_m'] / 300)
    st, F, sp = TS.summarize(tr, (tr['x'], tr['y']))
    rc = TS.rule_check(st, 'endurance')
    rc_ax = TS.rule_check(st, 'autocross')
    meta = meta_common('FSG 2023 Track Layout', 'Formula Student Germany (Hockenheim)', 2023, 'endurance', True, tr['L'], IMG,
                       'user-supplied plot image (FSG 2023 track layout, origin unknown) - internal use',
                       'image digitisation (parsers/digitise_plot.py): axis box + major grid lines -> per-axis linear pixel->metre fit; blue colour mask; '
                       'skeletonise, spur prune, ordered loop walk; 0.5 m thinning; quintic smoothing spline (noise 0.20 m); 1 m nodes; closure correction',
                       {'calibration': {k: (v.tolist() if hasattr(v, 'tolist') else v) for k, v in cal.items()}, 'error_budget': err,
                        'closure': tr['info'].get('closure'), 'kappa_to_xy_recon_rms_m': tr['info']['recon_rms_m']},
                       'M', 'pixel -> metre per axis (X and Y scales differ: the plot is not axis-equal)',
                       'Single FSG layout plot; FSG commonly runs autocross and endurance on the same layout - discipline set to endurance, '
                       'the autocross rule check is also given (fs2027_rule_check_autocross). Curvature of sub-5 m features is attenuated by the plot resolution/smoothing.',
                       st, rc, {'fs2027_rule_check_autocross': rc_ax, 'excluded': False})
    geom.write_track(os.path.join(ROOT, 'data/fsg2023'), 'fsg2023_layout', tr, meta)
    # overlay check image
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(16, 7))
    ax[0].imshow(im[:, :, ::-1]); ax[0].plot(px(tr['x']), py(tr['y']), 'r-', lw=0.7); ax[0].set_title('reconstructed (red) over source')
    ax[1].plot(tr['s'], tr['kappa']); ax[1].set_xlabel('s [m]'); ax[1].set_ylabel('kappa [1/m]')
    plt.savefig(os.path.join(ROOT, 'data/fsg2023/fsg2023_overlay.png'), dpi=80)
    print(json.dumps(err, indent=1, default=float)); print('L', tr['L'], tr['info'])


if __name__ == '__main__':
    main()

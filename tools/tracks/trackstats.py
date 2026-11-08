"""Feature statistics, FS 2027 rule check and racing-line-free speed proxies
for s/kappa tracks on a ~1 m mesh (see geom.py conventions).

Definitions (identical for every source and for the generator re-implementation):
  STRAIGHT  |kappa| < KS = 1/60 1/m (R >= 60 m: at the proxy's 30 m/s cap a
            mu = 1.6 car is not curvature-limited above R = 57 m)
  CORNER    a run of same-sign |kappa| >= KS; runs shorter than MIN_RUN = 3 m
            are merged into their neighbours (removes noise flicker)
  significant corner: |turn| >= 15 deg; hairpin: |turn| >= 135 deg
  apex radius: 1 / max of the 3-m moving average |kappa| over the corner
  SLALOM    >= 3 consecutive significant corners of alternating sign, each
            |turn| <= 90 deg, separated by <= 6 m of straight, every apex-to-apex
            spacing 5-16 m with max/min <= 1.45 (end lobes are short), net heading change <= 45 deg;
            (a weave of the DRIVEN path: a cone slalom on a CENTRELINE is a
            straight line and cannot be detected - see REPORT)
            cone spacing = median apex-to-apex distance (chord, when x,y exist)
Speed proxies (generic CV FS car, NOT MR001 numbers):
  A: v = min(sqrt(mu g / |kappa|), 30 m/s), mu = 1.6, g = 9.81 (no long. limits)
  B: point-mass QSS: lateral mu g, drive a <= min(0.9 g, P/m / v) with
     P/m = 214 W/kg (60 kW / 280 kg), braking 1.5 g, friction ellipse,
     same 30 m/s cap; closed tracks periodic (flying lap), open tracks from rest.
  Both use kappa smoothed by a 3 m moving average (car-length scale).
  Average speed = L / sum(ds / v).
"""
import numpy as np

KS = 1 / 60.0
MIN_RUN = 3.0
MU, G, VCAP = 1.6, 9.81, 30.0
A_DRIVE, P_M, A_BRAKE = 0.9 * 9.81, 214.0, 1.5 * 9.81


def _ds(s, L, closed):
    d = np.diff(s)
    return np.append(d, (L - s[-1]) if closed else 0.0)


def movavg(k, n, closed):
    if n <= 1: return k.copy()
    w = np.ones(n) / n
    if closed:
        kk = np.concatenate([k[-n:], k, k[:n]])
        return np.convolve(kk, w, 'same')[n:-n]
    return np.convolve(np.pad(k, n, mode='edge'), w, 'same')[n:-n]


def runs(lab):
    out = []; i = 0; n = len(lab)
    while i < n:
        j = i
        while j + 1 < n and lab[j + 1] == lab[i]: j += 1
        out.append([lab[i], i, j]); i = j + 1
    return out


def segment(s, k, L, closed):
    ds = _ds(s, L, closed)
    lab = np.where(k >= KS, 1, np.where(k <= -KS, -1, 0))
    # merge short runs
    for _ in range(50):
        R = runs(lab); changed = False
        lens = [ds[a:b + 1].sum() for _, a, b in R]
        order = np.argsort(lens)
        for idx in order:
            if lens[idx] >= MIN_RUN or len(R) == 1: break
            v, a, b = R[idx]
            nb = []
            if idx > 0: nb.append((lens[idx - 1], R[idx - 1][0]))
            if idx < len(R) - 1: nb.append((lens[idx + 1], R[idx + 1][0]))
            if not nb: break
            newv = max(nb)[1]
            if len(nb) == 2 and nb[0][1] == nb[1][1]: newv = nb[0][1]
            lab[a:b + 1] = newv; changed = True
            break
        if not changed: break
    R = runs(lab)
    if closed and len(R) > 1 and R[0][0] == R[-1][0]:
        pass  # wrap-around run: treated as two pieces (start/finish at s=0); acceptable
    return lab, R, ds


def features(tr, xy=None):
    s, k, L, closed = tr['s'], tr['kappa'], tr['L'], tr['closed']
    lab, R, ds = segment(s, k, L, closed)
    km = movavg(np.abs(k), 3, closed)
    corners = []; straights = []
    for v, a, b in R:
        ln = ds[a:b + 1].sum()
        if v == 0:
            straights.append({'s0': s[a], 'len': ln, 'i0': a, 'i1': b}); continue
        turn = np.sum(k[a:b + 1] * ds[a:b + 1])
        ia = a + int(np.argmax(km[a:b + 1]))
        corners.append({'s0': s[a], 'len': ln, 'turn_deg': np.degrees(turn), 'apex_R': 1 / km[ia], 'apex_i': ia,
                        'mean_R': ln / max(abs(turn), 1e-9), 'sign': v, 'i0': a, 'i1': b})
    sig = [c for c in corners if abs(c['turn_deg']) >= 15]
    # slaloms
    slaloms = []
    i = 0
    while i < len(sig) - 2:
        j = i
        while j + 1 < len(sig):
            c0, c1 = sig[j], sig[j + 1]
            gap = c1['s0'] - (c0['s0'] + c0['len'])
            if c1['sign'] != c0['sign'] and abs(c1['turn_deg']) <= 90 and abs(c0['turn_deg']) <= 90 and gap <= 6:
                j += 1
            else:
                break
        if j - i + 1 >= 3:
            grp = sig[i:j + 1]
            if xy is not None:
                P = np.array([[xy[0][c['apex_i']], xy[1][c['apex_i']]] for c in grp])
                sp = np.hypot(*np.diff(P, axis=0).T)
            else:
                sp = np.diff([s[c['apex_i']] for c in grp])
            net = sum(c['turn_deg'] for c in grp)
            # trim to the best sub-run meeting spacing criteria
            if len(sp) and sp.min() >= 5 and sp.max() <= 16 and sp.max() / sp.min() <= 1.45 and abs(net) <= 45:
                slaloms.append({'s0': grp[0]['s0'], 'n_cones': len(grp), 'spacing_m': float(np.median(sp)),
                                'spacing_min': float(sp.min()), 'spacing_max': float(sp.max()), 'net_deg': net})
                i = j + 1; continue
        i += 1
    return {'lab': lab, 'corners': corners, 'sig': sig, 'straights': straights, 'slaloms': slaloms, 'ds': ds}


def speed_proxies(tr):
    s, k, L, closed = tr['s'], tr['kappa'], tr['L'], tr['closed']
    ds = _ds(s, L, closed)
    ka = movavg(np.abs(k), 3, closed)
    vlim = np.minimum(np.sqrt(MU * G / np.maximum(ka, 1e-9)), VCAP)
    n = len(s)
    use = ds > 0
    TA = np.sum(ds[use] / vlim[use])
    # QSS point mass
    def ellipse(v, kk):
        r = 1 - (v * v * kk / (MU * G)) ** 2
        return np.sqrt(np.clip(r, 0, 1))
    reps = 3 if closed else 1
    vl = np.tile(vlim, reps); kk = np.tile(ka, reps); dd = np.tile(ds, reps)
    m = len(vl)
    vf = np.empty(m); vf[0] = vl[0] if closed else 0.0
    for i in range(m - 1):
        a = min(A_DRIVE, P_M / max(vf[i], 1.0)) * ellipse(vf[i], kk[i])
        vf[i + 1] = min(vl[i + 1], np.sqrt(vf[i] ** 2 + 2 * a * dd[i]))
    vb = vf.copy()
    for i in range(m - 2, -1, -1):
        a = A_BRAKE * ellipse(vb[i + 1], kk[i + 1])
        vb[i] = min(vb[i], np.sqrt(vb[i + 1] ** 2 + 2 * a * dd[i]))
    v = vb[(reps // 2) * n:(reps // 2 + 1) * n]
    vseg = 0.5 * (v + np.roll(v, -1)) if closed else 0.5 * (v + np.append(v[1:], v[-1]))
    TB = np.sum(ds[use] / np.maximum(vseg[use], 0.5))
    return {'vavgA': L / TA, 'vavgB': L / TB, 'TB': TB, 'vmaxB': float(v.max()), 'vminB': float(v[v > 0.5].min()) if np.any(v > 0.5) else 0.0, 'vB': v}


def rule_check(st, discipline, width_m=None):
    """FS 2027 D 6.1 (autocross) / D 7.1 (endurance) limits as supplied:
    AX: straights <= 80 m, slalom 7.5-12 m, width >= 3 m, min turning (outside)
    diameter 9 m, length < 1.5 km.  END: straights <= 80 m, slalom 9-15 m,
    width >= 3 m, min turning diameter 9 m, lap ~1 km (checked +-30 %)."""
    out = {}
    w = width_m if width_m else 3.0
    out['straight_max_80m'] = {'value_m': st['longest_straight_m'], 'pass': st['longest_straight_m'] <= 80}
    od = 2 * st['R_min_apex_m'] + w
    out['min_turn_outside_dia_9m'] = {'value_m': od, 'assumed_width_m': None if width_m else 3.0, 'pass': od >= 9.0 - 1e-6}
    if width_m:
        out['width_min_3m'] = {'value_m': width_m, 'pass': width_m >= 3.0}
    else:
        out['width_min_3m'] = {'value_m': None, 'pass': None, 'note': 'width unknown for this source'}
    band = (7.5, 12.0) if discipline == 'autocross' else (9.0, 15.0)
    if st['n_slaloms']:
        lo, hi = st['slalom_spacing_min_m'], st['slalom_spacing_max_m']
        out['slalom_spacing'] = {'band_m': band, 'value_m': [lo, hi], 'pass': bool(lo >= band[0] - 0.5 and hi <= band[1] + 0.5),
                                 'note': 'apex-to-apex estimate, +-0.5 m tolerance'}
    else:
        out['slalom_spacing'] = {'band_m': band, 'value_m': None, 'pass': None, 'note': 'no slalom detected'}
    if discipline == 'autocross':
        out['length_lt_1500m'] = {'value_m': st['length_m'], 'pass': st['length_m'] < 1500}
    else:
        out['lap_about_1km'] = {'value_m': st['length_m'], 'pass': 700 <= st['length_m'] <= 1300, 'note': '+-30 % of 1 km'}
    out['slalom_spacing']['in_all_checked_pass'] = False   # detector-based, informational only
    vals = [v['pass'] for kk, v in out.items() if v['pass'] is not None and kk != 'slalom_spacing']
    out['all_checked_pass'] = bool(all(vals))
    return out


def summarize(tr, xy=None):
    F = features(tr, xy)
    sp = speed_proxies(tr)
    ds = F['ds']; L = tr['L']
    straight_len = ds[F['lab'] == 0].sum()
    cs = F['sig']
    Rap = np.array([c['apex_R'] for c in cs]) if cs else np.array([np.nan])
    Sl = np.array([x['len'] for x in F['straights']]) if F['straights'] else np.array([0.0])
    dk = np.abs(np.diff(tr['kappa'])) / np.maximum(ds[:-1], 1e-9)
    sl = F['slaloms']
    st = {
        'length_m': L, 'closed': tr['closed'],
        'pct_straight': 100 * straight_len / L, 'pct_corner': 100 * (1 - straight_len / L),
        'n_corners': len(cs), 'n_corner_runs_all': len(F['corners']),
        'n_hairpins': sum(abs(c['turn_deg']) >= 135 for c in cs),
        'corners_per_km': 1000 * len(cs) / L,
        'R_min_apex_m': float(np.nanmin(Rap)), 'R_p10_m': float(np.nanpercentile(Rap, 10)), 'R_p50_m': float(np.nanpercentile(Rap, 50)),
        'R_p90_m': float(np.nanpercentile(Rap, 90)),
        'turn_abs_p50_deg': float(np.median([abs(c['turn_deg']) for c in cs])) if cs else np.nan,
        'turn_abs_p90_deg': float(np.percentile([abs(c['turn_deg']) for c in cs], 90)) if cs else np.nan,
        'n_corners_ex_slalom': len(cs) - sum(x['n_cones'] for x in F['slaloms']),
        'corners_ex_slalom_per_km': 1000 * (len(cs) - sum(x['n_cones'] for x in F['slaloms'])) / L,
        'n_tight_R_le_7p5': int(np.sum(Rap <= 7.5)),
        'tight_R_le_7p5_per_km': 1000 * float(np.sum(Rap <= 7.5)) / L,
        'total_abs_turn_deg_per_km': float(np.degrees(np.sum(np.abs(tr['kappa']) * ds)) * 1000 / L),
        'longest_straight_m': float(Sl.max()), 'n_straights_ge10m': int(np.sum(Sl >= 10)),
        'straight_p50_m': float(np.percentile(Sl[Sl >= 10], 50)) if np.any(Sl >= 10) else 0.0,
        'straight_p90_m': float(np.percentile(Sl[Sl >= 10], 90)) if np.any(Sl >= 10) else 0.0,
        'n_slaloms': len(sl), 'slalom_cones_total': sum(x['n_cones'] for x in sl),
        'slalom_spacing_mean_m': float(np.mean([x['spacing_m'] for x in sl])) if sl else np.nan,
        'slalom_spacing_min_m': float(min(x['spacing_min'] for x in sl)) if sl else np.nan,
        'slalom_spacing_max_m': float(max(x['spacing_max'] for x in sl)) if sl else np.nan,
        'dkds_rms_1pm2': float(np.sqrt(np.mean(dk ** 2))), 'dkds_p90_1pm2': float(np.percentile(dk, 90)),
        'dkds_p99_1pm2': float(np.percentile(dk, 99)),
        'vavg_proxyA_mps': sp['vavgA'], 'vavg_proxyB_mps': sp['vavgB'], 'lap_proxyB_s': sp['TB'],
        'vmax_proxyB_mps': sp['vmaxB'], 'vmin_proxyB_mps': sp['vminB'],
    }
    return st, F, sp

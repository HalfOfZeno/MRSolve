"""Python port of MRSolve track/generateRuleTrack.m (drawCourse, designCorner,
shrinkCorner, tangents, straightFeature, chicaneSegs, slalomSegs, checkPlan,
the +-30 % length check and the re-roll loop), for drawing feature statistics
comparable with the real-track library (MATLAB cannot be run here).

Fidelity: every formula, band, threshold and the ORDER of random draws is
copied from the .m file; the random stream is numpy's MT19937 seeded like
MATLAB rng(seed,'twister') (rand -> random_sample), randi(4) -> ceil(4*rand)
(MATLAB's randi mapping is not guaranteed identical, so seeds do not
necessarily reproduce MATLAB courses one-for-one; the distributions do).
Not ported: lap_sim-based severity calibration - optionally emulated with
the library's speed proxy B (calibrate='proxy'), which is a stand-in for
the MRSolve car, not the same thing. Option bands=FS2027 swaps in the FS
2027 limits for the recommendation experiments.
"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import geom, trackstats as TS


def rule_bands(event, which='code'):
    if event == 'autocross':
        R = dict(straightHairpinMax=60, straightWideMax=45, turnDia=(23, 45), hairpinOdMin=9, slalom=(7.62, 12.19),
                 widthMin=3.5, targetLength=800, avgSpeed=(40, 48))
    else:
        R = dict(straightHairpinMax=77, straightWideMax=61, turnDia=(30, 54), hairpinOdMin=9, slalom=(9, 15),
                 widthMin=4.5, targetLength=1000, avgSpeed=(48, 57))
    if which == 'FS2027':
        R.update(straightHairpinMax=80, straightWideMax=80, widthMin=3.0,
                 slalom=(7.5, 12.0) if event == 'autocross' else (9.0, 15.0))
    return R


class Rng:
    def __init__(self, seed): self.r = np.random.RandomState(seed)
    def rand(self, n=None): return self.r.random_sample() if n is None else self.r.random_sample(n)
    def randi(self, m): return int(np.ceil(m * self.r.random_sample()))


def design_corner(phi, R, w, sev, g):
    a = abs(phi); sg = np.sign(phi)
    if a > np.deg2rad(120 - 55 * sev):
        rc = max(4.5, (R['hairpinOdMin'] - w) / 2 + 0.75) + g.rand() * 2.0
        return dict(type='hairpin', r=np.array([sg * rc]), ang=np.array([a]), value=np.array([2 * rc + w]))
    if g.rand() < 0.15 + 0.25 * sev and a > np.deg2rad(50):
        D = R['turnDia'][0] + g.rand() ** (1 + 3 * sev) * (R['turnDia'][1] - R['turnDia'][0]); r1 = D / 2; r2 = max(0.55 * r1, 6)
        a1 = a * (0.4 + 0.2 * g.rand()); a2 = a - a1
        return dict(type='decreasing', r=sg * np.array([r1, r2]), ang=np.array([a1, a2]), value=2 * np.array([r1, r2]))
    D = R['turnDia'][0] + g.rand() ** (1 + 3 * sev) * (R['turnDia'][1] - R['turnDia'][0]); r = D / 2
    return dict(type='turn', r=np.array([sg * r]), ang=np.array([a]), value=np.array([D]))


def shrink_corner(c, R, w):
    rmin = max(4.5, (R['hairpinOdMin'] - w) / 2 + 0.75) if c['type'] == 'hairpin' else R['turnDia'][0] / 2
    c = dict(c); r = np.sign(c['r']) * np.maximum(np.abs(c['r']) * 0.8, rmin)
    if c['type'] == 'decreasing':
        r[1] = np.sign(r[1]) * max(abs(r[1]), 6); r[1] = np.sign(r[1]) * min(abs(r[1]), abs(r[0]))
    c['r'] = r; c['value'] = 2 * np.abs(r) + (c['type'] == 'hairpin') * w
    return c


def tangents(c, uin, uout):
    q = np.zeros(3)
    for r, ang in zip(c['r'], c['ang']):
        k1 = 1 / r; th0 = q[2]; th1 = th0 + np.sign(r) * ang
        q[0] += (np.sin(th1) - np.sin(th0)) / k1; q[1] -= (np.cos(th1) - np.cos(th0)) / k1; q[2] = th1
    al = np.arctan2(uin[1], uin[0])
    W = np.array([[np.cos(al), -np.sin(al)], [np.sin(al), np.cos(al)]]) @ q[:2]
    t = np.linalg.solve(np.column_stack([uin, uout]), W)
    if t[0] < 0 or t[1] < 0: return 1e9, 1e9
    return t[0], t[1]


def arc(r, ang): return ('corner', r, np.rad2deg(ang))


def seg_len(sg): return sg[1] if sg[0] == 'straight' else abs(sg[1]) * np.deg2rad(sg[2])


def simulate(segs, pose=(0, 0, 0)):
    x, y, h = pose
    for sg in segs:
        if sg[0] == 'straight':
            x += sg[1] * np.cos(h); y += sg[1] * np.sin(h)
        else:
            r = sg[1]; ang = np.deg2rad(sg[2]); k1 = 1 / r; th1 = h + np.sign(r) * ang
            x += (np.sin(th1) - np.sin(h)) / k1; y -= (np.cos(th1) - np.cos(h)) / k1; h = th1
    return x, y, h


def chicane_segs(R, avail, g):
    r = 8 + g.rand() * 6; a = np.deg2rad(30 + g.rand() * 25); Lm = 6 + g.rand() * 8
    while 4 * r * np.sin(a) + Lm > avail and r > 6:
        r *= 0.85; Lm = max(4, Lm * 0.8)
    out = [arc(r, a), arc(-r, a)]; back = [arc(-r, a), arc(r, a)]
    if g.rand() < 0.5:
        out = [arc(-r, a), arc(r, a)]; back = [arc(r, a), arc(-r, a)]
    fs = out + [('straight', Lm)] + back
    return fs, ('chicane', 2 * r), simulate(fs)[0]


def slalom_segs(R, avail, sev, g):
    lo, hi = R['slalom']
    p = lo + g.rand() ** (1 + sev) * (hi - lo)
    nHalf = 4 + 2 * (g.rand() < 0.3 + 0.6 * sev)
    if nHalf * p > avail: nHalf = 4
    if nHalf * p > avail: p = max(lo, avail / nHalf)
    A = 1.2; M = 6; kmax = A * (np.pi / p) ** 2
    fs = []
    for h in range(1, nHalf + 1):
        sg = -(-1) ** (h - 1)
        for j in range(1, M + 1):
            kap = sg * kmax * np.cos(np.pi * (j - 0.5) / M); Ls = p / M
            fs.append(('straight', Ls) if abs(kap) < 1e-4 else ('corner', 1 / kap, np.rad2deg(Ls * abs(kap))))
    return fs, ('slalom', p, nHalf), simulate(fs)[0]


def straight_feature(L, R, w, sev, g):
    lim = R['straightWideMax']; thr = lim * (1 - 0.8 * sev)
    if L <= thr or (L <= lim and g.rand() > 0.5 + 0.5 * sev):
        return [('straight', L)], [('straight', L)]
    avail = L - 16
    if g.rand() < 0.3 and avail >= 40:
        ss, row, adv = chicane_segs(R, avail, g)
    else:
        ss, row, adv = slalom_segs(R, avail, sev, g)
    L1 = (L - adv) / 2
    if L1 < 5:
        return [('straight', L)], [('straight', L)]
    s1, r1 = straight_feature(L1, R, w, 0, g)
    return s1 + ss + s1, r1 + [row] + r1


def draw_course(event, R, w, Ltarget, sev, g):
    closed = event == 'endurance'
    sev = min(max(sev, 0), 1)
    for attempt in range(30):
        n = 9 + g.randi(4) + int(round(3 * sev))
        R0 = Ltarget / (2 * np.pi) * 1.05
        th = np.sort(np.mod(np.arange(n) * 2 * np.pi / n + 0.5 * (2 * np.pi / n) * (g.rand(n) - 0.5), 2 * np.pi))
        rad = R0 * (1 + (0.3 + 0.35 * sev) * (2 * g.rand(n) - 1))
        V = np.column_stack([rad * np.cos(th), rad * np.sin(th)])
        good = False
        for ps in (1, 2):
            E = np.roll(V, -1, axis=0) - V; L = np.hypot(E[:, 0], E[:, 1]); u = E / L[:, None]
            phi = np.zeros(n)
            for i in range(n):
                a = u[i - 1]; b = u[i]; phi[i] = np.arctan2(a[0] * b[1] - a[1] * b[0], a @ b)
            if np.any(np.abs(phi) > np.deg2rad(140)) or np.any(np.abs(phi) < np.deg2rad(12)):
                good = False; break
            corners = [None] * n; tin = np.zeros(n); tout = np.zeros(n); good = True
            for i in range(n):
                corners[i] = design_corner(phi[i], R, w, sev, g)
                tin[i], tout[i] = tangents(corners[i], u[i - 1], u[i])
            S = L - tout - np.roll(tin, -1)
            shrink = 0
            while np.any(S < 8) and shrink < 6:
                shrink += 1
                for i in np.where(S < 8)[0]:
                    for k in (i, (i + 1) % n):
                        corners[k] = shrink_corner(corners[k], R, w)
                        tin[k], tout[k] = tangents(corners[k], u[k - 1], u[k])
                S = L - tout - np.roll(tin, -1)
            if np.any(S < 8): good = False
            if not good: break
            Lc = S.sum() + sum(np.sum(np.abs(c['r']) * c['ang']) for c in corners)
            if ps == 1: V = V * (Ltarget / Lc)
        if not good: continue
        order = list(range(n))
        if not closed:
            i0 = int(np.argmax(S)); order = list(range(i0, n)) + list(range(0, i0))
        segs = []; feats = []
        for i in order:
            fs, rows = straight_feature(S[i], R, w, sev, g)
            segs += fs; feats += rows
            c = corners[(i + 1) % n]
            for r, ang, val in zip(c['r'], c['ang'], c['value']):
                segs.append(arc(r, ang)); feats.append((c['type'], val))
        return segs, feats, True
    return [], [], False


def segs_to_track(segs, closed, staging=0.30):
    if not closed: segs = [('straight', staging)] + segs
    L = np.array([seg_len(s) for s in segs])
    k = np.array([0.0 if s[0] == 'straight' else 1.0 / s[1] for s in segs])
    return geom.segments_to_track(L, k, closed, do_close=False)


def check_plan(tr, w):
    x, y = tr['x'], tr['y']; N = len(x)
    step = max(1, int(round(5 / np.mean(np.diff(tr['s'])))))
    idx = np.arange(0, N, step); P = np.column_stack([x[idx], y[idx]]); m = len(idx)
    D = np.hypot(P[:, 0][:, None] - P[:, 0][None, :], P[:, 1][:, None] - P[:, 1][None, :])
    I = np.abs(np.arange(m)[:, None] - np.arange(m)[None, :])
    near = (I >= 6) & (I <= m - 6)
    if near.any() and D[near].min() < w + 1.0: return False
    if tr['closed']:
        _, _, h, end = geom.xy_from_kappa(tr['s'], tr['kappa'], True, tr['L'])
        if np.hypot(end[0] - x[0], end[1] - y[0]) > 0.5: return False
    return True


def generate(event, seed, severity=0.6, bands='code', calibrate=None, max_tries=12):
    R = rule_bands(event, bands); w = R['widthMin']; Lt = R['targetLength']; closed = event == 'endurance'
    sd = seed
    for attempt in range(max_tries):
        sev = severity
        g = Rng(sd)
        segs, feats, ok = draw_course(event, R, w, Lt, sev, g)
        tr = None
        if ok:
            tr = segs_to_track(segs, closed)
            ok = check_plan(tr, w)
            Lc = tr['L'] - (0 if closed else 0.30)
            if ok and abs(Lc / Lt - 1) > 0.3: ok = False
        if ok and calibrate == 'proxy':
            v = 3.6 * TS.speed_proxies(tr)['vavgB']; lo_b, hi_b = R['avgSpeed']
            if v < lo_b or v > hi_b:
                lo, hi = 0.0, 1.0; centre = np.mean(R['avgSpeed']); half = (hi_b - lo_b) / 2; best = None
                for it in range(8):
                    if v > centre: lo = sev
                    else: hi = sev
                    sev = (lo + hi) / 2
                    g = Rng(sd); s2, f2, ok2 = draw_course(event, R, w, Lt, sev, g)
                    if not ok2: continue
                    t2 = segs_to_track(s2, closed)
                    if not check_plan(t2, w): continue
                    v = 3.6 * TS.speed_proxies(t2)['vavgB']
                    if lo_b <= v <= hi_b and (best is None or abs(v - centre) < abs(best[0] - centre)):
                        best = (v, t2, f2, sev)
                    if best is not None and abs(best[0] - centre) <= 0.4 * half: break
                if best is not None:
                    v, tr, feats, sev = best
            if v < lo_b or v > hi_b: ok = False
        if ok:
            tr['features'] = feats; tr['severity'] = sev; tr['seed_used'] = sd
            return tr
        sd += 7919
    return None

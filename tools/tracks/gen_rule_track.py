"""Python port of MRSolve track/generateRuleTrack.m (8 Nov 2026 FS 2027
recalibration), used to fit and verify the generator against the real-track
library (compare_gen.py), because MATLAB cannot be run where it was fitted.

Two rulesets, exactly as the .m file:
  'FS2027' (default)   FS 2027 D 6.1 (autocross) / D 7.1 (endurance) limits:
                       straights <= 80 m, minimum turning diameter 9 m
                       (D 1.1.10), width >= 3 m, slalom cones 7.5-12 m (AX) /
                       9-15 m (END), AX < 1.5 km, END lap ~1 km; the corner mix
                       (turnarounds, complexes, transitions, <= 2 slaloms)
                       calibrated to the tier-A/B real centreline courses.
                       Random draws: rand() ONLY, so MATLAB rng(seed, 'twister')
                       and numpy RandomState(seed).random_sample() give the same
                       stream and a seed gives the SAME course in both (verified
                       course-for-course in Octave with a MATLAB-identical
                       MT19937 seeding, 8 Nov 2026).
  'FSAE-legacy'        the 16 Oct 2026 generator (FSAE D.11.1.1 / D.12.2.2
                       bands), draw for draw (randi(4) emulated as ceil(4 rand),
                       which MATLAB's randi does not guarantee - legacy seeds
                       reproduce MATLAB's distributions, not its courses).
Not ported: lap_sim (calibrate = 'car'). calibrate = 'proxyB' is ported
(trackstats.speed_proxies == track/trackSpeedProxy.m).
"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import geom, trackstats as TS

# real tier-A/B centreline courses, proxy-B average speed [m/s] p10 / p50 / p90
# (compare_gen.py on data/tracks/index.csv, 8 Nov 2026); the default target of
# calibrate = 'proxyB'
PROXYB_REAL = {'autocross': (12.86, 15.40, 16.48), 'endurance': (15.90, 17.42, 18.24)}


def rule_bands(event, which='FS2027', params=None):
    if which in ('code', 'FSAE-legacy'):
        if event == 'autocross':
            R = dict(straightHairpinMax=60, straightWideMax=45, turnDia=(23, 45), hairpinOdMin=9, slalom=(7.62, 12.19),
                     widthMin=3.5, targetLength=800, avgSpeed=(40, 48))
        else:
            R = dict(straightHairpinMax=77, straightWideMax=61, turnDia=(30, 54), hairpinOdMin=9, slalom=(9, 15),
                     widthMin=4.5, targetLength=1000, avgSpeed=(48, 57))
        R['ruleset'] = 'FSAE-legacy'
        return R
    if which != 'FS2027': raise ValueError(which)
    # FS 2027 limits (rules) + the generator's calibration bands (NOT rules;
    # fitted 8 Nov 2026 to the tier-A/B real centreline courses, NOTES.md)
    R = dict(ruleset='FS2027', straightMax=80.0, minTurnDia=9.0, widthMin=3.0, slalomMax=2,
             hairpinTurn=(155.0, 205.0), nSp=3, radJitter=0.5)
    if event == 'autocross':
        R.update(slalom=(7.5, 12.0), targetLength=800.0, lengthMax=1500.0, slalomProb=0.5,
                 nVert=(8, 10), turnDia=(20.0, 36.0), turnBias=1.15, spiral=0.65, spiralCap=0.85, tailR=35.0, tailLen=7.0,
                 subDeg=(20.0, 87.0), linkMax=8.3, chicaneProb=0.02, pDecreasing=0.45, mainMaxDeg=145.0, complexP=(0.16, 0.65),
                 straightMin=3.0, featMargin=3.8, hairpinR=(4.5, 9.6), hairpinRbias=1.36, hairpinRate=(6.4, 11.0))
    else:
        R.update(slalom=(9.0, 15.0), targetLength=1000.0, lengthMax=1300.0, slalomProb=0.3,
                 nVert=(7, 10), turnDia=(17.0, 58.0), turnBias=0.8, spiral=1.0, spiralCap=0.55, tailR=30.0, tailLen=10.0,
                 subDeg=(30.0, 90.0), linkMax=2.0, chicaneProb=0.086, pDecreasing=0.21, mainMaxDeg=145.0, complexP=(0.28, 0.63),
                 straightMin=6.2, featMargin=6.7, hairpinR=(4.5, 14.0), hairpinRbias=0.8, hairpinRate=(3.3, 5.25))
    if params: R.update(params.get(event, {})); R.update(params.get('both', {}))
    return R


class Rng:
    def __init__(self, seed): self.r = np.random.RandomState(seed)
    def rand(self, n=None): return self.r.random_sample() if n is None else self.r.random_sample(n)
    def randi(self, m): return int(np.ceil(m * self.r.random_sample()))


# ======================================================================= legacy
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


def draw_course_legacy(event, R, w, Ltarget, sev, g):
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


# ======================================================================= FS 2027
# A corner (one polygon vertex) is a CHAIN of pieces: ('arc', r_signed, ang_rad)
# or ('link', length_m). part[k] names each piece for the feature table.

def turn_dia_fs(R, sev, u):
    """constant-turn diameter (centreline, m) inside the generator's
    calibration band, biased to the small end by turnBias and the severity"""
    return R['turnDia'][0] + u ** (R['turnBias'] * (0.5 + sev)) * (R['turnDia'][1] - R['turnDia'][0])


def design_corner_fs(phi, R, w, sev, g):
    """an ordinary vertex (net turn phi) as a complex of k = 1, 2 or 3 corners
    (real FS courses run 3-4 corners per straight): k = 1 a constant or a
    decreasing-radius turn; k = 2 a counter-turn linked to the main turn
    (esses); k = 3 turn - counter - turn or counter - main - counter. Links of
    0-linkMax m join the corners. Always nine draws."""
    a = abs(phi); sg = np.sign(phi)
    uk, up, um1, um2, ud1, ud2, ud3, ul1, ul2 = g.rand(9)
    r1 = turn_dia_fs(R, sev, ud1) / 2; r2 = turn_dia_fs(R, sev, ud2) / 2; r3 = turn_dia_fs(R, sev, ud3) / 2
    lo, hi = np.deg2rad(R['subDeg'][0]), np.deg2rad(R['subDeg'][1]); m1 = lo + um1 * (hi - lo); m2 = lo + um2 * (hi - lo)
    l1 = ul1 * R['linkMax']; l2 = ul2 * R['linkMax']
    amax = np.deg2rad(R['mainMaxDeg']); amin = np.deg2rad(15.0)
    P = R['complexP']
    if uk < P[0]:
        if up < R['pDecreasing'] and a > np.deg2rad(50):
            rb = max(0.55 * r1, 6.0, (R['minTurnDia'] - w) / 2)
            a1 = a * (0.4 + 0.2 * um1)
            return dict(type='decreasing', items=[('arc', sg * r1, a1), ('arc', sg * rb, a - a1)], part=['decreasing', 'decreasing'])
        return dict(type='turn', items=[('arc', sg * r1, a)], part=['turn'])
    if uk < P[0] + P[1]:
        m = min(m1, max(amax - a, amin))
        items = [('arc', -sg * r2, m), ('link', l1), ('arc', sg * r1, a + m)]
        if up >= 0.5: items = items[::-1]
        return dict(type='esses', items=items, part=[it[0] == 'arc' and 'turn' or 'straight' for it in items])
    if up < 0.5:                                   # turn - counter - turn
        m1 = max(min(m1, a + m2 - amin), amin)
        m2 = min(m2, max(amax - a + m1, amin))      # the last turn stays <= mainMaxDeg
        items = [('arc', sg * r1, m1), ('link', l1), ('arc', -sg * r2, m2), ('link', l2), ('arc', sg * r3, a - m1 + m2)]
    else:                                          # counter - main - counter
        s = min(1.0, max(amax - a, 2 * amin) / (m1 + m2))
        m1 *= s; m2 *= s
        items = [('arc', -sg * r1, m1), ('link', l1), ('arc', sg * r2, a + m1 + m2), ('link', l2), ('arc', -sg * r3, m2)]
    return dict(type='complex', items=items, part=[it[0] == 'arc' and 'turn' or 'straight' for it in items])


def design_hairpin_fs(phi, R, w, sev, g):
    """the turnaround (FS D 6.1 / D 7.1 hairpin; >= 9 m turning diameter,
    D 1.1.10): a counter-turn, a link, a 155-205 deg hairpin, a link, a
    counter-turn - net turn = the vertex turn phi, so it drops into the polygon
    like any corner. Always six draws."""
    a = abs(phi); sg = np.sign(phi)
    ut, ur, us, uc, ul1, ul2 = g.rand(6)
    th = np.deg2rad(R['hairpinTurn'][0] + ut * (R['hairpinTurn'][1] - R['hairpinTurn'][0]))
    rh = R['hairpinR'][0] + ur ** R['hairpinRbias'] * (R['hairpinR'][1] - R['hairpinR'][0])
    rh = max(rh, (R['minTurnDia'] - w) / 2)
    ex = th - a
    g1 = ex * (0.25 + 0.5 * us); g2 = ex - g1
    rc = turn_dia_fs(R, sev, uc) / 2
    items = [('arc', -sg * rc, g1), ('link', ul1 * R['linkMax']), ('arc', sg * rh, th), ('link', ul2 * R['linkMax']), ('arc', -sg * rc, g2)]
    return dict(type='hairpin', items=items, part=['turn', 'straight', 'hairpin', 'straight', 'turn'])


def shrink_corner_fs(c, R, w):
    """a corner whose tangents do not fit its edges: radii and links x 0.8,
    radii never below the band / the 9 m turning diameter, its entry / exit
    transitions x 0.7; a turnaround keeps its hairpin radius (the real
    hairpin-radius distribution), only its counter-turns shrink"""
    rmin = max((R['minTurnDia'] - w) / 2, R['turnDia'][0] / 2)
    rdec = max(6.0, (R['minTurnDia'] - w) / 2)
    items = []
    for k, it in enumerate(c['items']):
        if it[0] == 'link':
            items.append(('link', it[1] * 0.8)); continue
        if c['part'][k] == 'hairpin':                # the turnaround keeps its radius (its counter-turns shrink)
            items.append(it); continue
        lo = rdec if (c['type'] == 'decreasing' and k == 1) else rmin
        items.append(('arc', np.sign(it[1]) * max(abs(it[1]) * 0.8, lo), it[2]))
    if c['type'] == 'decreasing':
        items[1] = ('arc', np.sign(items[1][1]) * min(abs(items[1][1]), abs(items[0][1])), items[1][2])
    return dict(type=c['type'], items=items, part=c['part'], tf=c.get('tf', 1.0) * 0.7)


def expand_fs(c, R):
    """the corner's pieces with entry / exit transitions (FS courses are cone
    lines, not exact arcs: real corners are 1.3-1.5 x their apex-arc length and
    a quarter of a real course runs at R 25-60 m). An arc that starts from (ends
    into) a straight, a link or an arc of the other sign gets, on that side, a
    tail arc of radius Rt = max(tailR, 2.5 |r|) and length tailLen, then a
    spiral of length Ls = spiral |r| as nSp sub-arcs of curvature
    k (j - 0.5) / nSp; if the transitions would take more than spiralCap of the
    arc's turn both are scaled down. The arc keeps the rest of its angle, so
    the net turn is unchanged. Returns a list of (kind, r or length, ang, base
    index); every sub-arc radius >= its base radius."""
    out = []; it = c['items']; n = len(it); M = R['nSp']
    for k in range(n):
        if it[k][0] == 'link':
            if it[k][1] > 1e-9: out.append(('link', it[k][1], 0.0, k))
            continue
        r, ang = it[k][1], it[k][2]; ar = abs(r); sg = np.sign(r)
        sIn = k == 0 or it[k - 1][0] == 'link' or np.sign(it[k - 1][1]) != sg
        sOut = k == n - 1 or it[k + 1][0] == 'link' or np.sign(it[k + 1][1]) != sg
        ns = int(sIn) + int(sOut)
        Rt = max(R['tailR'], 2.5 * ar); Ls = R['spiral'] * ar * c.get('tf', 1.0); Lt = R['tailLen'] * c.get('tf', 1.0)
        use = ns * (Ls / (2 * ar) + Lt / Rt)                 # heading the transitions take
        f0 = min(1.0, R['spiralCap'] * ang / use) if ns else 0.0
        Ls *= f0; Lt *= f0
        core = ang - ns * (Ls / (2 * ar) + Lt / Rt)
        if sIn:
            if Lt > 1e-9: out.append(('arc', sg * Rt, Lt / Rt, k))
            for j in range(1, M + 1):
                f = (j - 0.5) / M; out.append(('arc', r / f, Ls / M * f / ar, k))
        out.append(('arc', r, core, k))
        if sOut:
            for j in range(M, 0, -1):
                f = (j - 0.5) / M; out.append(('arc', r / f, Ls / M * f / ar, k))
            if Lt > 1e-9: out.append(('arc', sg * Rt, Lt / Rt, k))
    return out


def chain_pose(pieces):
    q = np.zeros(3)
    for p in pieces:
        if p[0] == 'link':
            q[0] += p[1] * np.cos(q[2]); q[1] += p[1] * np.sin(q[2])
        else:
            r = p[1]; th0 = q[2]; th1 = th0 + np.sign(r) * p[2]
            q[0] += (np.sin(th1) - np.sin(th0)) * r; q[1] -= (np.cos(th1) - np.cos(th0)) * r; q[2] = th1
    return q


def tangents_fs(c, R, uin, uout):
    q = chain_pose(expand_fs(c, R))
    al = np.arctan2(uin[1], uin[0])
    W = np.array([[np.cos(al), -np.sin(al)], [np.sin(al), np.cos(al)]]) @ q[:2]
    t = np.linalg.solve(np.column_stack([uin, uout]), W)
    # a negative tangent length is a chain that starts past (ends before) the
    # vertex on the edge line - valid geometry for the asymmetric complexes;
    # the straights S >= straightMin and checkPlan decide
    return t[0], t[1]


def corner_len_fs(c, R):
    return float(sum(p[1] if p[0] == 'link' else abs(p[1]) * p[2] for p in expand_fs(c, R)))


def straight_feature_fs(L, R, w, sev, g, state):
    """a straight of length L: a slalom (probability slalomProb per eligible
    straight while the course has fewer than slalomMax), else a double chicane
    (chicaneProb x (0.5 + severity), or always when L > the 80 m limit), else
    plain. Exactly four draws before the feature's own, whatever the branch."""
    u1, u2, u3, u4 = g.rand(4)
    mg = 2 * R['featMargin']                       # plain straight kept at each end of a feature
    canSlalom = state['nSlalom'] < R['slalomMax'] and L - mg >= 4 * R['slalom'][0]
    canChicane = L - mg >= 40
    if canSlalom and u1 < R['slalomProb']:
        kind = 'slalom'
    elif canChicane and (u2 < R['chicaneProb'] * (0.5 + sev) or L > R['straightMax']):
        kind = 'chicane'
    elif canSlalom and L > R['straightMax']:
        kind = 'slalom'
    else:
        return [('straight', L)], [('straight', L)]
    avail = L - mg
    if kind == 'slalom':
        ss, row, adv = slalom_segs_fs(R, avail, u3, u4)
        state['nSlalom'] += 1
    else:
        ss, row, adv = chicane_segs_fs(R, avail, u3, u4, g)
    L1 = (L - adv) / 2
    if L1 > R['straightMax']:                     # still too long: each half gets its own feature
        s1, r1 = straight_feature_fs(L1, R, w, sev, g, state); s2, r2 = straight_feature_fs(L1, R, w, sev, g, state)
        return s1 + ss + s2, r1 + [row] + r2
    return [('straight', L1)] + ss + [('straight', L1)], [('straight', L1), row, ('straight', L1)]


def slalom_segs_fs(R, avail, u3, u4):
    """cones in a straight line at spacing p inside the FS band (D 6.1: 7.5-12 m,
    D 7.1: 9-15 m), 4 or 6 cones; the same zero-net weave as the legacy slalom"""
    lo, hi = R['slalom']
    p = lo + u3 * (hi - lo)
    nHalf = 4 + 2 * (u4 < 0.5)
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


def chicane_segs_fs(R, avail, u3, u4, g):
    """a double chicane (D 6.1 / D 7.1 'chicanes'), as the legacy one; two more draws"""
    r = 8 + u3 * 6; a = np.deg2rad(30 + u4 * 25); Lm = 6 + g.rand() * 8; flip = g.rand() < 0.5
    while 4 * r * np.sin(a) + Lm > avail and r > 6:
        r *= 0.85; Lm = max(4, Lm * 0.8)
    out = [arc(r, a), arc(-r, a)]; back = [arc(-r, a), arc(r, a)]
    if flip:
        out = [arc(-r, a), arc(r, a)]; back = [arc(r, a), arc(-r, a)]
    fs = out + [('straight', Lm)] + back
    return fs, ('chicane', 2 * r), simulate(fs)[0]


def vertex_turns(V):
    n = len(V)
    E = np.roll(V, -1, axis=0) - V; L = np.hypot(E[:, 0], E[:, 1]); u = E / L[:, None]
    phi = np.zeros(n)
    for i in range(n):
        a = u[i - 1]; b = u[i]; phi[i] = np.arctan2(a[0] * b[1] - a[1] * b[0], a @ b)
    return L, u, phi


def fit_straights(S0, u, Smin, Ltot):
    """the straights closest to S0 (least squares) that keep the loop closed
    (sum S_i u_i unchanged), give the course its length (sum S_i = Ltot) and
    are all >= Smin: equality-constrained least squares with the violators
    clamped at Smin one round at a time. Returns None when infeasible."""
    n = len(S0); A = np.vstack([u[:, 0], u[:, 1], np.ones(n)])
    b = A @ S0; b[2] = Ltot
    fixed = np.zeros(n, bool); S = S0.copy()
    for it in range(n):
        free = ~fixed
        if free.sum() < 3: return None
        Af = A[:, free]; bf = b - A[:, fixed] @ np.full(fixed.sum(), Smin)
        M = Af @ Af.T
        if abs(np.linalg.det(M)) < 1e-9: return None
        x = S0[free] + Af.T @ np.linalg.solve(M, bf - Af @ S0[free])
        S = np.full(n, Smin); S[free] = x
        bad = free & (S < Smin - 1e-9)
        if not bad.any(): return S
        fixed |= bad
    return None


def draw_course_fs(event, R, w, Ltarget, sev, g):
    closed = event == 'endurance'
    sev = min(max(sev, 0), 1)
    for attempt in range(30):
        n = R['nVert'][0] + int(np.floor((R['nVert'][1] - R['nVert'][0] + 1) * g.rand())) + int(np.floor(2 * sev + 0.5))
        R0 = Ltarget / (2 * np.pi) * 1.05
        th = np.sort(np.mod(np.arange(n) * 2 * np.pi / n + 0.5 * (2 * np.pi / n) * (g.rand(n) - 0.5), 2 * np.pi))
        rad = R0 * (1 + R['radJitter'] * (0.5 + sev) * (2 * g.rand(n) - 1))
        V = np.column_stack([rad * np.cos(th), rad * np.sin(th)])
        rate = R['hairpinRate'][0] + g.rand() * (R['hairpinRate'][1] - R['hairpinRate'][0])
        score = g.rand(n)
        L, u, phi = vertex_turns(V)
        if np.any(np.abs(phi) > np.deg2rad(140)) or np.any(np.abs(phi) < np.deg2rad(12)):
            continue
        nHp = min(int(np.floor(rate * Ltarget / 1000 + 0.5)), n // 2)
        key = score + np.abs(phi) / np.pi                       # larger vertex turns need smaller counter-turns
        isHp = np.zeros(n, bool)
        for i in np.argsort(-key, kind='stable'):
            if isHp.sum() >= nHp: break
            if isHp[i - 1] or isHp[(i + 1) % n]: continue        # no two turnarounds on neighbouring vertices
            isHp[i] = True
        # corner designs (drawn once), then the polygon scale that makes the
        # course exactly Ltarget long: corners do not scale with the polygon,
        # so perimeter' = Ltarget + sum(tangents) - sum(corner lengths)
        corners = [design_hairpin_fs(phi[i], R, w, sev, g) if isHp[i] else design_corner_fs(phi[i], R, w, sev, g) for i in range(n)]
        Smin = R['straightMin']; good = False
        for shrink in range(7):
            tin = np.zeros(n); tout = np.zeros(n)
            for i in range(n): tin[i], tout[i] = tangents_fs(corners[i], R, u[i - 1], u[i])
            C = sum(corner_len_fs(c, R) for c in corners)
            P = Ltarget + np.sum(tin) + np.sum(tout) - C
            if P > 0:
                scale = P / np.sum(L)
                S = L * scale - tout - np.roll(tin, -1)
                if np.any(S < Smin - 1e-9):
                    S = fit_straights(S, u, Smin, Ltarget - C)
                if S is not None: good = True; break
            for i in range(n):                                  # nothing fits: every corner smaller
                corners[i] = shrink_corner_fs(corners[i], R, w)
        if not good: continue
        order = list(range(n))
        if not closed:
            i0 = int(np.argmax(S)); order = list(range(i0, n)) + list(range(0, i0))
        segs = []; feats = []; state = {'nSlalom': 0}
        for i in order:
            fs, rows = straight_feature_fs(S[i], R, w, sev, g, state)
            segs += fs; feats += rows
            c = corners[(i + 1) % n]
            ex = expand_fs(c, R)
            for k, it in enumerate(c['items']):
                sub = [p for p in ex if p[3] == k]
                if not sub: continue
                if it[0] == 'link':
                    segs.append(('straight', it[1])); feats.append(('straight', it[1])); continue
                segs += [arc(p[1], p[2]) for p in sub]
                feats.append((c['part'][k], 2 * abs(it[1]) + w, abs(it[1]), np.rad2deg(sum(p[2] for p in sub)), len(sub)))
        return segs, feats, True
    return [], [], False


# ======================================================================= common
def segs_to_track(segs, closed, staging=0.30):
    if not closed: segs = [('straight', staging)] + segs
    L = np.array([seg_len(s) for s in segs])
    k = np.array([0.0 if s[0] == 'straight' else 1.0 / s[1] for s in segs])
    tr = geom.segments_to_track(L, k, closed, do_close=False)
    tr['segs'] = segs
    return tr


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


def length_ok(Lc, R, Lt):
    if abs(Lc / Lt - 1) > 0.3: return False
    if R.get('ruleset') == 'FS2027' and Lc >= R['lengthMax']: return False
    return True


def proxy_target(event, seed, target=None):
    """the seed's target proxy-B speed: the golden-ratio quantile of the seed
    (no draw from the course's random stream) on the piecewise-linear
    quantile function through (0.1, p10), (0.5, p50), (0.9, p90)"""
    p10, p50, p90 = target or PROXYB_REAL[event]
    q = (seed * 0.6180339887498949) % 1.0
    if q <= 0.5: return p10 + (q - 0.1) * (p50 - p10) / 0.4
    return p50 + (q - 0.5) * (p90 - p50) / 0.4


def generate(event, seed, severity=None, bands=None, calibrate=None, max_tries=12, ruleset='FS2027', speed_target=None, params=None):
    if bands is not None: ruleset = 'FSAE-legacy' if bands == 'code' else bands
    R = rule_bands(event, ruleset, params); w = R['widthMin']; Lt = R['targetLength']; closed = event == 'endurance'
    legacy = R['ruleset'] == 'FSAE-legacy'
    if severity is None: severity = 0.6 if legacy else 0.5
    draw = draw_course_legacy if legacy else draw_course_fs
    sd = seed
    for attempt in range(max_tries):
        sev = severity
        g = Rng(sd)
        segs, feats, ok = draw(event, R, w, Lt, sev, g)
        tr = None
        if ok:
            tr = segs_to_track(segs, closed)
            ok = check_plan(tr, w)
            Lc = tr['L'] - (0 if closed else 0.30)
            if ok and not length_ok(Lc, R, Lt): ok = False
        if ok and calibrate == 'proxyB':
            vt = proxy_target(event, seed, speed_target)
            v = TS.speed_proxies(tr)['vavgB']
            lo, hi = 0.0, 1.0; best = (abs(v - vt), v, tr, feats, sev)
            for it in range(8):
                if abs(best[0]) <= 0.02 * vt: break
                if v > vt: lo = sev
                else: hi = sev
                sev = (lo + hi) / 2
                g = Rng(sd); s2, f2, ok2 = draw(event, R, w, Lt, sev, g)
                if not ok2: continue
                t2 = segs_to_track(s2, closed)
                if not check_plan(t2, w) or not length_ok(t2['L'] - (0 if closed else 0.30), R, Lt): continue
                v = TS.speed_proxies(t2)['vavgB']
                if abs(v - vt) < best[0]: best = (abs(v - vt), v, t2, f2, sev)
            _, v, tr, feats, sev = best
        if ok and calibrate == 'proxy' and legacy:          # the 8 Nov comparison's legacy emulation
            v = 3.6 * TS.speed_proxies(tr)['vavgB']; lo_b, hi_b = R['avgSpeed']
            if v < lo_b or v > hi_b: ok = False
        if ok:
            tr['features'] = feats; tr['severity'] = sev; tr['seed_used'] = sd; tr['width'] = w; tr['ruleset'] = R['ruleset']
            return tr
        sd += 7919
    return None


def rule_violations(t, event, ruleset='FS2027'):
    """FS 2027 checks on a generated course (independent of the generator's own
    feature table): straights <= 80 m (D 6.1 / D 7.1), minimum turning diameter
    2 R + w >= 9 m on every arc (D 1.1.10), width >= 3 m, slalom spacing band,
    AX < 1.5 km / END lap within 30 % of 1 km, <= 2 slaloms, >= 1 hairpin."""
    if ruleset != 'FS2027': return []
    R = rule_bands(event, 'FS2027'); w = t['width']; v = []
    segs = t['segs']; st = None
    # straight runs (consecutive 'straight' segments of the plan; slalom sub-straights excluded by kappa)
    run = 0.0; longest = 0.0
    for sg in segs + ([segs[0]] if t['closed'] else []):
        if sg[0] == 'straight': run += sg[1]
        else:
            longest = max(longest, run); run = 0.0
    longest = max(longest, run)
    if longest > R['straightMax'] + 1e-6: v.append('straight %.1f m' % longest)
    rmin = min(abs(sg[1]) for sg in segs if sg[0] == 'corner')
    if 2 * rmin + w < R['minTurnDia'] - 1e-9: v.append('turning dia %.2f m' % (2 * rmin + w))
    if w < R['widthMin']: v.append('width')
    sl = [f for f in t['features'] if f[0] == 'slalom']
    if len(sl) > R['slalomMax']: v.append('%d slaloms' % len(sl))
    for f in sl:
        if not (R['slalom'][0] - 1e-9 <= f[1] <= R['slalom'][1] + 1e-9): v.append('slalom %.2f m' % f[1])
    L = t['L'] - (0 if t['closed'] else 0.30)
    if event == 'autocross' and L >= 1500: v.append('length')
    if event == 'endurance' and abs(L / 1000 - 1) > 0.3: v.append('length')
    if not any(f[0] == 'hairpin' for f in t['features']): v.append('no hairpin')
    return v

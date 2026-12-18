#!/usr/bin/env python3
"""MR003A_FRM_007_IndependentBeamFE.py  -  independent 3-D beam FE cross-check of the MR003 r6.3e frame
(Midnight Racing, RIT Dubai, FS 2027).  Written 22 Nov 2026 as a closeout check of MRSolve job e062 (mhbR63e2.m).

What it does
  1. validates its own 12-DOF beam element (Euler-Bernoulli and Timoshenko) and its end-release code against
     closed-form cantilever / propped-cantilever results;
  2. builds the r6.3e frame from the ISSUED skeleton CSV (MR003_frame_r6p3e_skeleton.csv): NODE points, MEMBER rows,
     HOOP polylines (front-hoop R150 bend discretised by the code), plus the engine / boss-link / rack-link stand-ins
     that MRSolve uses (they are not in the skeleton; listed in ENGINE_MODEL below, sourced from e062 F);
  3. runs the MRSolve torsion definition (mhbTorsion.m: free-free, equal vertical couples on PL PU F7 F8 / CL CU PB PM,
     3-2-1 supports M1_L xyz, M1_R xz, PB_L z, K = T^2 / (2U)) with the engine in and out;
  4. runs the 14 MRSolve static cases (frameLoadCasesFE loads + lumped masses saved in e062) with its own inertia relief
     and reports the MRSolve utilization (305 MPa weld basis / 1.5 recurring / 1.15 rare, gusset-tip moments);
  5. compares everything with MRSolve and writes JSON / CSV results and the 1920 x 1080 figure.

Car frame: X rearward, Y left, Z up, mm.  Units inside: N, mm, MPa, N mm.
Usage: python3 MR003A_FRM_007_IndependentBeamFE.py --skeleton <csv> --e062 <e062_r63e_final.mat> --out <dir>
Needs numpy, scipy, matplotlib, h5py (the e062 file is MATLAB v7.3 = HDF5).
"""
import argparse, csv, json, math, os, re, sys
import numpy as np
import scipy.linalg as sla

# ---------------------------------------------------------------------------------------------------------------------
# material sets
MAT_TASK = dict(name='4130 datasheet (E 205, G 80 GPa)', E=205e3, G=80.0e3, nu=0.29)   # [S] AISI 4130 normalised datasheet
MAT_MRS_T = dict(name='MRSolve torsion (E 200, nu 0.3 -> G 76.9 GPa)', E=200e3, G=200e3 / 2.6, nu=0.3)  # [S] mhbTorsion.m
MAT_MRS_S = dict(name='MRSolve static (E 200, G 77 GPa)', E=200e3, G=77e3, nu=0.3)     # [S] mhbFrameFE.m
RHO = 7.85e-6                                                                            # kg/mm^3 [S] suite value

# MRSolve stand-in sections (e062 F.M.tubes) [S]
SEC = {'LNK': (12.0, 6.0), 'LNKB': (12.4, 6.2), 'ENG': (80.0, 6.0), 'ENGCG': (60.0, 6.0)}
# engine / link model as MRSolve builds it (e062 res(2).F, cls mount / plate / engine) [S]
BOSSES = ['EA', 'EB', 'EC', 'ED', 'ELa', 'ELb']
LINKS = [('M8_R', 'EA', 'LNKB', 'mount', 'pinB'), ('M8_L', 'EB', 'LNKB', 'mount', 'pinB'),
         ('ME_R', 'EA', 'LNK', 'plate', 'pinB'), ('ME_L', 'EB', 'LNK', 'plate', 'pinB'),
         ('DHa', 'EC', 'LNK', 'plate', None), ('DLa', 'ELa', 'LNK', 'plate', None), ('DHa', 'ELa', 'LNK', 'plate', None),
         ('DHb', 'ED', 'LNK', 'plate', None), ('DLb', 'ELb', 'LNK', 'plate', None), ('DHb', 'ELb', 'LNK', 'plate', None),
         ('RS_L', 'RS_R', 'LNK', 'plate', 'rack')]
# the four skeleton members that end on the FT tab faces are carried in the FE by the links above (skeleton notes) [S]
TABFACE = ('EB_TAB_STUB', 'EB_TAB_STRUT', 'EA_TAB_STUB', 'EA_TAB_STRUT')
TORSION_FRONT = ['PL', 'PU', 'F7', 'F8']      # [S] e062 F.M.loads.front
TORSION_REAR = ['CL', 'CU', 'PB', 'PM']       # [S] e062 F.M.loads.rear
T_TEST = 1000.0e3                             # N mm (1000 N m) [S] mhbTorsion default (linear: scales only u)


# ---------------------------------------------------------------------------------------------------------------------
# section and element
def tube(D, t):
    d = D - 2 * t
    A = math.pi / 4 * (D ** 2 - d ** 2)
    I = math.pi / 64 * (D ** 4 - d ** 4)
    return A, I, 2 * I


def kappa_shear(D, t, nu):
    """Cowper (1966) shear coefficient: thin round tube 2(1+nu)/(4+3nu), solid round 6(1+nu)/(7+6nu)."""
    return 6 * (1 + nu) / (7 + 6 * nu) if t >= D / 2 - 1e-9 else 2 * (1 + nu) / (4 + 3 * nu)


def frame_axes(xa, xb):
    L = np.linalg.norm(xb - xa); ex = (xb - xa) / L
    ref = np.array([0.0, 0.0, 1.0]) if abs(ex[2]) < 0.9 else np.array([0.0, 1.0, 0.0])
    ey = np.cross(ref, ex); ey /= np.linalg.norm(ey); ez = np.cross(ex, ey)
    return L, np.vstack([ex, ey, ez])


def k_local(L, A, I, J, E, G, timo=False, kap=0.5):
    phi = 12 * E * I / (kap * G * A * L ** 2) if timo else 0.0
    k = np.zeros((12, 12))
    k[np.ix_([0, 6], [0, 6])] = E * A / L * np.array([[1, -1], [-1, 1]])
    k[np.ix_([3, 9], [3, 9])] = G * J / L * np.array([[1, -1], [-1, 1]])
    a1 = 12 * E * I / (L ** 3 * (1 + phi)); a2 = 6 * E * I / (L ** 2 * (1 + phi))
    a3 = (4 + phi) * E * I / (L * (1 + phi)); a4 = (2 - phi) * E * I / (L * (1 + phi))
    iv = [1, 5, 7, 11]   # v, rz : standard slope-deflection signs
    k[np.ix_(iv, iv)] = [[a1, a2, -a1, a2], [a2, a3, -a2, a4], [-a1, -a2, a1, -a2], [a2, a4, -a2, a3]]
    iw = [2, 4, 8, 10]   # w, ry : w pairs with -ry
    k[np.ix_(iw, iw)] = [[a1, -a2, -a1, -a2], [-a2, a3, a2, a4], [-a1, a2, a1, a2], [-a2, a4, a2, a3]]
    return k


def condense(k, C):
    """Static condensation of released end DOF directions C (12 x r, local): k' = k - k C (C' k C)^-1 C' k."""
    if C is None or C.shape[1] == 0:
        return k
    kc = k - k @ C @ np.linalg.solve(C.T @ k @ C, C.T @ k)
    return 0.5 * (kc + kc.T)


def release_matrix(lam, rel):
    """rel: list of (end 0|1, kind, axis).  kind 'sph' = all 3 rotations free at that end (spherical / pinned boss),
    'ball' = both bending rotations free, 'tors' = rotation about the member axis free, 'axis' = rotation about the
    given global axis free."""
    cols = []
    for end, kind, ax in rel:
        r0 = 3 + 6 * end
        if kind in ('sph', 'ball'):
            for j in ((0, 1, 2) if kind == 'sph' else (1, 2)):
                c = np.zeros(12); c[r0 + j] = 1; cols.append(c)
        elif kind == 'tors':
            c = np.zeros(12); c[r0] = 1; cols.append(c)
        elif kind == 'axis':
            c = np.zeros(12); c[r0:r0 + 3] = lam @ (np.asarray(ax) / np.linalg.norm(ax)); cols.append(c)
    if not cols:
        return None
    C = np.array(cols).T
    q, r = np.linalg.qr(C)                                   # drop dependent directions
    keep = np.abs(np.diag(r)) > 1e-9
    return q[:, keep]


class Frame:
    def __init__(self, names, X):
        self.names = list(names); self.X = np.asarray(X, float); self.id = {n: i for i, n in enumerate(self.names)}
        self.el = []      # dicts: a b lab cls tube D t rel

    def add(self, a, b, lab, cls, tubecode, D, t, rel=None, U=None, Ub=None):
        self.el.append(dict(a=self.id[a], b=self.id[b], lab=lab, cls=cls, tube=tubecode, D=float(D), t=float(t),
                            rel=rel or [], U=U, Ub=Ub))

    def copy_without(self, pred):
        F = Frame(self.names, self.X); F.el = [dict(e) for e in self.el if not pred(e)]; return F

    def assemble(self, mat, timo=False):
        n = len(self.names); K = np.zeros((6 * n, 6 * n)); self.kl = []; self.T = []
        for e in self.el:
            xa, xb = self.X[e['a']], self.X[e['b']]
            L, lam = frame_axes(xa, xb)
            A, I, J = tube(e['D'], e['t'])
            fe = e.get('Efac', 1.0)
            k = k_local(L, A, I, J, fe * mat['E'], fe * mat['G'], timo, kappa_shear(e['D'], e['t'], mat['nu']))
            k = condense(k, release_matrix(lam, e['rel']))
            T = np.kron(np.eye(4), lam)
            kg = T.T @ k @ T
            d = np.r_[6 * e['a']:6 * e['a'] + 6, 6 * e['b']:6 * e['b'] + 6]
            K[np.ix_(d, d)] += kg
            e.update(L=L, A=A, I=I, J=J); self.kl.append(k); self.T.append(T)
        return 0.5 * (K + K.T)

    def end_forces(self, u):
        out = np.zeros((len(self.el), 12))
        for i, e in enumerate(self.el):
            d = np.r_[6 * e['a']:6 * e['a'] + 6, 6 * e['b']:6 * e['b'] + 6]
            out[i] = self.kl[i] @ (self.T[i] @ u[d])
        return out

    def strain_energy(self, u):
        Ue = np.zeros((len(self.el), 3))   # axial, bending, torsion
        for i, e in enumerate(self.el):
            d = np.r_[6 * e['a']:6 * e['a'] + 6, 6 * e['b']:6 * e['b'] + 6]
            ul = self.T[i] @ u[d]; k = self.kl[i]
            for j, ix in enumerate(([0, 6], [1, 2, 4, 5, 7, 8, 10, 11], [3, 9])):
                Ue[i, j] = 0.5 * ul[ix] @ k[np.ix_(ix, ix)] @ ul[ix]
        return Ue


def solve_fixed(K, f, fix):
    n = K.shape[0]; free = np.setdiff1d(np.arange(n), fix)
    u = np.zeros(n); u[free] = sla.solve(K[np.ix_(free, free)], f[free], assume_a='sym')
    return u


# ---------------------------------------------------------------------------------------------------------------------
# 1. validation
def validate():
    rows = []
    D, t, L = 25.4, 1.245, 500.0                       # [A] test tube 1.0 x 0.049 in, 500 mm cantilever
    A, I, J = tube(D, t)
    for mat in (MAT_TASK,):
        E, G = mat['E'], mat['G']
        P, Tq, Na = 100.0, 10.0e3, 1000.0              # [A] N, N mm, N
        for nel in (1, 4):
            for skew in (False, True):
                if skew:
                    d = np.array([0.6, -0.48, 0.64]); d /= np.linalg.norm(d)     # [A] arbitrary 3-D direction
                else:
                    d = np.array([1.0, 0.0, 0.0])
                pts = [i / nel * L * d for i in range(nel + 1)]
                Fm = Frame([f'n{i}' for i in range(nel + 1)], pts)
                for i in range(nel):
                    Fm.add(f'n{i}', f'n{i + 1}', f'e{i}', 'test', 'C', D, t)
                for timo in (False, True):
                    K = Fm.assemble(mat, timo)
                    p1 = np.cross(d, [0, 0, 1.0]); p1 = p1 / np.linalg.norm(p1) if np.linalg.norm(p1) > 1e-9 else np.array([0, 1.0, 0])
                    p2 = np.cross(d, p1)
                    f = np.zeros(K.shape[0]); tip = 6 * nel
                    f[tip:tip + 3] = P * p1 + Na * d; f[tip + 3:tip + 6] = Tq * d
                    u = solve_fixed(K, f, np.arange(6))
                    dl = u[tip:tip + 3] @ p1; ax = u[tip:tip + 3] @ d; tw = u[tip + 3:tip + 6] @ d
                    kap = kappa_shear(D, t, mat['nu'])
                    dl_cf = P * L ** 3 / (3 * E * I) + (P * L / (kap * G * A) if timo else 0.0)
                    rows.append(dict(case=f"cantilever {nel} el, {'skewed 3-D' if skew else 'axis-aligned'}, {'Timoshenko' if timo else 'Euler-Bernoulli'}",
                                     tip_defl_FE=dl, tip_defl_CF=dl_cf, err_defl=dl / dl_cf - 1,
                                     twist_FE=tw, twist_CF=Tq * L / (G * J), err_twist=tw / (Tq * L / (G * J)) - 1,
                                     axial_FE=ax, axial_CF=Na * L / (E * A), err_axial=ax / (Na * L / (E * A)) - 1,
                                     cross_talk=abs(u[tip:tip + 3] @ p2)))
    # propped cantilever (fixed at x=0, simply supported at x=L via a SPHERICAL end release on a fixed node),
    # midspan point load: prop reaction 5P/16, midspan deflection 7 P L^3 / (768 E I)  [S] standard beam tables
    E = MAT_TASK['E']; G = MAT_TASK['G']; P = 100.0
    Fm = Frame(['a', 'm', 'b'], [[0, 0, 0], [L / 2, 0, 0], [L, 0, 0]])
    Fm.add('a', 'm', 'e1', 'test', 'C', D, t); Fm.add('m', 'b', 'e2', 'test', 'C', D, t, rel=[(1, 'ball', None)])
    K = Fm.assemble(MAT_TASK); f = np.zeros(18); f[6 + 2] = -P
    fix = np.r_[0:6, 12:18]
    u = solve_fixed(K, f, fix); R = K @ u - f
    rows.append(dict(case='propped cantilever (ball release at the prop), midspan load', tip_defl_FE=-u[8],
                     tip_defl_CF=7 * P * L ** 3 / (768 * E * I), err_defl=-u[8] / (7 * P * L ** 3 / (768 * E * I)) - 1,
                     twist_FE=R[14], twist_CF=5 * P / 16, err_twist=R[14] / (5 * P / 16) - 1,
                     axial_FE=float('nan'), axial_CF=float('nan'), err_axial=float('nan'), cross_talk=abs(R[16])))
    return rows


# ---------------------------------------------------------------------------------------------------------------------
# 2. skeleton -> frame
def read_skeleton(path):
    pts, members, hoops, meta = {}, [], [], {}
    with open(path, newline='') as fh:
        for row in csv.reader(fh):
            if not row or row[0].startswith('#'):
                continue
            k = row[0]
            if k == 'POINT':
                pts[row[1]] = dict(type=row[2], x=np.array([float(row[3]), float(row[4]), float(row[5])]))
            elif k == 'MEMBER':
                members.append(dict(lab=row[1], a=row[2], b=row[3], cls=row[4], tube=row[5], D=float(row[6]),
                                    t=float(row[7]), U=float(row[9]) if row[9] else None,
                                    Ub=float(row[10]) if row[10] else None))
            elif k == 'HOOP':
                hoops.append(dict(name=row[1], cls=row[2], tube=row[3], D=float(row[4]), t=float(row[5]),
                                  path=[(s.split(':')[0], float(s.split(':')[1])) for s in row[6].split(';')]))
            elif k == 'META':
                meta[row[1]] = row[2]
    return pts, members, hoops, meta


def fillet_path(P, R):
    """Polyline P (m x 3) with bend radii R (m): list of segments ('L', p0, p1) / ('A', centre, p0, p1, normal)."""
    segs, start = [], P[0]
    for i in range(1, len(P) - 1):
        if R[i] <= 0:
            segs.append(('L', start, P[i])); start = P[i]; continue
        u1 = (P[i] - P[i - 1]) / np.linalg.norm(P[i] - P[i - 1]); u2 = (P[i + 1] - P[i]) / np.linalg.norm(P[i + 1] - P[i])
        th = math.acos(np.clip(u1 @ u2, -1, 1)); tl = R[i] * math.tan(th / 2)
        t1 = P[i] - tl * u1; t2 = P[i] + tl * u2
        bis = (u2 - u1) / np.linalg.norm(u2 - u1); c = P[i] + bis * R[i] / math.cos(th / 2)
        segs.append(('L', start, t1)); segs.append(('A', c, t1, t2)); start = t2
    segs.append(('L', start, P[-1]))
    return segs


def arc_param(c, p0, p1, x):
    r = np.linalg.norm(p0 - c); e1 = (p0 - c) / r; n = np.cross(p0 - c, p1 - c); n /= np.linalg.norm(n); e2 = np.cross(n, e1)
    v = x - c; ang = math.atan2(v @ e2, v @ e1); ang1 = math.atan2((p1 - c) @ e2, (p1 - c) @ e1)
    dist = abs(np.linalg.norm(v - (v @ n) * n) - r) + abs(v @ n)
    return ang, ang1, dist, (r, e1, e2)


def build_hoop(hp, pts, nodeNames, tol=0.5, ndiv=3):
    """Hoop elements: nodes that lie on the bent hoop centre line are kept, every arc span between them is split into
    ndiv equal-angle elements (MRSolve front hoop: FA..FA4, 3 + 3) [S e062 F.X]. If a node is not on the bent path
    (the main hoop nodes sit on the sharp polyline: M3 at the taper kink, MT at y 150) the hoop is chained straight
    through its nodes along the sharp polyline, as MRSolve does."""
    P = np.array([pts[n]['x'] for n, _ in hp['path']]); R = np.array([r for _, r in hp['path']])
    cand = [n for n in nodeNames]
    segs = fillet_path(P, R)
    on, s0 = [], 0.0
    newpts = []
    ok = True
    # parameterise
    seglen = []
    for s in segs:
        if s[0] == 'L':
            seglen.append(np.linalg.norm(s[2] - s[1]))
        else:
            a0, a1, _, (r, _, _) = arc_param(s[1], s[2], s[3], s[2]); seglen.append(abs(a1) * r)
    cum = np.r_[0, np.cumsum(seglen)]
    def locate(x):
        best = (1e9, None, None)
        for k, s in enumerate(segs):
            if s[0] == 'L':
                d = s[2] - s[1]; L = np.linalg.norm(d); q = np.clip((x - s[1]) @ d / L ** 2, 0, 1)
                dist = np.linalg.norm(s[1] + q * d - x); par = cum[k] + q * L
            else:
                ang, ang1, dist, (r, _, _) = arc_param(s[1], s[2], s[3], x)
                if ang < -1e-6 or ang > ang1 + 1e-6:
                    continue
                par = cum[k] + ang * r
            if dist < best[0]:
                best = (dist, par, k)
        return best
    for n in cand:
        dist, par, k = locate(pts[n]['x'])
        if dist < tol:
            on.append((par, n, k))
    # every node that sits on the SHARP polyline (within 10 mm [A]) must also sit on the bent centre line
    onBent = {n for _, n, _ in on}
    for n in cand:
        x = pts[n]['x']
        dS = min(np.linalg.norm(P[i] + np.clip((x - P[i]) @ (P[i + 1] - P[i]) / np.linalg.norm(P[i + 1] - P[i]) ** 2, 0, 1) * (P[i + 1] - P[i]) - x)
                 for i in range(len(P) - 1))
        if dS < 10.0 and n not in onBent:
            ok = False
    if ok:
        on.sort()
        chain = []
        for i in range(len(on) - 1):
            (p0, n0, k0), (p1, n1, k1) = on[i], on[i + 1]
            chain.append(n0)
            # arc spans between n0 and n1: insert the arc tangent points and ndiv-1 intermediate points per arc span
            stops = [p0] + [cum[k] for k in range(k0 + 1, k1 + 1) if p0 + 1e-6 < cum[k] < p1 - 1e-6] + [p1]
            for j in range(len(stops) - 1):
                a, b = stops[j], stops[j + 1]
                k = np.searchsorted(cum, 0.5 * (a + b)) - 1; s = segs[k]
                if s[0] == 'A' and b - a > 1e-6:
                    _, _, _, (r, e1, e2) = arc_param(s[1], s[2], s[3], s[2])
                    for q in range(1, ndiv):
                        ang = ((a + (b - a) * q / ndiv) - cum[k]) / r
                        newpts.append(s[1] + r * (math.cos(ang) * e1 + math.sin(ang) * e2)); chain.append(('new', len(newpts) - 1))
                if j < len(stops) - 2:     # an arc tangent point between two nodes becomes a node (MRSolve FA)
                    kk = int(np.argmin(np.abs(cum - b)))
                    xk = segs[kk][2] if segs[kk][0] == 'A' else segs[kk][1]
                    newpts.append(np.array(xk)); chain.append(('new', len(newpts) - 1))
        chain.append(on[-1][1])
        return chain, newpts, 'bent (R from the HOOP row)'
    # sharp polyline through the hoop nodes
    segsS = [('L', P[i], P[i + 1]) for i in range(len(P) - 1)]
    cumS = np.r_[0, np.cumsum([np.linalg.norm(P[i + 1] - P[i]) for i in range(len(P) - 1)])]
    onS = []
    for n in cand:
        x = pts[n]['x']; best = (1e9, None)
        for k, s in enumerate(segsS):
            d = s[2] - s[1]; L = np.linalg.norm(d); q = np.clip((x - s[1]) @ d / L ** 2, 0, 1)
            dist = np.linalg.norm(s[1] + q * d - x)
            if dist < best[0]:
                best = (dist, cumS[k] + q * L)
        if best[0] < 10.0:       # [A] 10 mm: MT is 6.8 mm off the sharp corner (MRSolve vertex)
            onS.append((best[1], n))
    onS.sort()
    return [n for _, n in onS], [], 'chained straight through its nodes (sharp polyline)'


def build_frame(skel_path):
    pts, members, hoops, meta = read_skeleton(skel_path)
    nodes = {n: p['x'] for n, p in pts.items() if p['type'] == 'NODE'}
    # rear engine bosses: META engine_boss_points [S]
    for m in re.finditer(r'(\w+) \[([-\d.]+) ([-\d.]+) ([-\d.]+)\]', meta.get('engine_boss_points', '')):
        nm, xyz = m.group(1), np.array([float(m.group(i)) for i in (2, 3, 4)])
        if nm in nodes:
            assert np.linalg.norm(nodes[nm] - xyz) < 0.2, nm
        else:
            nodes[nm] = xyz
    hoopChains, extra = [], {}
    names = list(nodes)
    for hp in hoops:
        chain, newpts, how = build_hoop(hp, {**pts, **{n: dict(x=x, type='NODE') for n, x in nodes.items()}}, names)
        labels = []
        for c in chain:
            if isinstance(c, tuple):
                x = newpts[c[1]]; side = '_L' if x[1] > 0 else '_R'
                nm = f"{hp['name'][0]}H{len([k for k in extra if k.endswith(side)]) + 1}{side}"
                extra[nm] = x; labels.append(nm)
            else:
                labels.append(c)
        hoopChains.append((hp, labels, how))
    nodes.update(extra)
    F = Frame(list(nodes), np.array(list(nodes.values())))
    for hp, ch, how in hoopChains:
        for a, b in zip(ch[:-1], ch[1:]):
            F.add(a, b, f'{a}-{b}', 'hoop', hp['tube'], hp['D'], hp['t'])
    skipped = []
    for m in members:
        if m['a'] in TABFACE or m['b'] in TABFACE:
            skipped.append(m['lab']); continue
        F.add(m['a'], m['b'], m['lab'], m['cls'], m['tube'], m['D'], m['t'], U=m['U'], Ub=m['Ub'])
    for a, b, sec, cls, rel in LINKS:
        r = []
        if rel == 'pinB':
            r = [(1, 'sph', None)]                       # MRSolve: ball + hinge about the member axis at the boss = spherical
        elif rel == 'rack':
            r = [(0, 'ball', None), (1, 'ball', None), (0, 'tors', None)]   # MRSolve RS-RS_: pin-pin bar
        F.add(a, b, f'{a}-{b}', cls, sec, *SEC[sec], rel=r)
    for i, a in enumerate(BOSSES):
        for b in BOSSES[i + 1:]:
            F.add(a, b, f'{a}-{b}', 'engine', 'ENG', *SEC['ENG'])
    info = dict(n_nodes=len(F.names), n_el=len(F.el), skipped_tabface=skipped,
                hoops=[(hp['name'], how, len(ch) - 1) for hp, ch, how in hoopChains], meta=meta, pts=pts)
    return F, info


def engine_out(F):
    """MRSolve engine-out model: the 15 'engine' members removed; only the rack-link releases kept (E.rel(end-2:end))."""
    G = F.copy_without(lambda e: e['cls'] == 'engine')
    for e in G.el:
        if e['lab'] != 'RS_L-RS_R':
            e['rel'] = []
    return G


# ---------------------------------------------------------------------------------------------------------------------
# 3. torsion (mhbTorsion definition)
def torsion(F, mat, timo=False):
    K = F.assemble(mat, timo); n = len(F.names); f = np.zeros(6 * n)
    def couple(sets, T):
        arm = sum(F.X[F.id[s + '_L'], 1] - F.X[F.id[s + '_R'], 1] for s in sets); Fz = T / arm
        for s in sets:
            f[6 * F.id[s + '_L'] + 2] += Fz; f[6 * F.id[s + '_R'] + 2] -= Fz
        return Fz
    Fzf = couple(TORSION_FRONT, +T_TEST); Fzr = couple(TORSION_REAR, -T_TEST)
    fix = np.array([6 * F.id['M1_L'] + 0, 6 * F.id['M1_L'] + 1, 6 * F.id['M1_L'] + 2, 6 * F.id['M1_R'] + 0,
                    6 * F.id['M1_R'] + 2, 6 * F.id['PB_L'] + 2])
    u = solve_fixed(K, f, fix)
    W = f @ u
    Kdeg = T_TEST ** 2 / W / 1000 * math.pi / 180
    def roll(sets):
        return np.mean([(u[6 * F.id[s + '_L'] + 2] - u[6 * F.id[s + '_R'] + 2]) / (F.X[F.id[s + '_L'], 1] - F.X[F.id[s + '_R'], 1]) for s in sets])
    Kpair = (T_TEST / 1000) / math.degrees(roll(TORSION_FRONT) - roll(TORSION_REAR))
    react = K @ u - f
    ev = np.linalg.eigvalsh(K); zero = int(np.sum(np.abs(ev) < 1e-9 * np.max(np.abs(ev))))
    Ue = F.strain_energy(u)
    return dict(K=Kdeg, Kpair=Kpair, u=u, f=f, Fz_front=Fzf, Fz_rear=Fzr, reactionMax=float(np.max(np.abs(react[fix]))),
                zeroModes=zero, Ue=Ue, energyCheck=Ue.sum() / (W / 2), split=(Ue.sum(0) / Ue.sum()).tolist(),
                theta_deg=math.degrees(roll(TORSION_FRONT) - roll(TORSION_REAR)))


# ---------------------------------------------------------------------------------------------------------------------
# 4. static cases with inertia relief (own implementation)
def inertia_relief(F, masses, f):
    """d'Alembert forces of the rigid-body acceleration that balances the nodal loads f (6n)."""
    n = len(F.names); r = F.X; m = masses; Mt = m.sum(); c = (m[:, None] * r).sum(0)
    Ft = f.reshape(n, 6)[:, :3].sum(0); Mo = np.cross(r, f.reshape(n, 6)[:, :3]).sum(0) + f.reshape(n, 6)[:, 3:].sum(0)
    Jo = np.zeros((3, 3))
    for i in range(n):
        Jo += m[i] * ((r[i] @ r[i]) * np.eye(3) - np.outer(r[i], r[i]))
    sk = lambda v: np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    A = np.block([[Mt * np.eye(3), -sk(c)], [sk(c), Jo]])
    q = np.linalg.solve(A, np.r_[Ft, Mo]); a, al = q[:3], q[3:]
    acc = a + np.cross(np.tile(al, (n, 1)), r)
    fi = np.zeros((n, 6)); fi[:, :3] = -m[:, None] * acc
    return fi.ravel(), a, al


def statics(F, mat, LCF, masses, kinds, Sy=305.0, SFr=1.5, SFd=1.15, leg=80.0, timo=False):
    K = F.assemble(mat, timo); n = len(F.names)
    # 3-2-1 on BB_L, PB_L, PB_R (MRSolve stations) - any statically determinate set gives the same forces
    fix = np.array([6 * F.id['BB_L'], 6 * F.id['BB_L'] + 1, 6 * F.id['BB_L'] + 2, 6 * F.id['PB_L'] + 1,
                    6 * F.id['PB_L'] + 2, 6 * F.id['PB_R'] + 2])
    free = np.setdiff1d(np.arange(6 * n), fix)
    cho = sla.cho_factor(K[np.ix_(free, free)])
    nE, nC = len(F.el), len(LCF)
    D = np.array([e['D'] for e in F.el]); A = np.array([e['A'] for e in F.el]); I = np.array([e['I'] for e in F.el])
    L = np.array([e['L'] for e in F.el])
    out = dict(uEnd=np.zeros((nE, 2, nC)), uTip=np.zeros((nE, nC)), uShear=np.zeros((nE, nC)), N=np.zeros((nE, nC)),
               EF=np.zeros((nE, 12, nC)), U=[], resid=np.zeros(nC), allow=np.zeros(nC), sig=np.zeros((nE, 4, nC)))
    for c in range(nC):
        f = LCF[c].ravel().copy()
        fi, a, al = inertia_relief(F, masses, f); f = f + fi
        u = np.zeros(6 * n); u[free] = sla.cho_solve(cho, f[free]); out['U'].append(u)
        out['resid'][c] = np.max(np.abs((K @ u - f)[fix]))
        EF = F.end_forces(u); out['EF'][:, :, c] = EF
        allow = Sy / (SFd if kinds[c] == 'design' else SFr); out['allow'][c] = allow
        sa = np.abs(EF[:, 6]) / A; tq = np.abs(EF[:, 9]) * (D / 2) / (2 * I)
        m1 = np.c_[-EF[:, 4], -EF[:, 5]]; m2 = np.c_[EF[:, 10], EF[:, 11]]
        vm = lambda M: np.sqrt((sa + M * (D / 2) / I) ** 2 + 3 * tq ** 2) / allow
        out['uEnd'][:, 0, c] = vm(np.linalg.norm(m1, axis=1)); out['uEnd'][:, 1, c] = vm(np.linalg.norm(m2, axis=1))
        x = np.minimum(leg, L / 2) / L
        ma = m1 + (m2 - m1) * x[:, None]; mb = m1 + (m2 - m1) * (1 - x)[:, None]
        out['uTip'][:, c] = vm(np.maximum(np.linalg.norm(ma, axis=1), np.linalg.norm(mb, axis=1)))
        # with the thin-wall transverse shear peak 2V/A added to tau at the node (bfeSolveStatic form, for information)
        V = np.maximum(np.hypot(EF[:, 1], EF[:, 2]), np.hypot(EF[:, 7], EF[:, 8]))
        Mn = np.maximum(np.linalg.norm(m1, axis=1), np.linalg.norm(m2, axis=1))
        out['uShear'][:, c] = np.sqrt((sa + Mn * (D / 2) / I) ** 2 + 3 * (tq + 2 * V / A) ** 2) / allow
        out['N'][:, c] = EF[:, 6]
        out['sig'][:, :, c] = np.c_[EF[:, 6] / A, Mn * (D / 2) / I, tq, vm(Mn) * allow]
    return out


def buckling_lengths(F):
    """Euler length = run between brace points: elements meeting collinear (3 deg) at a node with exactly two elements
    form one run (MRSolve bucklingLengths / member merge)."""
    nE = len(F.el); parent = list(range(nE))
    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]; i = parent[i]
        return i
    at = {}
    for i, e in enumerate(F.el):
        at.setdefault(e['a'], []).append(i); at.setdefault(e['b'], []).append(i)
    for nd, es in at.items():
        if len(es) == 2:
            u1 = F.X[F.el[es[0]]['b']] - F.X[F.el[es[0]]['a']]; u2 = F.X[F.el[es[1]]['b']] - F.X[F.el[es[1]]['a']]
            if abs(u1 @ u2) / np.linalg.norm(u1) / np.linalg.norm(u2) > math.cos(math.radians(3)):
                parent[find(es[0])] = find(es[1])
    roots = [find(i) for i in range(nE)]
    tot = {}
    for i, r in enumerate(roots):
        tot[r] = tot.get(r, 0) + F.el[i]['L']
    return np.array([tot[r] for r in roots])


# ---------------------------------------------------------------------------------------------------------------------
# MRSolve reference (e062)
def mrs_name(n):
    return n[:-2] if n.endswith('_L') else (n[:-2] + '_' if n.endswith('_R') else n)


def load_e062(path):
    import h5py
    f = h5py.File(path, 'r')
    def rd(o):
        if isinstance(o, h5py.Group):
            return {k: rd(o[k]) for k in o.keys()}
        cls = o.attrs.get('MATLAB_class', b'')
        if o.attrs.get('MATLAB_empty', 0):
            return None
        if o.dtype == h5py.ref_dtype:
            refs = o[()]; out = np.empty(refs.shape, dtype=object)
            for idx in np.ndindex(refs.shape):
                out[idx] = rd(f[refs[idx]])
            return out.T
        d = o[()]
        if cls == b'char':
            return ''.join(chr(c) for c in np.asarray(d).ravel(order='F'))
        if cls == b'table':
            return None
        return np.asarray(d).T
    ref = {}
    for v in (0, 1):
        r = {}
        for fld in ('F', 'T1', 'T2', 'Q'):
            r[fld] = rd(f[f['res'][fld][()][v, 0]])
        ref[v] = r
    return ref


# ---------------------------------------------------------------------------------------------------------------------
def plot(F, Ur, util, title_txt, path, scale, note):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import cm, colors
    from mpl_toolkits.mplot3d.art3d import Line3DCollection
    fig = plt.figure(figsize=(19.2, 10.8), dpi=100)
    norm = colors.Normalize(0, 1.0); cmap = matplotlib.colormaps['turbo']
    n = len(F.names); X = F.X; Xd = X + scale * Ur.reshape(n, 6)[:, :3]
    tubeEls = [i for i, e in enumerate(F.el) if e['cls'] not in ('engine',)]
    engEls = [i for i, e in enumerate(F.el) if e['cls'] == 'engine']
    views = [('Iso view (from front-right, above)', 24, 215), ('Side view (from the right, -Y), orthographic', 0, 270)]
    for k, (ttl, el, az) in enumerate(views):
        ax = fig.add_axes([0.0 + 0.5 * k, 0.09, 0.5, 0.75], projection='3d')
        segU = [[X[F.el[i]['a']], X[F.el[i]['b']]] for i in tubeEls]
        ax.add_collection3d(Line3DCollection(segU, colors=(0.75, 0.75, 0.75, 0.6), linewidths=0.8, linestyles='--'))
        segD = [[Xd[F.el[i]['a']], Xd[F.el[i]['b']]] for i in tubeEls]
        lw = [1.2 + 2.2 * F.el[i]['D'] / 31.75 for i in tubeEls]
        ax.add_collection3d(Line3DCollection(segD, colors=cmap(norm(np.clip(util[tubeEls], 0, 1))), linewidths=lw))
        segE = [[Xd[F.el[i]['a']], Xd[F.el[i]['b']]] for i in engEls]
        ax.add_collection3d(Line3DCollection(segE, colors=(0.3, 0.3, 0.3, 0.35), linewidths=0.6))
        w = np.argmax(np.where([e['cls'] not in ('engine', 'plate', 'mount') for e in F.el], util, -1))
        m = 0.5 * (Xd[F.el[w]['a']] + Xd[F.el[w]['b']])
        ax.text(m[0], m[1], m[2] - 60, f"  {F.el[w]['lab']}  U {util[w]:.3f}", color='k', fontsize=11, weight='bold')
        lo = np.minimum(X.min(0), Xd.min(0)) - 40; hi = np.maximum(X.max(0), Xd.max(0)) + 40
        ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2])
        ax.set_box_aspect(tuple(hi - lo), zoom=1.05 if k == 0 else 0.98); ax.view_init(elev=el, azim=az)
        if k == 1:
            ax.set_proj_type('ortho')
        ax.set_xlabel('X rearward (mm)'); ax.set_ylabel('Y left (mm)'); ax.set_zlabel('Z up (mm)')
        fig.text(0.25 + 0.5 * k, 0.835, ttl, ha='center', fontsize=14, weight='bold')
        if k == 1:
            ax.set_yticks([]); ax.set_ylabel('')
    cax = fig.add_axes([0.25, 0.05, 0.5, 0.018])
    cb = fig.colorbar(cm.ScalarMappable(norm=norm, cmap=cmap), cax=cax, orientation='horizontal')
    cb.set_label('Static utilization U = sigma_VM / (305 MPa / SF), SF 1.5 recurring / 1.15 rare; gusset-tip basis as MRSolve U_STATIC (envelope of 14 cases)', fontsize=11)
    fig.suptitle(title_txt, fontsize=17, weight='bold', y=0.975)
    fig.text(0.5, 0.9, note, ha='center', va='center', fontsize=12, linespacing=1.5)
    fig.savefig(path, dpi=100); plt.close(fig)


# ---------------------------------------------------------------------------------------------------------------------
import json as _j, os as _o
MOVES = _j.load(open(_o.environ['FE_MOVES'])) if _o.environ.get('FE_MOVES') else []   # [[old xyz], [new xyz]] reference-node moves r6.3e -> this skeleton
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--skeleton', default='/mnt/user-data/uploads/MR003_CAD/MR003_frame_r6p3e_skeleton.csv')
    ap.add_argument('--e062', default='/mnt/user-data/uploads/FSAE_SimSuite/runs/_dev/mhb/final/e062_r63e_final.mat')
    ap.add_argument('--out', default='/mnt/user-data/outputs/MR003_closeout')
    ap.add_argument('--dz-bulkhead', type=float, default=0.0, help='FRM_008: r6.3g bulkhead drop; MRSolve reference nodes at BB/BT are moved by -dz for the name/position map')
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)
    res = dict()
    # 1 validation
    res['validation'] = validate()
    # 2 model
    F, info = build_frame(a.skeleton)
    Fn = engine_out(F)
    ref = load_e062(a.e062); R = ref[1]                      # res(2) = r6.3e FINAL
    mF = R['F']; mnames = [str(x) for x in mF['names'].ravel()]; mX = np.asarray(mF['X'], float)
    mlab = [str(x) for x in mF['lab'].ravel()]
    mX = np.asarray(mX, float).copy()
    for _o0, _n0 in MOVES:
        _m = np.linalg.norm(mX - np.array(_o0), axis=1) < 0.5
        mX[_m] = np.array(_n0)

    # topology / geometry match against the MRSolve model
    myN = {mrs_name(n): F.X[i] for i, n in enumerate(F.names)}
    geo = {}
    for i, n in enumerate(mnames):
        if n in myN:
            geo[n] = float(np.linalg.norm(myN[n] - mX[i]))
        else:   # generated hoop nodes: nearest of mine
            geo[n + ' (generated)'] = float(np.min(np.linalg.norm(F.X - mX[i], axis=1)))
    mE = {frozenset((mnames[int(x[0]) - 1], mnames[int(x[1]) - 1])) for x in np.asarray(mF['E']).reshape(-1, 2)} if np.asarray(mF['E']).shape[1] == 2 else None
    mEl = np.asarray(mF['E']).astype(int) - 1
    mEset = {}
    for k in range(mEl.shape[0]):
        pa, pb = mX[mEl[k, 0]], mX[mEl[k, 1]]
        mEset[k] = (pa, pb, float(np.asarray(mF['D']).ravel()[k]), float(np.asarray(mF['t']).ravel()[k]))
    matched, unmatched = 0, []
    def near(p):
        return int(np.argmin(np.linalg.norm(F.X - p, axis=1)))
    mine = {frozenset((e['a'], e['b'])): e for e in F.el}
    for k, (pa, pb, D, t) in mEset.items():
        key = frozenset((near(pa), near(pb)))
        e = mine.get(key)
        if e is not None and abs(e['D'] - D) < 0.01 and abs(e['t'] - t) < 0.01:
            matched += 1
        else:
            unmatched.append(mlab[k])
    res['model'] = dict(n_nodes=info['n_nodes'], n_el=info['n_el'], n_el_mrs=len(mlab), matched=matched,
                        unmatched=unmatched, skipped_tabface=info['skipped_tabface'], hoops=info['hoops'],
                        max_node_dev_mm=max(geo.values()), node_dev=geo)
    # 3 torsion
    tor = {}
    for tag, mat, timo in (('MRS_EB', MAT_MRS_T, False), ('TASK_EB', MAT_TASK, False), ('TASK_TIMO', MAT_TASK, True)):
        tor[tag] = dict(inn=torsion(F, mat, timo), out=torsion(Fn, mat, timo))
    # sensitivity variants (engine in / out where meaningful), MRSolve BCs, MRSolve material unless noted
    def scaled_engine(FF, fac):
        G = FF.copy_without(lambda e: False)
        for e in G.el:
            if e['cls'] == 'engine':
                e['Efac'] = fac
        return G
    def brace_pinned(FF):
        G = FF.copy_without(lambda e: False)
        for e in G.el:
            if e['lab'] in ('MB_L-CT_L', 'MB_R-CT_R'):
                e['rel'] = [(0, 'ball', None), (1, 'ball', None)]
        return G
    def bosses_welded(FF):
        G = FF.copy_without(lambda e: False)
        for e in G.el:
            if e['lab'] != 'RS_L-RS_R':
                e['rel'] = []
        return G
    sens = []
    for tag, FFi, FFo, mat, timo in (
            ('baseline (MRSolve BCs, E 200 / G 76.9, Euler-Bernoulli)', F, Fn, MAT_MRS_T, False),
            ('E 205 / G 80 GPa (4130 datasheet)', F, Fn, MAT_TASK, False),
            ('E 205 / G 80 + Timoshenko shear (Cowper kappa)', F, Fn, MAT_TASK, True),
            ('engine stand-in 10x softer (E_eng / 10)', scaled_engine(F, 0.1), Fn, MAT_MRS_T, False),
            ('engine stand-in 10x stiffer', scaled_engine(F, 10.0), Fn, MAT_MRS_T, False),
            ('front engine bosses welded (no pin releases)', bosses_welded(F), Fn, MAT_MRS_T, False),
            ('removable main-hoop braces: MB-CT ball-jointed both ends', brace_pinned(F), brace_pinned(Fn), MAT_MRS_T, False)):
        ti = torsion(FFi, mat, timo); to = torsion(FFo, mat, timo)
        sens.append(dict(variant=tag, K_in=ti['K'], K_out=to['K']))
    res['torsion_sensitivity'] = sens
    # cross-check displacement field vs MRSolve T1.u (same node set, mapped by name)
    T1u = np.asarray(R['T1']['u']).ravel(); T2u = np.asarray(R['T2']['u']).ravel()
    def udiff(myu, mu, FF):
        dm = []
        for i, n in enumerate(mnames):
            j = FF.id.get(n + '_L' if False else None)
        mm = {}
        for i, n in enumerate(F.names):
            mm[mrs_name(n)] = i
        num, den = 0.0, 0.0
        for i, n in enumerate(mnames):
            if n in mm:
                j = mm[n]; num = max(num, np.max(np.abs(myu[6 * j:6 * j + 3] - mu[6 * i:6 * i + 3]))); den = max(den, np.max(np.abs(mu[6 * i:6 * i + 3])))
        return num, den
    dIn = udiff(tor['MRS_EB']['inn']['u'], T1u, F); dOut = udiff(tor['MRS_EB']['out']['u'], T2u, Fn)
    res['torsion'] = {k: dict(K_in=v['inn']['K'], K_out=v['out']['K'], Kpair_in=v['inn']['Kpair'], Kpair_out=v['out']['Kpair'],
                              react_in=v['inn']['reactionMax'], react_out=v['out']['reactionMax'],
                              zero_in=v['inn']['zeroModes'], zero_out=v['out']['zeroModes'],
                              split_in=v['inn']['split'], split_out=v['out']['split'],
                              energy_in=v['inn']['energyCheck'], theta_in=v['inn']['theta_deg'], theta_out=v['out']['theta_deg'],
                              Fz_front=v['inn']['Fz_front'], Fz_rear=v['inn']['Fz_rear'])
                      for k, v in tor.items()}
    res['torsion_mrs'] = dict(K_in=float(np.asarray(R['T1']['K']).ravel()[0]), K_out=float(np.asarray(R['T2']['K']).ravel()[0]),
                              Kpair_in=float(np.asarray(R['T1']['Kpair']).ravel()[0]), Kpair_out=float(np.asarray(R['T2']['Kpair']).ravel()[0]),
                              split_in=np.asarray(R['T1']['split']).ravel().tolist(), split_out=np.asarray(R['T2']['split']).ravel().tolist(),
                              zero_in=float(np.asarray(R['T1']['zeroModes']).ravel()[0]))
    res['torsion_udiff'] = dict(in_max_abs=dIn[0], in_max_u=dIn[1], out_max_abs=dOut[0], out_max_u=dOut[1])
    # strain-energy shares (engine in, MRSolve material)
    Ue = tor['MRS_EB']['inn']['Ue'].sum(1); o = np.argsort(-Ue)
    res['torsion_energy_top'] = [(F.el[i]['lab'], F.el[i]['cls'], float(Ue[i] / Ue.sum())) for i in o[:12]]
    UeN = tor['MRS_EB']['out']['Ue'].sum(1); o = np.argsort(-UeN)
    res['torsion_energy_top_out'] = [(Fn.el[i]['lab'], Fn.el[i]['cls'], float(UeN[i] / UeN.sum())) for i in o[:12]]
    # 4 statics: strength model = engine-in frame + engine CG node tied to EA..ED (60 x 6, massless) [S mhbStrength]
    Q = R['Q']; qX = np.asarray(Q['X'], float); qnames = mnames + ['ENG_CG']
    qX = np.asarray(qX, float).copy()
    for _o0, _n0 in MOVES:
        _m = np.linalg.norm(qX - np.array(_o0), axis=1) < 0.5
        qX[_m] = np.array(_n0)

    pts = info['pts']; cg = pts['ENG_COM']['x']
    assert np.linalg.norm(cg - qX[-1]) < 1e-3
    Fs = Frame(F.names + ['ENG_CG'], np.vstack([F.X, cg])); Fs.el = [dict(e) for e in F.el]
    for b in ('EA', 'EB', 'EC', 'ED'):
        Fs.add('ENG_CG', b, f'ENGINE-{b}', 'engine', 'ENGCG', *SEC['ENGCG'])
    # loads and lumped masses from MRSolve (frameLoadCasesFE + tube masses), mapped by node name [S e062 Q.LC / Q.nodeMass]
    mapq = np.array([int(np.argmin(np.linalg.norm(Fs.X - qX[i], axis=1))) for i in range(len(qnames))])   # by position
    assert max(np.min(np.linalg.norm(Fs.X - qX[i], axis=1)) for i in range(len(qnames))) < 0.5 and len(set(mapq)) == len(mapq)
    LC = Q['LC']; cases = [str(x) for x in LC['name'].ravel()]; kinds = [str(x) for x in LC['kind'].ravel()]
    nN = len(Fs.names)
    LCF = []
    for c in range(len(cases)):
        Fc = np.asarray(LC['F'].ravel()[c], float).copy()
        if _o.environ.get('FE_DLOADS'):          # RR5 / r1d pickup-load deltas (newloads.py), raw, at the e062 host nodes
            _dl = _j.load(open(_o.environ['FE_DLOADS']))[cases[c]]
            for _n, _v in _dl.items(): Fc[mnames.index(_n)] += np.array(_v)
        G = np.zeros((nN, 6)); G[mapq] = Fc; LCF.append(G)
    mass = np.zeros(nN); mass[mapq] = np.asarray(Q['nodeMass'], float).ravel()
    st = {}
    st['MRS'] = statics(Fs, MAT_MRS_S, LCF, mass, kinds)
    st['TASK'] = statics(Fs, MAT_TASK, LCF, mass, kinds)
    # phantom mass check: MRSolve adds the 15 ENG stand-in members' tube mass (rho A L, 80 x 6 tubes) to the boss nodes
    mass2 = mass.copy()
    for e in Fs.el:
        if e['cls'] == 'engine' and e['tube'] == 'ENG':
            A_, _, _ = tube(e['D'], e['t']); me = RHO * A_ * np.linalg.norm(Fs.X[e['b']] - Fs.X[e['a']])
            mass2[e['a']] -= me / 2; mass2[e['b']] -= me / 2
    st['MRS_noPhantom'] = statics(Fs, MAT_MRS_S, LCF, mass2, kinds)
    res['phantom_mass_kg'] = float(mass.sum() - mass2.sum()); res['mass_total_kg'] = float(mass.sum())
    # MRSolve values
    qlab = [str(x) for x in Q['lab'].ravel()]; qEl = np.asarray(Q['E']).astype(int) - 1
    uTipM = np.asarray(Q['utilTip'], float)          # (140, 14) after transpose
    if uTipM.shape[0] != len(qlab):
        uTipM = uTipM.T
    uEndM = np.asarray(Q['utilEnd'], float)
    if uEndM.shape[0] != len(qlab):
        uEndM = np.transpose(uEndM, (2, 1, 0))
    EFm = np.asarray(Q['R']['elForce'], float)
    if EFm.shape[0] != len(qlab):
        EFm = np.transpose(EFm, (2, 1, 0))
    butilM = np.asarray(Q['butil'], float)
    if butilM.shape[0] != len(qlab):
        butilM = butilM.T
    # element map: mine -> MRSolve by end coordinates
    emap = {}
    for k in range(len(qlab)):
        ka = frozenset((int(mapq[qEl[k, 0]]), int(mapq[qEl[k, 1]])))
        emap[ka] = k
    mine2m = np.full(len(Fs.el), -1)
    flip = np.zeros(len(Fs.el), bool)
    for i, e in enumerate(Fs.el):
        k = emap.get(frozenset((e['a'], e['b'])), -1); mine2m[i] = k
        if k >= 0:
            flip[i] = mapq[qEl[k, 0]] != e['a']
    # buckling (Euler, K 0.8, SF 2 on the unfactored compression) [S mhbStrength]
    Lb = buckling_lengths(Fs)
    def butil(stt, mat):
        I = np.array([e['I'] for e in Fs.el]); Pcr = math.pi ** 2 * mat['E'] * I / (0.8 * Lb) ** 2
        return np.max(np.maximum(-stt['N'], 0), axis=1) * 2.0 / Pcr
    isTube = np.array([e['tube'] not in ('LNK', 'LNKB', 'ENG', 'ENGCG') and e['cls'] not in ('engine', 'plate') for e in Fs.el])
    tables = {}
    for tag, stt, mat in (('MRS', st['MRS'], MAT_MRS_S), ('TASK', st['TASK'], MAT_TASK), ('MRS_noPhantom', st['MRS_noPhantom'], MAT_MRS_S)):
        uG = stt['uTip'].max(1); ic = stt['uTip'].argmax(1); uE = stt['uEnd'].max(2).max(1); bu = butil(stt, mat)
        rows = []
        for i, e in enumerate(Fs.el):
            k = mine2m[i]
            rows.append(dict(member=e['lab'], cls=e['cls'], tube=e['tube'], D=e['D'], t=e['t'], L=e['L'], Lb=float(Lb[i]),
                             U_tip=float(uG[i]), case=cases[ic[i]], U_node=float(uE[i]), U_node_shear=float(stt['uShear'][i].max()),
                             U_buck=float(bu[i]),
                             U_mrs=(float(uTipM[k].max()) if k >= 0 else None), U_skel=e['U'], Ub_skel=e['Ub'],
                             Ub_mrs=(float(butilM[k].max()) if k >= 0 else None),
                             U_node_mrs=(float(uEndM[k].max()) if k >= 0 else None), isTube=bool(isTube[i])))
        tables[tag] = rows
    # end-force agreement with MRSolve (all 14 cases, tube members): max |dU|
    dU = [abs(r['U_tip'] - r['U_mrs']) for r in tables['MRS'] if r['U_mrs'] is not None and r['isTube']]
    res['static_agreement'] = dict(max_abs_dU_tip=float(max(dU)), mean_abs_dU_tip=float(np.mean(dU)), n=len(dU),
                                   resid_max=float(st['MRS']['resid'].max()))
    # end-force comparison for F1_R-FL1_R in the governing case
    iw = [i for i, e in enumerate(Fs.el) if e['lab'] == 'F1_R-FL1_R'][0]; kw = mine2m[iw]
    cg_ = int(st['MRS']['uTip'][iw].argmax())
    mineEF = st['MRS']['EF'][iw, :, cg_]; mEF = EFm[kw, :, cg_]
    if flip[iw]:
        mEF = np.r_[mEF[6:], mEF[:6]] * -1
    sg = st['MRS']['sig'][iw, :, cg_]
    res['F1R_FL1R'] = dict(case=cases[cg_], kind=kinds[cg_], allow=float(st['MRS']['allow'][cg_]),
                           U_tip=float(st['MRS']['uTip'][iw, cg_]), U_tip_task=float(st['TASK']['uTip'][iw, cg_]),
                           U_tip_noPhantom=float(st['MRS_noPhantom']['uTip'][iw].max()),
                           U_end=st['MRS']['uEnd'][iw, :, cg_].tolist(), U_mrs=float(uTipM[kw, cg_]),
                           U_end_mrs=uEndM[kw, :, cg_].tolist(), N=float(mineEF[6]), N_mrs=float(mEF[6]),
                           sigma_ax=float(sg[0]), sigma_b_node=float(sg[1]), tau_t=float(sg[2]), sigma_vm_node=float(sg[3]),
                           M_a=float(np.hypot(mineEF[4], mineEF[5])), M_b=float(np.hypot(mineEF[10], mineEF[11])),
                           M_a_mrs=float(np.hypot(mEF[4], mEF[5])), M_b_mrs=float(np.hypot(mEF[10], mEF[11])),
                           T=float(mineEF[9]), L=Fs.el[iw]['L'], Lb=float(Lb[iw]),
                           U_shear_node=float(st['MRS']['uShear'][iw, cg_]))
    res['cases'] = cases; res['kinds'] = kinds
    res['governing_case_by_member_count'] = {}
    for r in tables['MRS']:
        if r['isTube']:
            res['governing_case_by_member_count'][r['case']] = res['governing_case_by_member_count'].get(r['case'], 0) + 1
    def top(tag, n=8):
        rr = sorted([r for r in tables[tag] if r['isTube']], key=lambda r: -r['U_tip'])
        return rr[:n]
    res['top_MRS'] = top('MRS'); res['top_TASK'] = top('TASK'); res['top_noPhantom'] = top('MRS_noPhantom')
    res['links_top'] = sorted([r for r in tables['MRS'] if not r['isTube'] and r['cls'] != 'engine'], key=lambda r: -r['U_tip'])[:6]
    res['buck_top'] = sorted([r for r in tables['MRS'] if r['isTube']], key=lambda r: -r['U_buck'])[:5]
    res['n_over_at_180'] = sorted([(r['member'], r['U_tip'] * 305 / 180) for r in tables['MRS'] if r['isTube'] and r['U_tip'] * 305 / 180 > 1], key=lambda z: -z[1])
    res['n_fail_tip'] = sum(1 for r in tables['MRS'] if r['isTube'] and r['U_tip'] > 1)
    res['n_hot_node'] = sum(1 for r in tables['MRS'] if r['isTube'] and r['U_node'] > 1)
    # write member CSV
    with open(os.path.join(a.out, 'MR003A_FRM_007_members.csv'), 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['member', 'cls', 'tube', 'OD_mm', 'wall_mm', 'L_mm', 'Lb_mm', 'U_tip_this_FE_[C]', 'governing_case', 'U_node_this_FE_[C]',
                    'U_node_with_2V/A_shear_[C]', 'U_buckling_this_FE_[C]', 'U_STATIC_MRSolve_e062_[S]', 'U_STATIC_skeleton_col10_[S]',
                    'U_BUCKLING_MRSolve_[S]', 'U_tip_E205_G80_[C]', 'U_tip_no_phantom_engine_mass_[C]'])
        for r, r2, r3 in zip(tables['MRS'], tables['TASK'], tables['MRS_noPhantom']):
            if r['cls'] == 'engine':
                continue
            w.writerow([r['member'], r['cls'], r['tube'], f"{r['D']:.2f}", f"{r['t']:.4f}", f"{r['L']:.1f}", f"{r['Lb']:.1f}",
                        f"{r['U_tip']:.4f}", r['case'], f"{r['U_node']:.4f}", f"{r['U_node_shear']:.4f}", f"{r['U_buck']:.4f}",
                        '' if r['U_mrs'] is None else f"{r['U_mrs']:.4f}", '' if r['U_skel'] is None else f"{r['U_skel']:.4f}",
                        '' if r['Ub_mrs'] is None else f"{r['Ub_mrs']:.4f}", f"{r2['U_tip']:.4f}", f"{r3['U_tip']:.4f}"])
    # figure: deformed shape of the case governing F1_R-FL1_R, colour = U_tip envelope
    util = np.array([r['U_tip'] for r in tables['MRS']])
    Ur = st['MRS']['U'][cg_]; umax = np.max(np.linalg.norm(Ur.reshape(-1, 6)[:, :3] - Ur.reshape(-1, 6)[Fs.id['BB_L'], :3], axis=1))
    scale = 60.0 / max(umax, 1e-9)
    Kin = res['torsion']['MRS_EB']['K_in']; Kout = res['torsion']['MRS_EB']['K_out']
    note = (f"Deformed shape: '{cases[cg_]}' (the case governing F1_R-FL1_R), displacements x{scale:.0f} (max {umax:.2f} mm relative to BB_L); grey dashed = undeformed; thin dark lines = engine stand-in.\n"
            f"Torsion (MRSolve BCs, E 200 GPa): K {Kin:.1f} N m/deg engine in, {Kout:.1f} engine out (MRSolve e062: 925.3 / 839.6).  "
            f"Worst member F1_R-FL1_R U {util[[i for i, e in enumerate(Fs.el) if e['lab'] == 'F1_R-FL1_R'][0]]:.3f} (MRSolve 0.959).")
    plot(Fs, Ur, util, 'MR003 r6.3e frame - independent beam FE (MR003A_FRM_007): utilization envelope on the deformed frame',
         os.path.join(a.out, 'MR003A_FRM_007_deformed_utilization.png'), scale, note)
    res['plot_scale'] = scale; res['plot_umax_mm'] = float(umax)
    with open(os.path.join(a.out, 'MR003A_FRM_007_results.json'), 'w') as fh:
        json.dump(res, fh, indent=1, default=lambda o: o.tolist() if isinstance(o, np.ndarray) else str(o))
    # console summary
    print('validation:'); [print(f"  {r['case']}: defl err {r['err_defl']:+.2e}, twist/react err {r['err_twist']:+.2e}, axial err {r['err_axial']:+.2e}") for r in res['validation']]
    print('model:', {k: v for k, v in res['model'].items() if k != 'node_dev'})
    print('torsion:', json.dumps({k: {kk: vv for kk, vv in v.items() if kk.startswith('K')} for k, v in res['torsion'].items()}, indent=0))
    print('torsion MRS:', res['torsion_mrs']); print('udiff', res['torsion_udiff'])
    print('static agreement', res['static_agreement']); print('F1R-FL1R', res['F1R_FL1R'])
    for r in res['top_MRS']:
        print(f"  {r['member']:14s} U_tip {r['U_tip']:.4f} (MRS {r['U_mrs']:.4f}) node {r['U_node']:.3f} {r['case'][:50]}")
    [print('  sens', r) for r in res['torsion_sensitivity']]
    print('over at 180:', len(res['n_over_at_180']), res['n_over_at_180'][:12])
    print('hot node ends', res['n_hot_node'], 'fail tip', res['n_fail_tip'], 'gov count', res['governing_case_by_member_count'])
    print('energy top', res['torsion_energy_top'][:8]); print('energy top out', res['torsion_energy_top_out'][:8])
    print('phantom', res['phantom_mass_kg'], 'total', res['mass_total_kg'])
    for r in res['top_noPhantom'][:6]:
        print(f"  noPh {r['member']:14s} U_tip {r['U_tip']:.4f}")
    for r in res['buck_top']:
        print(f"  buck {r['member']:14s} {r['U_buck']:.4f} MRS {r['Ub_mrs']}")


if __name__ == '__main__':
    main()

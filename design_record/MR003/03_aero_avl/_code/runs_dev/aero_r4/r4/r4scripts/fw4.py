"""MR003 front wing r4 3-D model (21 Nov 2026). Same method as rev B / r3 (revb.py): nonlinear strip VLM on 2-D viscous free-air
polars (decambering), Trefftz induced drag, free-air solve x a ground law E(h/c) from a linear flat-plate VLM on the same geometry
(mapgenB.E_flat_sealed / r3_rows.py method, GL with HPK 0.10, K_RED 0.3, R_PK 0.75).
r4 additions: spanwise segments with their own chord / LE / height (centre main-only section at the r3 position, lowered
outboard section), per-strip chord in the strip equations, step fences, tip endplates + footplates.
Car frame X rearward, Z up, m. Z here = CAD / map frame (front ride 35 reference); true static = Z + raise(X), raise = 10 - 10 X/1.55 mm."""
import sys, json, numpy as np
sys.path.insert(0, '/home/claude/aero2/tc'); sys.path.insert(0, '/home/claude/aero_cad_r1')
import revb as RB, nlvlm as N, package as PK, mapgen as MG, vlm, familyB as FB
from ep_study import ep_panels, foot_panels
HCS = [0.08, 0.10, 0.112, 0.13, 0.15, 0.171, 0.2, 0.24, 0.27, 0.3, 0.35, 0.4, 0.5, 0.6, 0.8, 1.0, 1.5, 2.0]
TH_F = (-2.6, -1.3, 0.0, 1.3, 2.6)
NC, NZ = 10, 16

class Pol:
    """2-D polar entry at car scale: rot, Clc (downforce per span per q, m), Cdc (m), My (m2, about the main LE)."""
    def __init__(self, e):
        p = e['pol']; self.rot = np.array([q['rot'] for q in p]); self.Clc = np.array([q['Clc'] for q in p])
        self.Cdc = np.array([q['Cdc'] for q in p]); self.My = np.array([q['My'] for q in p]); self.cx = e['cx']; self.dz = e['dz']
    def _c(self, r): return np.clip(r, self.rot[0], self.rot[-1])
    def clc(self, r): return np.interp(self._c(r), self.rot, self.Clc)
    def cdc(self, r): return np.interp(self._c(r), self.rot, self.Cdc)
    def xcp(self, r): return np.interp(self._c(r), self.rot, self.My) / np.maximum(self.clc(r), 1e-6)
    def margin(self, r): return self.rot[int(np.argmax(self.Clc))] - r

def scale(e, k):
    o = json.loads(json.dumps(e)); o['cx'] *= k; o['dz'] *= k; o['ct'] = o.get('ct', 0) * k
    for q in o['pol']: q['Clc'] *= k; q['Cdc'] *= k; q['My'] *= k * k
    return o

def seg_lattice(xle, cx, z, y0, y1, ns, inc=0.0):
    t = np.tan(np.radians(inc))
    return vlm.lattice_surface(xle, (lambda x: z + (x - xle - 0.25 * cx) * t), y0, y1, cx, NC, ns, spacing='cos')

class Wing:
    """G: dict(segs=[dict(name, pol (Pol), xle, low (Z of the section low point), y0, y1, ns)], fences=[dict(y, x0, x1, zlo, zhi)],
    ep=dict(y, x0, x1, zlo, zhi), foot=dict(x0, x1, w, z) or None). Mirror-symmetric (left half given, y > 0)."""
    def __init__(self, G):
        self.G = G; self.segs = G['segs']
    def panels(self, mode, h=None):
        """mode 'free': section mean planes at their relative heights + 5 m; mode 'flat': flat plates at 3 deg, low point of the
        reference (first outboard) segment at h, others at their relative heights."""
        ref = self.G['ref']; s0 = self.segs[ref]
        if mode == 'free': off = 5.0 - (s0['low'] + 0.5 * s0['pol'].dz)
        else: off = h - s0['low']
        P, strip, nstr = [], [], 0
        for s in self.segs:
            for sg in (1, -1):
                ya, yb = (s['y0'], s['y1']) if sg > 0 else (-s['y1'], -s['y0'])
                if mode == 'free': Pp = seg_lattice(s['xle'], s['pol'].cx, s['low'] + 0.5 * s['pol'].dz + off, ya, yb, s['ns'])
                else: Pp = seg_lattice(s['xle'], s['pol'].cx, s['low'] + off + 0.25 * s['pol'].cx * np.tan(np.radians(3.0)), ya, yb, s['ns'])   # flat geometry, 3 deg by normal rotation (E_flat_sealed)
                P.append(Pp); strip.extend(list(np.repeat(np.arange(nstr, nstr + s['ns']), NC))); nstr += s['ns']
        zc = lambda s: (s['low'] + 0.5 * s['pol'].dz + off) if mode == 'free' else (s['low'] + off + 0.25 * s['pol'].cx * np.tan(np.radians(3.0)))
        for f in self.G['fences'] + [self.G['ep']]:
            sref = self.segs[f.get('seg', ref)]
            for sg in (1, -1):
                Pe = ep_panels(f['x0'], f['x1'], sg * f['y'], f['zlo'] + off, zc(sref), f['zhi'] + off, sg, nc=14, nz=18)
                P.append(Pe); strip.extend([-1] * len(Pe))
        ft = self.G.get('foot')
        if ft:
            for sg in (1, -1):
                Pf = foot_panels(ft['x0'], ft['x1'], sg * self.G['ep']['y'], ft['z'] + off, ft['w'], sg); P.append(Pf); strip.extend([-1] * len(Pf))
        return np.vstack(P), np.array(strip), nstr
    def setup(self):
        P, strip, nstr = self.panels('free'); L = RB.Lattice(P, strip, nstr, False)
        # per-strip polar / chord / LE
        self.pidx = np.zeros(nstr, int); j = 0
        for sg in (1, -1):
            pass
        k = 0; idx = []
        for si, s in enumerate(self.segs):
            idx += [si] * (2 * s['ns'])
        self.pidx = np.array(idx); self.cxs = np.array([self.segs[i]['pol'].cx for i in self.pidx]); self.xles = np.array([self.segs[i]['xle'] for i in self.pidx])
        self.L = L; self.a2 = N.a2d_flat(0.5, 5.0, False); return self
    def ev(self, fn, rot):
        out = np.zeros(len(rot))
        for si, s in enumerate(self.segs):
            m = self.pidx == si
            if m.any(): out[m] = getattr(s['pol'], fn)(rot[m])
        return out
    def solve(self, theta, tol=1e-4):
        L = self.L; strip = L.strip; m = strip >= 0; ns = L.nstrip; cxs = self.cxs; a2 = self.a2
        def state(delta):
            dinc = np.zeros(len(L.P)); dinc[m] = delta[strip[m]]
            F, G = L.solve(-dinc); Fz = -F[:, 2]
            cl = np.array([Fz[s].sum() / (L.width[j] * cxs[j]) for j, s in enumerate(L.S)])
            ai = delta - cl / a2; rot = np.degrees(-ai) + theta
            return self.ev('clc', rot) / cxs - cl, (cl, ai, F, G, rot)
        delta = np.full(ns, np.radians(5.0)); best = (1e9, None)
        for rl, iters in ((0.25, 300), (0.08, 200)):
            for it in range(iters):
                err, st = state(delta); e = np.abs(err).max()
                if e < best[0]: best = (e, delta.copy())
                if e < tol: break
                delta = delta + rl * err / a2
            if best[0] < tol: break
            delta = best[1].copy()
        if best[0] >= tol:
            import scipy.optimize as so
            sol = so.root(lambda d: state(d)[0], best[1], method='hybr', tol=1e-7, options=dict(maxfev=3000))
            e = np.abs(state(sol.x)[0]).max()
            if e < best[0]: best = (e, sol.x)
        err, (cl, ai, F, G, rot) = state(best[1]); Fz = -F[:, 2]; w = L.width
        clc = self.ev('clc', rot); xcp_car = self.xles + self.ev('xcp', rot)
        return dict(theta=float(theta), ClA=float(Fz.sum()), CdA_p=float(np.sum(self.ev('cdc', rot) * w)), CdA_i=float(F[:, 0].sum()),
                    CdA_i_trefftz=float(vlm.trefftz_drag(L.P, G, False)), xcp_car=float(np.sum(xcp_car * clc * w) / np.sum(clc * w)),
                    margin_min=float(self.ev('margin', rot).min()), margin_out=float(self.ev('margin', rot)[self.pidx == self.G['ref']].min()),
                    err=float(best[0]), ok=bool(best[0] < 2e-3), ClA_wing=float(Fz[m].sum()), ClA_ep=float(Fz[~m].sum()),
                    seg_ClA=[float(np.sum(clc[self.pidx == i] * w[self.pidx == i])) for i in range(len(self.segs))], rot=rot.tolist(), y=L.y.tolist())
    def glaw(self):
        def Lf(h, ground=True):
            P, strip, _ = self.panels('flat', h); d = np.zeros(len(P)); d[strip >= 0] = np.radians(3.0)
            return -vlm.solve(P, ground, dinc=-d)['Fz']
        cx = self.segs[self.G['ref']]['pol'].cx; L0 = Lf(20 * cx)
        return [float(Lf(hc * cx) / L0) for hc in HCS]
    def rows(self, thetas=TH_F):
        return [self.solve(t) for t in thetas]

def fwd_dict(W, rows, Ev, note=''):
    s = W.segs[W.G['ref']]; xle = s['xle']
    for r in rows: r['xcp'] = r['xcp_car'] - xle
    return dict(rows=[{k: v for k, v in r.items() if k not in ('rot', 'y')} for r in rows], cx=s['pol'].cx, dz=s['pol'].dz, xle=xle, xlow=W.G['xlow'], glaw=dict(hcs=HCS, Ev=Ev), note=note)

def static(d, h_mm, theta=0.0):
    f = FB.FWd(d); return f.at(theta, h_mm)

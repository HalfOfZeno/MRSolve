"""MR003 aero map r3 (21 Nov 2026): 3-D part rows for the r3 CAD (aero_cad r3.1), same method as rev B (revb.py nonlinear strip VLM on 2-D
viscous polars, Trefftz induced drag), with the r3 geometry:
  FW: flap on the CAD pivot (fw_pol_r3.json: L 20 / M 24 / H 32 deg, main fixed, main LE X fixed), flap cut |Y| < 223.5 (main-only polar) as rev B,
      endplates X -839..-344, Z 89..335 (1 mm below the wing low point to 246 above), + 30 mm footplate X -829..-344 at the endplate foot.
      Free air (z 5 m) x a flat-plate ground law solved on the same endplate + footplate geometry (rev B GroundLawB method).
  RW: rev B 2-D polars (pivot geometry agrees with them to ~1 mm), endplates X 1470.9..2048, Z 710..1090, span 1.384, in ground.
Endplate outline corner radii (R40 / R8 / R10) are not modelled (rectangles), as in the endplate study.
usage: python3 r3_rows.py FW L|M|H   or   python3 r3_rows.py RW M|H        -> r3_rows_<part>_<hole>.json"""
import sys, json, numpy as np
sys.path.insert(0, '/home/claude/aero2/tc'); sys.path.insert(0, '/home/claude/aero_cad_r1')
import revb as RB, nlvlm as N, package as PK, mapgen as MG, mapgenB as MB, vlm
import ep_study as E                                     # ep_panels, foot_panels (the r3 endplate study discretisation)
RB.PHASES = ((0.25, 300),)                                # as fw_scan_k.py (rev B FW rows), then the Powell polish
TH_F = (-2.6, -1.3, 0.0, 1.3, 2.6); TH_R = (-3.0, -1.5, 0.0, 1.5, 3.0)
KF = 1.25; B_F = 1.42; B_R = 1.384
HCS = [0.08, 0.10, 0.112, 0.13, 0.15, 0.171, 0.2, 0.24, 0.27, 0.3, 0.35, 0.4, 0.5, 0.6, 0.8, 1.0, 1.5, 2.0]
EP_F = dict(x0=-839.0, x1=-344.0, zlo=-0.001, zhi=0.245, foot_x0=-829.0, foot_w=0.030)    # z relative to the wing low point (Z 90 at hFW0 90)
EP_R = dict(x0=1470.9, x1=2048.0, z0=0.710, z1=1.090)

def rows_of(L, zp, cx, a2, thetas):
    out = []
    for th in thetas:
        r = RB.solve_nl(L, cx, zp.cl, a2, theta=th); rot, w = r['rot'], r['w']; clc = zp.clc(rot)
        out.append(dict(theta=float(th), ClA=r['L'], CdA_p=float(np.sum(zp.cdc(rot) * w)), CdA_i=r['Fx'], CdA_i_trefftz=float(r['Dtrefftz']),
                        xcp=float(np.sum(zp.xcp(rot) * clc * w) / max(np.sum(clc * w), 1e-9)), ai=float(np.mean(r['ai'])), rot_max=float(rot.max()),
                        margin_min=float(zp.margin(rot).min()), err=r['err'], it=int(r['it']), ok=r['ok'], ClA_wing=r['Fz_wing'], ClA_ep=r['Fz_ep']))
        print('  th %+.1f ClA %.4f CdA_p %.4f CdA_i %.4f xcp %.4f margin %+.1f err %.0e ok %d' % (th, r['L'], out[-1]['CdA_p'], out[-1]['CdA_i_trefftz'], out[-1]['xcp'], out[-1]['margin_min'], r['err'], r['ok']), flush=True)
    return out

def front(hole):
    fe = {int(e['ang'][1]): e for e in json.load(open('fw_pol_r3.json'))}; f1 = json.load(open('/home/claude/aero2/tc/fw_main_pol.json'))[0]
    ang = dict(L=20, M=24, H=32)[hole]; eM = MG.scale_entry(fe[24], KF); e2 = MG.scale_entry(fe[ang], KF); e1 = MG.scale_entry(f1, KF)
    cx, dz = e2['cx'], e2['dz']; zp = RB.ZonePolar([(MB.Y_CUT, PK.Polar(e1)), (1e9, PK.Polar(e2))], cx)
    xle = -0.346 - eM['cx']                               # main LE car X (m): fixed (hole M TE at -346), all holes
    dx0 = KF * (fe[ang]['xmin_rig'] - fe[24]['xmin_rig'])  # section x-min shift against hole M (0 if the main LE is the x-min)
    fx = lambda X: (X / 1000.0 - xle) - dx0
    zlow = 5.0 - 0.5 * dz                                 # lattice z of the wing low point (wing plane at z 5, as FWB)
    def parts(zc, zl, cxl):
        P, strip, nstr = RB.build(cxl, B_F, zc, None, ycut=MB.Y_CUT); ps, st = [P], [strip]
        for s in (1, -1):
            y = s * B_F / 2
            Pe = E.ep_panels(fx(EP_F['x0']), fx(EP_F['x1']), y, zl + EP_F['zlo'], zc, zl + EP_F['zhi'], s); ps.append(Pe); st.append(-np.ones(len(Pe), int))
            Pf = E.foot_panels(fx(EP_F['foot_x0']), fx(EP_F['x1']), y, zl + EP_F['zlo'], EP_F['foot_w'], s); ps.append(Pf); st.append(-np.ones(len(Pf), int))
        return np.vstack(ps), np.concatenate(st), nstr
    P, strip, nstr = parts(5.0, zlow, cx)
    L = RB.Lattice(P, strip, nstr, False); zp.bind(L.y); a2 = N.a2d_flat(cx, 5.0, False)
    print('FW %s (%d deg): cx %.4f dz %.4f xle %.4f dx0 %.4f, %d panels' % (hole, ang, cx, dz, xle, dx0, len(P)), flush=True)
    rows = rows_of(L, zp, cx, a2, TH_F)
    # ground law on the same endplate + footplate geometry (mapgenB.E_flat_sealed method: flat plate, 3 deg, linear VLM)
    def Lflat(h):
        zc = h + 0.25 * cx * np.tan(np.radians(3.0)); Pg, sg, _ = parts(zc, h, cx)
        d = np.zeros(len(Pg)); d[sg >= 0] = np.radians(3.0); return -vlm.solve(Pg, True, dinc=-d)['Fz']
    Lf = Lflat(20 * cx); Ev = [float(Lflat(hc * cx) / Lf) for hc in HCS]
    print('  ground law E:', ' '.join('%.3f' % e for e in Ev), flush=True)
    # lowest point (x from the section x-min) of the pivot geometry, car scale
    sys.path.insert(0, '/home/claude/aero2/r3map'); import fw_pol_r3 as FP
    les, ext, X = FP.geom(ang); al = np.vstack(X); xl = KF * float(al[np.argmin(al[:, 1]), 0] - ext['xmin'])
    xle_sec = xle + dx0
    return dict(rows=rows, cx=cx, dz=dz, xle=xle_sec, xlow=xle_sec + xl, glaw=dict(hcs=HCS, Ev=Ev), hole=hole, flap_deg=ang,
                ep=EP_F, note='r3 pivot geometry; endplates + footplate as aero_cad r3.1')

def rear(hole):
    ents = json.load(open('/home/claude/aero2/tc/rw_pol_c660.json'))[:2]; e0 = ents[0 if hole == 'M' else 1]
    k = (2.045 - 1.4909) / ents[0]['cx']; e = MG.scale_entry(e0, k); pol = PK.Polar(e); zc = 0.760 + 0.5 * e['dz']; cx = e['cx']
    zp = RB.ZonePolar([(1e9, pol)], cx); rx = lambda X: (X - 1490.9) / 1000.0
    P, strip, nstr = RB.build(cx, B_R, zc, None); ps, st = [P], [strip]
    for s in (1, -1):
        Pe = E.ep_panels(rx(EP_R['x0']), rx(EP_R['x1']), s * B_R / 2, EP_R['z0'], zc, EP_R['z1'], s); ps.append(Pe); st.append(-np.ones(len(Pe), int))
    P = np.vstack(ps); strip = np.concatenate(st)
    L = RB.Lattice(P, strip, nstr, True); zp.bind(L.y); a2 = N.a2d_flat(cx, zc, True)
    print('RW %s: cx %.4f dz %.4f zc %.4f k %.4f, %d panels' % (hole, cx, e['dz'], zc, k, len(P)), flush=True)
    return dict(rows=rows_of(L, zp, cx, a2, TH_R), cx=cx, dz=e['dz'], k=k, hole=hole, ep=EP_R, b=B_R, note='rev B 2-D polar; r3 endplates')

if __name__ == '__main__':
    part, hole = sys.argv[1], sys.argv[2]
    d = front(hole) if part == 'FW' else rear(hole)
    json.dump(d, open('r3_rows_%s_%s.json' % (part, hole), 'w'), indent=1, default=float); print('done', part, hole)

"""RR5 ear reactions from the per-case RR5 rocker loads (newloads.py statics), bearing span 44.1 mm [S RR5 issue], axial thrust
on ear 1 [A conservative]. Host utilization of ear 1 scaled from the r6.3f tabCheck basis (4477 N per ear, host 1.16 @305
with the 2.0 mm wrap doubler, t0 3.245; host U x t0 = 3.76 for the doubler cases -> wall-shear type, U ~ F / t0)."""
import csv, json, numpy as np
exec(open('newloads.py').read().split("out = {}; chk = []")[0])
kind = {r['case']: (r['kind'], float(r['factor'])) for r in L}
s_b = 44.1; res = []
for c in cases:
    for s, sg in (('L', 1), ('R', -1)):
        Fb, Fd = F[(c, 'RBCP_' + s)], F[(c, 'RDCP_' + s)]; P = Fb + Fd
        upo = unit(pe['RBCPR_' + s] - pe['RPRO_' + s]); upn = unit(pg['RBCPR_' + s] - pg['RPRO_' + s]); Pn = (P @ upo) * (upo[2] / upn[2]) * upn
        a = np.array([-0.83275, -0.27275 * sg, 0.4818]); ud = unit(pg['RBCDA_' + s] - pg['RDCP_' + s]); C = pg['RBCP_' + s]
        f = -(a @ np.cross(pg['RBCPR_' + s] - C, Pn)) / (a @ np.cross(pg['RBCDA_' + s] - C, ud))
        Ft = Pn + f * ud; M = np.cross(pg['RBCPR_' + s] - C, Pn) + np.cross(pg['RBCDA_' + s] - C, f * ud)
        Fa = (Ft @ a) * a; Fp = Ft - Fa; D = (2 / s_b) * np.cross(M, a)
        E1 = (Fp - D) / 2 + Fa; E2 = (Fp + D) / 2; fac = kind[c][1]
        res.append(dict(case=c, side=s, factor=fac, E1_raw=float(np.linalg.norm(E1)), E2_raw=float(np.linalg.norm(E2)), E1_des=float(np.linalg.norm(E1) * fac), E2_des=float(np.linalg.norm(E2) * fac),
                        offset_mm=float(np.linalg.norm(D) / max(1e-9, np.linalg.norm(Fp)) * s_b / 2)))
w = max(res, key=lambda r: r['E1_des']); w2 = max(res, key=lambda r: r['E2_des'])
U1 = 3.76 / 3.245 * w['E1_des'] / 4477.0
print('worst ear1', w['case'][:40], w['side'], round(w['E1_raw']), 'design', round(w['E1_des']), 'load-line offset', round(w['offset_mm'], 1), '| ear2', round(w2['E2_des']))
print('ear-1 host U (305, 2.0 doubler) =', round(U1, 2))
for t in (2.0, 2.5, 3.0):
    print(f' doubler {t} mm: t0 {1.245 + t:.3f} -> U {3.76 / (1.245 + t) * w["E1_des"] / 4477:.2f}')
for tw in (1.651, 2.108):
    for t in (2.0, 2.5):
        print(f' PB-PM 31.75 x {tw} + doubler {t}: t0 {tw + t:.3f} -> U {3.76 / (tw + t) * w["E1_des"] / 4477:.2f}')
json.dump(dict(worst=w, worst_ear2=w2, U1_2mm=U1, rows=res), open('ear1.json', 'w'), indent=1)

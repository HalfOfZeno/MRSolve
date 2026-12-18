"""RR5 + r1d pickup loads per case (raw), as deltas on the e062 nodal loads (force + arm moment about the host node).
RR5: pushrod force P_old = F_RBCP + F_RDCP (frame reactions of the old rocker); P_new along the RR5 pushrod with the same
vertical component [A: wheel-side equilibrium unchanged, RPRO moved 5.6 mm]; rocker statics about the RR5 pivot axis give
the damper force f; frame gets F_RBCP = P + f u_d at RBCP and -f u_d at RDCP. r1d: TRI |F| x 1.273 (65.3 mm arm, same
steering torque [S RULES_004]) along the new tie rod, old sign."""
import csv, json, numpy as np
U = '/mnt/user-data/uploads/'
pe = {r[1]: np.array([float(v) for v in r[3:6]]) for r in csv.reader(open(U + 'MR003_CAD/MR003_frame_r6p3e_skeleton.csv')) if r and r[0] == 'POINT'}
pg = {r[1]: np.array([float(v) for v in r[3:6]]) for r in csv.reader(open('MR003-FRM-FRAME-SKEL-r6.3g7.csv')) if r and r[0] == 'POINT'}
L = list(csv.DictReader(open(U + 'FSAE_SimSuite/runs/_dev/mhb/final/r6p3e_pickup_loads_by_case.csv')))
RR = list(csv.DictReader(l for l in open(U + 'FSAE_SimSuite/runs/_dev/rearact5/issue/MR003_rear_actuation_RR5_pickup_loads.csv') if not l.startswith('#')))
rr = {(r['case'], r['pickup']): float(r['F_raw']) for r in RR}
F = {(r['case'], r['pickup']): np.array([float(r['Fx']), float(r['Fy']), float(r['Fz'])]) for r in L}
cases = list(dict.fromkeys(r['case'] for r in L))
unit = lambda v: v / np.linalg.norm(v)
out = {}; chk = []
for c in cases:
    d = {}
    for s, sg in (('L', 1), ('R', -1)):
        host = {'PM': 'PM' + ('' if s == 'L' else '_'), 'PB': 'PB' + ('' if s == 'L' else '_'), 'RS': 'RS' + ('' if s == 'L' else '_')}
        Fb, Fd = F[(c, 'RBCP_' + s)], F[(c, 'RDCP_' + s)]
        P = Fb + Fd
        upo = unit(pe['RBCPR_' + s] - pe['RPRO_' + s]); par = np.linalg.norm(np.cross(unit(P), upo)) if np.linalg.norm(P) > 1 else 0
        Pa = P @ upo
        upn = unit(pg['RBCPR_' + s] - pg['RPRO_' + s]); Pn = Pa * (upo[2] / upn[2]) * upn
        a = np.array([-0.83275, -0.27275 * sg, 0.4818]); ud = unit(pg['RBCDA_' + s] - pg['RDCP_' + s]); C = pg['RBCP_' + s]
        f = -(a @ np.cross(pg['RBCPR_' + s] - C, Pn)) / (a @ np.cross(pg['RBCDA_' + s] - C, ud))
        Fb_n, Fd_n = Pn + f * ud, -f * ud
        chk.append((c[:30], s, round(np.linalg.norm(Fb)), round(np.linalg.norm(Fb_n)), round(rr.get((c, 'RBCP_' + s), np.nan)), round(np.linalg.norm(Fd)), round(np.linalg.norm(Fd_n)), round(rr.get((c, 'RDCP_' + s), np.nan)), round(float(par), 3)))
        # deltas at hosts: remove old (old point, old node), add new (new point, new node)
        def contrib(Fv, p, n): return np.r_[Fv, np.cross(p - n, Fv)]
        d.setdefault(host['PM'], np.zeros(6)); d.setdefault(host['PB'], np.zeros(6)); d.setdefault(host['RS'], np.zeros(6))
        d[host['PM']] += contrib(Fb_n, pg['RBCP_' + s], pg['PM_' + s]) - contrib(Fb, pe['RBCP_' + s], pe['PM_' + s])
        d[host['PB']] += contrib(Fd_n, pg['RDCP_' + s], pg['PB_' + s]) - contrib(Fd, pe['RDCP_' + s], pe['PB_' + s])
        Ft = F[(c, 'TRI_' + s)]; uto = unit(pe['TRO_' + s] - pe['TRI_' + s]); utn = unit(pg['TRO_' + s] - pg['TRI_' + s])
        Ftn = np.sign(Ft @ uto) * np.linalg.norm(Ft) * 1.273 * utn
        d[host['RS']] += contrib(Ftn, pg['TRI_' + s], pg['RS_' + s]) - contrib(Ft, pe['TRI_' + s], pe['RS_' + s])
        chk[-1] = chk[-1] + (round(np.linalg.norm(Ft)), round(np.linalg.norm(Ftn)))
    out[c] = {k: v.tolist() for k, v in d.items()}
json.dump(out, open('dloads.json', 'w'), indent=1)
print('case | side | RBCP old / new / RR5 issue | RDCP old / new / RR5 | P not on old pushrod (sin) | TRI old / new')
for r in chk: print(r)

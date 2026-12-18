"""Write the MR003 aero map family r3 (21 Nov 2026) in the rev B file formats (make_familyB.py): index CSV with the same columns, one
hF x hR map CSV per (config, hFW0, FW hole, RW hole), summary JSON, geometry CSV. Parts from r3_rows_*.json (r3_rows.py).
FW holes: L = 20 deg (was 16; team decision 21 Nov), M = 24, H = 32 on the CAD flap pivot (main fixed). RW holes: M (8,24,46), H (8,24,54).
UT, body: rev B constants (NOT modelled). LOW FIDELITY, not validated."""
import os, sys, json, glob, numpy as np
sys.path.insert(0, '/home/claude/aero2/tc')
import familyB as FB, mapgen as MG
out = '/home/claude/aero2/r3'; os.makedirs(out, exist_ok=True)
for f in glob.glob(out + '/aero_map_MR003_r3_*.csv'): os.remove(f)
LE = 1.4909
fws = {h: FB.FWd(json.load(open('r3_rows_FW_%s.json' % h))) for h in 'LMH'}
rwd = {h: json.load(open('r3_rows_RW_%s.json' % h)) for h in 'MH'}
rws = {h: FB.RWd(rwd[h]['rows'], rwd[h]['dz'], LE) for h in 'MH'}
H_NOM = [80, 85, 90, 95, 100]; H_ALL = [80, 90, 100]
SRC = ('r3 21 Nov 2026 (aero CAD r3.1): FW chord x1.25 flap cut |Y|<223.5, flap on the CAD pivot (L 20 / M 24 / H 32 deg, main fixed), endplates X -839..-344 Z 89-335 + 30 mm footplate; '
       'RW chord x0.961 LE 1490.9, flap-2 pivot (M 46 / H 54), endplates X 1470.9-2048 Z 710-1090, span 1384; nonlinear strip VLM on 2-D viscous polars, Trefftz induced drag; '
       'FW ground law on the r3 endplate + footplate geometry; undertray NOT modelled (constants ClA 1.90 CdA 0.16 share 0.45); body CdA 0.50; no interference; LOW FIDELITY, NOT validated')
rows = []; summ = {}
def write(config, h, fh, rh):
    f = fws[fh]; r = rws[rh] if rh else None
    name = 'aero_map_MR003_r3_%s_FW%d_F%sR%s.csv' % (config, h, fh, rh if rh else 'N')
    L, hmin, fwmax, rwmax = FB.map_lines(f, r, h, config)
    open(os.path.join(out, name), 'w').write('\n'.join(L) + '\n')
    s = FB.state(f, r, h, 35, 45, config); p = s['parts']
    rows.append([config, h, fh, rh if rh else '', name, 'lowOrder_isolatedElement_CFDequivalent', 0.80, 0.10, 0.97, 0.88, round(f.xlow, 4),
                 MG.X_UT_LOW if config == 'full' else '', round(MG.H_UT0, 1) if config == 'full' else '', 1.225, 15, SRC])
    summ[name] = dict(config=config, hFW0=h, fw=fh, rw=rh, ClA=s['ClA'], CdA=s['CdA'], CoP=s['CoP'], ClA_F=s['ClA_F'], zdrag=s['z_drag_m'], hFWmin=hmin, FWmax=fwmax, RWmax=rwmax,
                      FW=[p['FW'][k] for k in ('ClA', 'CdA', 'x', 'z')], RW=[p['RW'][k] for k in ('ClA', 'CdA', 'x', 'z')] if 'RW' in p else None)
for config in ('full', 'wings'):
    for h in H_NOM: write(config, h, 'M', 'M')
    for h in H_ALL:
        for fh in 'LMH':
            for rh in 'MH':
                if (fh, rh) != ('M', 'M'): write(config, h, fh, rh)
for h in H_NOM: write('front', h, 'M', '')
for h in H_ALL:
    for fh in 'LH': write('front', h, fh, '')
hdr = 'config,hFW0_mm,FW_hole,RW_hole,file,basis,cfdFactor_recommended,cfdFactor_sd,yawFactor_5deg,yawFactor_10deg,xFWlow_m,xUTlow_m,hUT0_mm,rho_ref,V_ref,source'
with open(os.path.join(out, 'aero_map_MR003_r3_index.csv'), 'w') as f:
    f.write(hdr + '\n')
    for r in rows: f.write(','.join('"%s"' % x if isinstance(x, str) and (',' in x or ' ' in x) else str(x) for x in r) + '\n')
parts = dict(fw={h: dict(th=[r['theta'] for r in fws[h].rows], ClA=[r['ClA'] for r in fws[h].rows], CdAp=[r['CdA_p'] for r in fws[h].rows], CdAi=[r['CdA_i_trefftz'] for r in fws[h].rows],
                         xcp=[r['xcp'] for r in fws[h].rows], cx=fws[h].cx, dz=fws[h].dz, xle=fws[h].xle, xlow=fws[h].xlow, b=1.42, hcs=list(fws[h].glaw.hcs), Ev=list(fws[h].glaw.Ev)) for h in 'LMH'},
             rw={h: dict(th=[r['theta'] for r in rws[h].rows], ClA=[r['ClA'] for r in rws[h].rows], CdA=[r['CdA_p'] + r['CdA_i_trefftz'] for r in rws[h].rows], xcp=[r['xcp'] for r in rws[h].rows],
                         le_x=LE, zc=rws[h].zc) for h in 'MH'}, ut=[1.90, 0.16, 0.45, 0.07], body=[0.50, 0.35])
json.dump(dict(maps=summ, parts=parts), open(os.path.join(out, 'r3_summary.json'), 'w'), indent=1, default=float)
G = [('fw_te_x', -346, 'mm', 'front flap TE X at hole M (24 deg); L 20 deg -339.6, H 32 deg -358.7 (pivot, main fixed); T 2.1.3 keep-out X -336.5 for |Y| > 505.5'),
     ('fw_span', 1420, 'mm', 'front wing span'), ('fw_chord', 500, 'mm', 'front wing total chord (57 / 43 %)'), ('fw_flap_cut_y', 223.5, 'mm', 'flap removed for |Y| below this (r3 CAD: flap from 228.25, tip plate 225.25-228.25)'),
     ('fw_flap_pivot_x', -514.21, 'mm', 'flap pivot (camber at 12 % flap chord), hFW0 90'), ('fw_flap_pivot_z', 163.20, 'mm', 'flap pivot Z at hFW0 90'),
     ('fw_hole_L_deg', 20, 'deg', 'lowest front flap setting (team decision 21 Nov; rev B L was 16)'), ('fw_hole_M_deg', 24, 'deg', ''), ('fw_hole_H_deg', 32, 'deg', ''),
     ('fw_endplate_x0', -839, 'mm', 'front endplate LE X (R40 corners not modelled)'), ('fw_endplate_x1', -344, 'mm', 'front endplate TE X'), ('fw_endplate_z0', 89, 'mm', 'at hFW0 90'), ('fw_endplate_z1', 335, 'mm', 'at hFW0 90 (T 8.2.1 limit 350)'),
     ('fw_footplate_w', 30, 'mm', 'footplate outboard of the endplate, X -829..-344, Z 89-95.5'), ('fw_hFW0_nominal', 90, 'mm', 'static clearance of the wing lowest point; family 80-100'),
     ('rw_le_x', 1490.9, 'mm', 'rear main LE X'), ('rw_low_z', 760, 'mm', 'rear wing lowest point Z'), ('rw_span', 1384, 'mm', 'rear endplate inner faces |Y| 692'),
     ('rw_flap2_pivot_x', 1965.02, 'mm', 'rear flap-2 pivot'), ('rw_flap2_pivot_z', 951.63, 'mm', ''), ('rw_hole_M', '8/24/46', 'deg', ''), ('rw_hole_H', '8/24/54', 'deg', 'slot 42-54 in the CAD; 42 not mapped'),
     ('rw_endplate_x0', 1470.9, 'mm', ''), ('rw_endplate_x1', 2048, 'mm', 'T 8.2.3 limit 2055.8 (loaded r)'), ('rw_endplate_z0', 710, 'mm', 'T 8.2.2 > 700'), ('rw_endplate_z1', 1090, 'mm', 'T 8.2.1 < 1100')]
with open(os.path.join(out, 'MR003_aero_geometry_r3.csv'), 'w') as f:
    f.write('key,value,unit,note,source\n')
    for k, v, u, n in G: f.write('%s,%s,%s,"%s","aero map r3 generator, aero2/r3map/make_family_r3.py"\n' % (k, v, u, n))
S0 = summ['aero_map_MR003_r3_full_FW90_FMRM.csv']; B0 = json.load(open('/home/claude/aero2/revB/revB_summary.json'))['maps']
print(len(rows), 'maps')
print('r3   static FW90 M/M: ClA %.4f CdA %.4f CoP %.4f | FW %.3f/%.3f | RW %.3f/%.3f' % (S0['ClA'], S0['CdA'], S0['CoP'], S0['FW'][0], S0['FW'][1], S0['RW'][0], S0['RW'][1]))
for k in sorted(summ):
    if '_full_FW90_' in k:
        b = B0.get(k.replace('_r3_', '_revB_')); s = summ[k]
        print('  %-14s r3 %.4f %.4f %.4f | revB %s' % (k[23:-4], s['ClA'], s['CdA'], s['CoP'], ('%.4f %.4f %.4f' % (b['ClA'], b['CdA'], b['CoP'])) if b else '-'))

"""Write the MR003 aero map family r4 (21 Nov 2026) in the rev B / r3 formats: index CSV (same columns), one hF x hR map CSV per
(config, hFW0, FW hole, RW hole), r4_summary.json with the a2Map 'parts' block (same layout as r3_summary.json), geometry CSV.
FW = front wing r4 (r4_rows_FW_L/M/H.json, fw4.py); RW = r3 rows unchanged (r3_rows_RW_M/H.json). UT, body: rev B constants (NOT modelled).
hFW0 = FW LOW POINT Z at the map reference hF 35 / hR 45 (= CAD Z); true static on car (d1) (maps read at hF + 10) = hFW0 + 15.6 at X -834.
LOW FIDELITY, not validated."""
import os, sys, json, glob, numpy as np
sys.path.insert(0, '/home/claude/aero2/tc'); sys.path.insert(0, '/home/claude/aero_r4')
import familyB as FB, mapgen as MG, package as PK
out = '/home/claude/aero2/r4'; os.makedirs(out, exist_ok=True)
for f in glob.glob(out + '/aero_map_MR003_r4_*.csv'): os.remove(f)
LE = 1.4909; B_F = 1.46
fwj = {h: json.load(open('/home/claude/aero_r4/r4_rows_FW_%s.json' % h)) for h in 'LMH'}
fws = {h: FB.FWd(fwj[h], b=B_F) for h in 'LMH'}
rwd = {h: json.load(open('/home/claude/aero2/r3map/r3_rows_RW_%s.json' % h)) for h in 'MH'}
rws = {h: FB.RWd(rwd[h]['rows'], rwd[h]['dz'], LE) for h in 'MH'}
H_NOM = [60, 65, 70, 75, 80]; H_ALL = [65, 70, 80]
SRC = ('r4 21 Nov 2026 (front wing CAD r4): FW 2-element MR40 57/43 % chord 357+269, main 8 deg, flap L 28 / M 32 / H 34 deg on the pivot (main fixed), '
       'span 1460 (main full span, flap |Y| 228-730), endplates |Y| 730-733 X -941..-344 with skirt Z 49-38.6 (outboard of the front tyre) + 10.5 mm footplate, top true 335; '
       'RW = r3 (chord x0.961 LE 1490.9, M 46 / H 54, endplates X 1470.9-2048 Z 710-1090, span 1384); nonlinear strip VLM on 2-D viscous polars, Trefftz induced drag; '
       'FW ground law re-solved on the r4 geometry; hFW0 = FW low point at hF 35 (true static on car d1 = hFW0 + 15.6); undertray NOT modelled (constants ClA 1.90 CdA 0.16 share 0.45); body CdA 0.50; no interference; LOW FIDELITY, NOT validated')
rows = []; summ = {}
def write(config, h, fh, rh):
    f = fws[fh]; r = rws[rh] if rh else None
    name = 'aero_map_MR003_r4_%s_FW%d_F%sR%s.csv' % (config, h, fh, rh if rh else 'N')
    L, hmin, fwmax, rwmax = FB.map_lines(f, r, h, config)
    open(os.path.join(out, name), 'w').write('\n'.join(L) + '\n')
    s = FB.state(f, r, h, 35, 45, config); p = s['parts']; s1 = FB.state(f, r, h, 45, 45, config)
    rows.append([config, h, fh, rh if rh else '', name, 'lowOrder_isolatedElement_CFDequivalent', 0.80, 0.10, 0.97, 0.88, round(f.xlow, 4),
                 MG.X_UT_LOW if config == 'full' else '', round(MG.H_UT0, 1) if config == 'full' else '', 1.225, 15, SRC])
    summ[name] = dict(config=config, hFW0=h, fw=fh, rw=rh, ClA=s['ClA'], CdA=s['CdA'], CoP=s['CoP'], ClA_F=s['ClA_F'], zdrag=s['z_drag_m'], hFWmin=hmin, FWmax=fwmax, RWmax=rwmax,
                      FW=[p['FW'][k] for k in ('ClA', 'CdA', 'x', 'z')], RW=[p['RW'][k] for k in ('ClA', 'CdA', 'x', 'z')] if 'RW' in p else None,
                      d1_static_hF45_hR45=dict(ClA=s1['ClA'], CdA=s1['CdA'], CoP=s1['CoP'], FW=[s1['parts']['FW'][k] for k in ('ClA', 'CdA', 'x', 'hFW')]))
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
with open(os.path.join(out, 'aero_map_MR003_r4_index.csv'), 'w') as f:
    f.write(hdr + '\n')
    for r in rows: f.write(','.join('"%s"' % x if isinstance(x, str) and (',' in x or ' ' in x) else str(x) for x in r) + '\n')
parts = dict(fw={h: dict(th=[r['theta'] for r in fws[h].rows], ClA=[r['ClA'] for r in fws[h].rows], CdAp=[r['CdA_p'] for r in fws[h].rows], CdAi=[r['CdA_i_trefftz'] for r in fws[h].rows],
                         xcp=[r['xcp'] for r in fws[h].rows], cx=fws[h].cx, dz=fws[h].dz, xle=fws[h].xle, xlow=fws[h].xlow, b=B_F, hcs=list(fws[h].glaw.hcs), Ev=list(fws[h].glaw.Ev)) for h in 'LMH'},
             rw={h: dict(th=[r['theta'] for r in rws[h].rows], ClA=[r['ClA'] for r in rws[h].rows], CdA=[r['CdA_p'] + r['CdA_i_trefftz'] for r in rws[h].rows], xcp=[r['xcp'] for r in rws[h].rows],
                         le_x=LE, zc=rws[h].zc) for h in 'MH'}, ut=[1.90, 0.16, 0.45, 0.07], body=[0.50, 0.35])
json.dump(dict(maps=summ, parts=parts, notes=dict(hFW0='FW low point Z at the hF 35 / hR 45 map reference; nominal r4 = 65 (true static 80.4 on car d1)', b_fw=B_F,
               ground_law='familyB.GL(hcs, Ev, K_RED 0.3, HPK 0.10) on the r4 outboard chord cx', rw='r3 rows unchanged')), open(os.path.join(out, 'r4_summary.json'), 'w'), indent=1, default=float)
G = [('fw_te_x', -346, 'mm', 'front flap TE X at hole L (28 deg, rearmost); M 32 deg -354.1, H 34 deg -358.9 (pivot, main fixed); round TE max -344.5; T 2.1.3 keep-out X -336.5 for |Y| > 505.5'),
     ('fw_span', 1460, 'mm', 'front wing span (main full span, endplate inner faces |Y| 730)'), ('fw_chord', 625.6, 'mm', 'main 356.6 + flap 269.0 (57 / 43 %), main 8 deg, flap 32 deg at M'),
     ('fw_main_le_x', -925.5, 'mm', 'main LE X'), ('fw_flap_cut_y', 223.5, 'mm', 'flap removed for |Y| below this (CAD: flap from 228.25, tip plate 225.25-228.25)'),
     ('fw_flap_pivot_x', -548.32, 'mm', 'flap pivot (camber at 12 % flap chord) at hFW0 65'), ('fw_flap_pivot_z', 177.47, 'mm', 'flap pivot Z at hFW0 65'),
     ('fw_hole_L_deg', 28, 'deg', 'flap -4 from M'), ('fw_hole_M_deg', 32, 'deg', ''), ('fw_hole_H_deg', 34, 'deg', 'flap +2 from M (top Z 321.7, true 334)'),
     ('fw_endplate_x0', -941, 'mm', 'front endplate LE X (R40 corners); T 8.2.3 limit -955.8 (loaded r)'), ('fw_endplate_x1', -344, 'mm', 'front endplate TE X'),
     ('fw_endplate_y', 730, 'mm', 'endplate inner face |Y| (outer 733; front tyre outer face 720.25, audit r2 nominal 190.5 width)'),
     ('fw_endplate_z0', '49.0 to 38.6', 'mm', 'skirt bottom line X -941 to -344 (dynamic >= 8 mm on rh3 drop table); modelled flat at 44.5 in the VLM'),
     ('fw_endplate_z1', '318.9 to 322.8', 'mm', 'sloped top = true static 335 (T 8.2.1 limit 350)'),
     ('fw_footplate_w', 10.5, 'mm', 'footplate |Y| 733-743.5 on the skirt bottom, 6.5 thick'), ('fw_hFW0_nominal', 65, 'mm', 'FW low point (X -831.7) at the map reference; true static 80.4 on car (d1); family 60-80'),
     ('rw_le_x', 1490.9, 'mm', 'rear wing r3 unchanged'), ('rw_low_z', 760, 'mm', ''), ('rw_span', 1384, 'mm', ''), ('rw_hole_M', '8/24/46', 'deg', ''), ('rw_hole_H', '8/24/54', 'deg', '')]
with open(os.path.join(out, 'MR003_aero_geometry_r4.csv'), 'w') as f:
    f.write('key,value,unit,note,source\n')
    for k, v, u, n in G: f.write('%s,%s,%s,"%s","aero map r4 generator, aero_r4/make_family_r4.py"\n' % (k, v, u, n))
print(len(rows), 'maps')
r3 = json.load(open('/home/claude/aero2/r3/r3_summary.json'))['maps']
for k in sorted(summ):
    if '_full_FW65_' in k or '_full_FW80_' in k:
        s = summ[k]; d = s['d1_static_hF45_hR45']
        print('  %-16s ref35/45 %.4f %.4f %.4f | car d1 (hF45/hR45) ClA %.4f CdA %.4f CoP %.4f FW %.4f / %.4f x %.4f hFW %.1f' % (k[23:-4], s['ClA'], s['CdA'], s['CoP'], d['ClA'], d['CdA'], d['CoP'], *d['FW']))

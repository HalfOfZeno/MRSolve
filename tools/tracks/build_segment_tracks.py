"""Build library entries from segment-list sources (OptimumLap .OLTra and
OpenLAP shape .xlsx).  Run:  python3 -I build_segment_tracks.py
Outputs data/optimumlap/<slug>.csv/.json and data/openlap/<slug>.csv/.json"""
import os, sys, json, glob
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import oltra, geom, trackstats as TS

ROOT = os.path.dirname(HERE)
UP = '/mnt/user-data/uploads/OptimumLap_Tracks/'
AT = '/mnt/user-data/attachments/149d635b-071d-5bbd-ba76-238b1d74d076/'
VMS = os.path.join(ROOT, 'ext/OptimumLap-VMS/Project/Track/')
OLP = os.path.join(ROOT, 'ext/OpenLap/')
VMS_URL = 'https://github.com/podhrmic/OptimumLap-VMS/tree/master/Project/Track'
LIC_UP = 'user-supplied OptimumLap track file (OptimumLap by OptimumG; track author unknown, no licence stated) - internal use'
LIC_VMS = 'github.com/podhrmic/OptimumLap-VMS (Viking Motorsports, Portland State); no LICENSE file in repo - attribution only, internal use'

# file, slug, name, event, year, discipline, closed(as raced), confidence, notes
REG = [
    (UP + 'FSAE Endurance Germany 2010.OLTra', 'fsg2010_endurance', 'FSG 2010 Endurance', 'Formula Student Germany (Hockenheim)', 2010, 'endurance', True, 'M', ''),
    (UP + 'FSAE Endurance Germany 2012.OLTra', 'fsg2012_endurance', 'FSG 2012 Endurance', 'Formula Student Germany (Hockenheim)', 2012, 'endurance', True, 'M', ''),
    (UP + 'FSAE Autocross Germany 2012.OLTra', 'fsg2012_autocross', 'FSG 2012 Autocross', 'Formula Student Germany (Hockenheim)', 2012, 'autocross', False, 'M',
     'file says Closed Circuit but the curvature integrates to an open course (start/finish 97 m apart); treated as an OPEN autocross run'),
    (UP + 'FSAE Endurance Austria 2012.OLTra', 'fsa2012_endurance', 'FS Austria 2012 Endurance', 'Formula Student Austria (Spielberg)', 2012, 'endurance', True, 'M', ''),
    (UP + 'FSAE Endurance Michigan 2012.OLTra', 'fsaem2012_endurance', 'FSAE Michigan 2012 Endurance', 'FSAE Michigan (MIS, Brooklyn MI)', 2012, 'endurance', True, 'L',
     'logged-data curvature; total turning -446 deg and plan view does not close (400 m gap): curvature quality doubtful (fast-looking: median apex R 61 m) - x,y heavily corrected - x,y heavily corrected, s/kappa usable'),
    (UP + 'FSAE Michigan Endurance 2014.OLTra', 'fsaem2014_endurance', 'FSAE Michigan 2014 Endurance', 'FSAE Michigan (MIS, Brooklyn MI)', 2014, 'endurance', True, 'M',
     'logged-data curvature; plan view drifts (58 m gap) - x,y corrected, s/kappa usable'),
    (VMS + 'FSAE Endurance Nebraska 2012.OLTra', 'fsaen2012_endurance', 'FSAE Nebraska 2012 Endurance', 'FSAE Lincoln (Lincoln NE)', 2012, 'endurance', True, 'H',
     'the uploaded copy is an OptimumLap PROJECT XML with no track data; the identical-name track was taken from the OptimumLap-VMS repo'),
    (UP + 'FSAE Autocross Nebraska 2013.OLTra', 'fsaen2013_autocross', 'FSAE Nebraska 2013 Autocross', 'FSAE Lincoln (Lincoln NE)', 2013, 'autocross', False, 'M', ''),
    (UP + 'FSAE Endurance Australia 2011.OLTra', 'fsaea2011_endurance', 'FSAE-A 2011 Endurance', 'FSAE Australasia (Werribee)', 2011, 'endurance', True, 'M',
     'logged-data curvature; total turning -424 deg -> heading-bias closure correction'),
    (UP + 'FS China 2011.OLTra', 'fsc2011_endurance', 'FS China 2011 (endurance lap)', 'Formula Student China (Shanghai)', 2011, 'endurance', True, 'L',
     'discipline not stated in file (closed 1.25 km lap -> assumed endurance); 7202 logged segments; file header says country United States'),
    (AT + '76f37993-2019_Lincoln_Endurance.OLTra', 'fsaen2019_endurance_oltra', 'FSAE Lincoln 2019 Endurance (OptimumLap)', 'FSAE Lincoln (Lincoln NE)', 2019, 'endurance', True, 'M',
     'hand-built 59-segment model; a second, independent digitisation exists (OpenLAP Brown/Perrin, 1398 m vs 1313 m)'),
    (AT + '15919ab9-2019_Michigan_Autocross.OLTra', 'fsaem2019_autocross_BROKEN', 'FSAE Michigan 2019 Autocross (unusable)', 'FSAE Michigan', 2019, 'autocross', False, 'L',
     'UNUSABLE: 102.6 m total, radii 0.3-7.2 m, net shape a straight line with wiggles; the angles are scale-invariant so no unit factor repairs it. Excluded from stats/ensemble'),
    (UP + 'Zmax Autocross.OLTra', 'zmax_autocross_other', 'zMAX Autocross (non-FS)', 'unknown (zMAX Dragway, Concord NC?)', None, 'other', False, 'L', 'not an FS/FSAE course; reference only'),
    (UP + '2010 SCCA Solo Nationals West.OLTra', 'scca2010_solo_west_other', '2010 SCCA Solo Nationals West course (non-FS)', 'SCCA Solo Nationals (Lincoln NE)', 2010, 'other', False, 'M', 'SCCA autocross, not FS rules; reference only'),
    (UP + 'ASFP.OLTra', 'asfp_other', 'ASFP (full-size circuit, Dubai)', 'non-FS permanent circuit', None, 'other', True, 'L', '4.48 km full-size circuit, not an FS course; 7 segments have dir/radius inconsistencies (dir 0 treated as straight)'),
]


def rule_note(year, disc):
    if disc not in ('autocross', 'endurance'): return 'not an FS course: rule check informational only'
    return 'built under %s-era FSAE/FS rules (FSAE: AX straights <= 60 m, END <= 77 m, width 3.5/4.5 m) - may legitimately fail FS 2027 limits' % year


def meta_common(name, event, year, disc, closed, L, src, lic, method, valid, conf, units, notes, st, rc, extra=None):
    m = {'name': name, 'event': event, 'year': year, 'discipline': disc, 'closed': closed, 'length_m': round(L, 3),
         'source': src, 'licence': lic, 'extraction_method': method, 'validation': valid, 'confidence': conf,
         'units_conversion': units, 'notes': notes, 'fs2027_rule_check': rc, 'rule_check_note': rule_note(year, disc),
         'stats': {k: (round(v, 4) if isinstance(v, float) else v) for k, v in st.items()},
         'csv_columns': 's_m (node distance), kappa_1pm (signed curvature, + = left, segment-average i->i+1), x_m, y_m (reconstructed plan view), kappa_raw_1pm (before closure correction, closed tracks only)'}
    if extra: m.update(extra)
    return m


def build_oltra(outdir):
    rows = []
    for f, slug, name, event, year, disc, closed, conf, notes in REG:
        t = oltra.parse(f); v = oltra.validate(t)
        # validation against stored metadata: own (v1.0.5) or the VMS repo twin
        twin = None
        if not t['meta']:
            cand = os.path.join(VMS, os.path.basename(f))
            if os.path.exists(cand):
                tw = oltra.parse(cand)
                same = all(np.allclose(t[k], tw[k], rtol=0, atol=1e-9) for k in ('lengths', 'radii', 'dir'))
                twin = {'file': cand, 'arrays_identical_to_1e-9': bool(same), 'twin_metadata_check': oltra.validate(tw)['checks']}
        R = t['radii'].copy(); D = t['dir'].copy()
        R[D == 0] = 0.0                         # ASFP inconsistency: dir 0 => straight
        k = np.zeros_like(R); nz = R > 0; k[nz] = D[nz] / R[nz]   # +1 = LEFT (verified on percentleft/right)
        tr = geom.segments_to_track(t['lengths'], k, closed)
        st, F, sp = TS.summarize(tr, (tr['x'], tr['y']))
        rc = TS.rule_check(st, disc if disc != 'other' else 'autocross')
        okflag = v['all_ok']
        if okflag is None and twin is not None:
            okflag = bool(twin['arrays_identical_to_1e-9'] and all(c['ok'] for c in twin['twin_metadata_check'].values()))
        valid = {'parser_vs_stored_metadata': v['checks'] or None, 'all_metadata_checks_ok': okflag, 'vms_twin': twin,
                 'dir_values': v['dir_values'], 'dir_plus_is': v.get('dir_plus_is', 'left (from twin/other files)'),
                 'longeststraight_note': 'OptimumLap longeststraight = longest SINGLE straight segment; our longest straight merges consecutive segments',
                 'closure': tr['info'].get('closure')}
        src = f if f.startswith('/mnt') else VMS_URL + '/' + os.path.basename(f)
        lic = LIC_VMS if not f.startswith('/mnt') else LIC_UP
        meth = 'OLTra binary parse (parsers/oltra.py): N segment lengths, radii, directions -> exact heading integration -> 1 m nodes' + \
               (' -> minimum-norm curvature closure correction (heading + position)' if closed else '')
        meta = meta_common(name, event, year, disc, closed, tr['L'], src, lic, meth, valid, conf,
                           'none: OptimumLap stores SI metres (stored totallength = sum(lengths); lap lengths 0.79-1.42 km fit FS/FSAE courses)',
                           notes, st, rc, {'header': t['header'], 'n_segments': int(t['n_seg']),
                                           'excluded': slug.endswith('BROKEN') or disc == 'other'})
        geom.write_track(outdir, slug, tr, meta)
        rows.append((slug, meta))
    return rows


def read_openlap(path):
    import openpyxl
    wb = openpyxl.load_workbook(path, data_only=True)
    info = {r[0].value: r[1].value for r in wb['Info'].iter_rows()}
    rows = [[c.value for c in r][:3] for r in wb['Shape'].iter_rows(min_row=2)]
    rows = [r for r in rows if r[0] is not None and r[1] is not None]
    L = np.array([r[1] for r in rows], float); R = np.array([r[2] or 0 for r in rows], float)
    sg = np.array([1 if r[0] == 'Left' else -1 if r[0] == 'Right' else 0 for r in rows])
    k = np.where(R > 0, sg / np.where(R > 0, R, 1), 0.0)
    return info, L, k


def build_openlap(outdir):
    rows = []
    OLP_URL = 'https://github.com/caltech-fsae/OpenLap'
    lic = 'GPL-3.0 (OpenLAP, M. Chalkiopoulos; caltech-fsae fork) - track sheets by the fork authors'
    for fn, slug, name, event, year, disc, conf, notes in [
        ('2019_Endurance_Perrin.xlsx', 'fsaen2019_endurance_openlap_perrin', 'FSAE Lincoln 2019 Endurance (OpenLAP, Perrin)', 'FSAE Lincoln (Lincoln NE)', 2019, 'endurance', 'M',
         'independent hand digitisation of the 2019 Lincoln endurance course (Brown sheet with the turn total adjusted to -360 deg); compare fsaen2019_endurance_oltra'),
        ('2019_Endurance.xlsx', 'fsae2019_endurance_openlap_unverified', '2019 Endurance (OpenLAP, "Detroit")', 'unclear (sheet says USA/Detroit; probably FSAE Michigan 2019)', 2019, 'endurance', 'L',
         'UNVERIFIED: 1823 m, radii down to 1.34 m, net turning -86 deg (does not close); the sheet ends with 127 blank rows. Excluded from stats/ensemble'),
    ]:
        info, L, k = read_openlap(os.path.join(OLP, fn))
        closed = True
        tr = geom.segments_to_track(L, k, closed)
        st, F, sp = TS.summarize(tr, (tr['x'], tr['y']))
        rc = TS.rule_check(st, disc)
        valid = {'sheet_info': info, 'sum_lengths_m': float(L.sum()), 'n_sections': int(len(L)), 'closure': tr['info'].get('closure')}
        meta = meta_common(name, event, year, disc, closed, tr['L'], OLP_URL + '/blob/master/' + fn, lic,
                           'OpenLAP Shape sheet (Type, Section Length, Corner Radius) -> exact heading integration -> 1 m nodes -> closure correction',
                           valid, conf, 'none (OpenLAP shape data is in metres)', notes, st, rc,
                           {'excluded': 'unverified' in slug})
        geom.write_track(outdir, slug, tr, meta)
        rows.append((slug, meta))
    return rows


if __name__ == '__main__':
    r1 = build_oltra(os.path.join(ROOT, 'data/optimumlap'))
    r2 = build_openlap(os.path.join(ROOT, 'data/openlap'))
    for slug, m in r1 + r2:
        c = m['validation'].get('closure') or {}
        print('%-40s %7.1f m conf %s  vB %.2f  meta_ok %s  gap %.1f turn %.1f corrRmax %.0f' % (slug, m['length_m'], m['confidence'], m['stats']['vavg_proxyB_mps'],
              m['validation'].get('all_metadata_checks_ok'), c.get('raw_gap_m', np.nan), c.get('raw_turn_deg', np.nan), c.get('corr_equiv_radius_m', np.nan)))

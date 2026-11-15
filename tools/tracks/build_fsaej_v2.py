"""FSAE Japan courses from the FSAEJ-simulator v2.1.0 release (JSAE-ARCHIVES/FSAEJ-simulator, Assetto Corsa mods),
added 15 Nov 2026: ASE_Endurance (Aichi Sky Expo, the FSAE-J venue since 2024), FSAEJ_Endurance (Ecopa, re-release of
the 2019 course already in the library as fsaej2019_endurance_ailine: compared, not duplicated), FSAEJ_Acceleration and
FSAEJ_Skidpad (Ecopa; their AI lines include the run-up / return roads, so tier X: visualisation only - the scored
acceleration and skidpad geometry comes from the rules, track/tracks_fsae.m).

fast_lane.ai v7: int32 version, count, lapTime, sampleCount; count x (float32 x, y(up), z, cumulative length, int32 id);
then an extra block (count x 18 float32: speed, gas, brake, ..., sideLeft, sideRight, ...). The side distances run to
the physics-mesh walls of an open car park (0-100 m), not to cones, so they do not give the course width.
Plan view = (x, -z) (AC is left-handed with y up), as build_fsaej.py; direction checked against ui_track.json.

    python3 -I build_fsaej_v2.py <extracted FSAEJ-simulator folder> <data/tracks folder>"""
import os, sys, struct, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import geom, trackstats as TS
from build_segment_tracks import meta_common

SRC_URL = 'https://github.com/JSAE-ARCHIVES/FSAEJ-simulator/releases/tag/v2.1.0'
LIC = 'no LICENSE file in the repo (JSAE-ARCHIVES, Assetto Corsa mods) - attribution only, internal use'


def read_ai(path):
    b = open(path, 'rb').read()
    ver, n, _, _ = struct.unpack_from('<4i', b, 0)
    P = np.frombuffer(b, dtype=np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('l', '<f4'), ('id', '<i4')]), count=n, offset=16)
    o = 16 + 20 * n; ext = None
    if o + 4 <= len(b):
        ne = struct.unpack_from('<i', b, o)[0]
        if ne == n and o + 4 + ne * 72 <= len(b):
            ext = np.frombuffer(b, dtype='<f4', count=ne * 18, offset=o + 4).reshape(ne, 18)
    return ver, n, P, ext


def build(src, name, slug, event, year, disc, closed, out, extra_notes, variant):
    ver, n, P, ext = read_ai(os.path.join(src, name, 'ai', 'fast_lane.ai'))
    ui = _ui(os.path.join(src, name, 'ui', 'ui_track.json'))
    xy = np.column_stack([P['x'], -P['z']]).astype(float)
    area = 0.5 * np.sum(xy[:, 0] * np.roll(xy[:, 1], -1) - np.roll(xy[:, 0], -1) * xy[:, 1])
    tr = geom.xy_to_track(xy, closed, 0.05, do_close=closed)
    st, Fe, sp = TS.summarize(tr, (tr['x'], tr['y']))
    rc = TS.rule_check(st, disc if disc in ('autocross', 'endurance') else 'endurance')
    run = str(ui.get('run', ''))
    valid = {'ai_version': ver, 'n_points': int(n), 'ai_cumulative_length_m': float(P['l'][-1]), 'ui_track_json': ui,
             'signed_area_m2_(x,-z)': float(area), 'elevation_range_m': float(P['y'].max() - P['y'].min()),
             'ai_speed_range_mps': [float(ext[:, 0].min()), float(ext[:, 0].max())] if ext is not None else None,
             'direction_consistent': (bool((area > 0) == ('anti' in run.lower())) if run else None),
             'fit_rms_m': tr['info']['fit_rms_m'], 'recon_rms_m': tr['info']['recon_rms_m'], 'closure': tr['info'].get('closure')}
    notes = ('AI RACING LINE recorded in the simulator (not the cone centreline): racing-line curvature is lower than '
             'centreline curvature, so the speed proxy is biased high. ui_track.json: length %s, width %s m. ' % (ui.get('length'), ui.get('width'))) + extra_notes
    meta = meta_common(ui.get('name', name) + ' - sim AI line', event, year, disc, closed, tr['L'],
                       SRC_URL + ' (%s/ai/fast_lane.ai)' % name, LIC,
                       'Assetto Corsa fast_lane.ai binary parse -> (x,-z) plan view -> smoothing spline (noise 0.05 m) -> 1 m nodes'
                       + (' -> closure correction' if closed else ' (open path)'),
                       valid, 'M', 'none (AC units are metres)', notes, st, rc, {'variant': variant, 'excluded': False})
    geom.write_track(out, slug, tr, meta)
    return tr, st, rc, valid


def _ui(p):
    # the mods' ui_track.json files carry trailing commas (not strict JSON)
    import re
    t = open(p, encoding='utf-8-sig').read()
    t = re.sub(r',\s*([\]}])', r'\1', t)
    return json.loads(t)


def main():
    src, lib = sys.argv[1], sys.argv[2]
    out = os.path.join(lib, 'fsaej')
    res = {}
    res['ase'] = build(src, 'ASE_Endurance', 'fsaej2024_ase_endurance_ailine', 'Formula SAE Japan (Aichi Sky Expo, Tokoname)', 2024,
                       'endurance', True, out, 'FSAE-J moved from Ecopa to the Aichi Sky Expo in 2024; mod v1.0.0(Beta), year 2024.', 'racing_line')
    # Ecopa endurance: built into a scratch folder and compared with the library entry (identical on 15 Nov 2026: same
    # 913 nodes, max |d kappa| = 0, max |d xy| = 0), so it is not added a second time
    import tempfile
    tmp = tempfile.mkdtemp()
    res['ecopa'] = build(src, 'FSAEJ_Endurance', 'fsaej2019_endurance_ailine', 'Student Formula Japan / FSAE-J (Ecopa, Fukuroi)', 2019,
                         'endurance', True, tmp, 'v2.1.0 re-release check.', 'racing_line')
    A = np.genfromtxt(os.path.join(out, 'fsaej2019_endurance_ailine.csv'), delimiter=',', names=True)
    B = np.genfromtxt(os.path.join(tmp, 'fsaej2019_endurance_ailine.csv'), delimiter=',', names=True)
    same = len(A) == len(B) and np.allclose(A['kappa_1pm'], B['kappa_1pm'], atol=1e-9) and np.allclose(A['x_m'], B['x_m'], atol=1e-6)
    print('Ecopa v2.1.0 endurance identical to fsaej2019_endurance_ailine:', bool(same))
    res['acc'] = build(src, 'FSAEJ_Acceleration', 'fsaej_ecopa_acceleration_ailine', 'FSAE-J (Ecopa) acceleration area', 2019,
                       'other', False, out, 'Includes the run-up / return roads: visualisation only (tier X).', 'racing_line_open')
    res['skid'] = build(src, 'FSAEJ_Skidpad', 'fsaej_ecopa_skidpad_ailine', 'FSAE-J (Ecopa) skidpad area', 2019,
                        'other', False, out, 'Includes the run-up / return roads: visualisation only (tier X).', 'racing_line_open')
    for k, (tr, st, rc, v) in res.items():
        print(k, 'L %.1f' % tr['L'], 'vB %.2f' % st['vavg_proxyB_mps'], 'Rmin %.1f' % st['R_min_apex_m'], 'straight %.1f' % st['longest_straight_m'],
              'slaloms', st['n_slaloms'], 'pass', rc['all_checked_pass'], 'dir', v['direction_consistent'], 'fit %.3f' % v['fit_rms_m'])


if __name__ == '__main__':
    main()

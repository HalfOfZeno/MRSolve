"""FSAE Japan 2019 endurance (Ecopa) from the Assetto Corsa mod's AI line
(JSAE-ARCHIVES/FSAEJ-simulator, FSAEJ_Endurance/ai/fast_lane.ai).
fast_lane.ai v7: int32 version, count, lapTime, sampleCount; count x
(float32 x, y(up), z, cumulative length, int32 id); then extra data (not used:
its side distances are to the physics-mesh walls of the car park, not cones).
Plan view = (x, -z) (AC is left-handed with y up; the sign is checked against
ui_track.json 'Anti Clockwise').  python3 -I build_fsaej.py"""
import os, sys, struct, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import geom, trackstats as TS
from build_segment_tracks import meta_common

ROOT = os.path.dirname(HERE)
F = os.path.join(ROOT, 'ext/FSAEJ-simulator/FSAEJ_Endurance/ai/fast_lane.ai')
UI = os.path.join(ROOT, 'ext/FSAEJ-simulator/FSAEJ_Endurance/ui/ui_track.json')


def main():
    b = open(F, 'rb').read()
    ver, n, _, _ = struct.unpack_from('<4i', b, 0)
    P = np.frombuffer(b, dtype=np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('l', '<f4'), ('id', '<i4')]), count=n, offset=16)
    xy = np.column_stack([P['x'], -P['z']]).astype(float)
    area = 0.5 * np.sum(xy[:, 0] * np.roll(xy[:, 1], -1) - np.roll(xy[:, 0], -1) * xy[:, 1])
    ui = json.load(open(UI, encoding='utf-8-sig'))
    tr = geom.xy_to_track(xy, True, 0.05)
    st, Fe, sp = TS.summarize(tr, (tr['x'], tr['y']))
    rc = TS.rule_check(st, 'endurance')
    valid = {'ai_version': ver, 'n_points': int(n), 'ai_cumulative_length_m': float(P['l'][-1]), 'ui_track_json': ui,
             'signed_area_m2_(x,-z)': float(area), 'direction_check': 'CCW (+area) expected for ui run=%s' % ui.get('run'),
             'direction_consistent': bool((area > 0) == ('anti' in ui.get('run', '').lower())),
             'fit_rms_m': tr['info']['fit_rms_m'], 'recon_rms_m': tr['info']['recon_rms_m'], 'closure': tr['info'].get('closure')}
    meta = meta_common('FSAE Japan 2019 Endurance (Ecopa) - sim AI line', 'Student Formula Japan / FSAE-J (Ecopa, Fukuroi)', 2019, 'endurance', True, tr['L'],
                       'https://github.com/JSAE-ARCHIVES/FSAEJ-simulator (FSAEJ_Endurance/ai/fast_lane.ai)',
                       'no LICENSE file in the repo (JSAE-ARCHIVES, Assetto Corsa mod by TUAT Formula) - attribution only, internal use',
                       'Assetto Corsa fast_lane.ai binary parse -> (x,-z) plan view -> smoothing spline (noise 0.05 m) -> 1 m nodes -> closure correction',
                       valid, 'M', 'none (AC units are metres)',
                       'AI RACING LINE recorded in the simulator (not the cone centreline); mod built from the official 2019 course (ui says length 800 m, width 4 m; the line is %.0f m). '
                       'Racing-line curvature is lower than centreline curvature -> speed proxy biased high' % tr['L'], st, rc,
                       {'variant': 'racing_line', 'excluded': False})
    geom.write_track(os.path.join(ROOT, 'data/fsaej'), 'fsaej2019_endurance_ailine', tr, meta)
    print(tr['L'], area, valid['direction_consistent'], st['vavg_proxyB_mps'], st['R_min_apex_m'], st['longest_straight_m'])


if __name__ == '__main__':
    main()

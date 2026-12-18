"""FW r4 definition (21 Nov 2026): section D = MR40 2-element 57/43 %, rig (4, 28) by the gap/overlap rule, then the whole section
re-incidenced +4 deg (main 8, flap 32 at hole M) and scaled so the hole-M section height is 250 mm. Holes on the flap pivot (camber
at 12 % flap chord, main fixed): L -4 (28 deg), M 0 (32), H +2 (34). Car placement: hole-L TE (rearmost) at X -346; low point Z 65
(map / CAD frame; true static 80.4 on car (d1)). Centre |Y| < 223.5 main only (frame BB-PL), flap |Y| 228.25-730."""
import sys, json, numpy as np; sys.path.insert(0, '/home/claude/aero_r4')
import rotscale as RS, polar4 as P4
DELTA = 4.0; LOW = 0.065; TE_X = -0.346; Y_OUT = 0.730; FOOT_W = 0.0105; HOLES = dict(L=-4, M=0, H=2)
def raise_mm(X): return 10.0 - 10.0 * X / 1550.0
DROP = [(-930, 56.6), (-839, 54.4), (-600, 48.7), (-300, 41.4), (0, 37.5)]          # rh3 / e120 (queue runner), mm
def drop_mm(X): x, d = zip(*DROP); return float(np.interp(X, x, d))
def skirt_min_cad(X, dyn=5.0, margin=3.0): return dyn + margin + drop_mm(X) - raise_mm(X)   # CAD Z of the lowest legal point outboard of the tyre
def ep_top_cad(X): return 335.0 - raise_mm(X)                                       # true static 335 (15 mm under T 8.2.1)
def entries():
    E = {}
    for f in ('pol_a.json', 'pol_d.json', 'pol_d2.json'):
        for e in json.load(open('/home/claude/aero_r4/' + f)):
            if e['tag'] == 'D': E[e['dflap']] = e
    def nodes(e):
        base = list(e['ang']); base[-1] -= e['dflap']
        El, ang0, les0, piv, ct = P4.geometry('D', e['split'], base, 579); ang2, les2, X, ext = P4.setting(El, ang0, les0, piv, e['dflap'])
        return [1.25 * (x - [ext['xmin'], 0]) for x in X], ext
    XM, extM = nodes(E[0]); oM = RS.rotscale(E[0], XM, DELTA)
    out = {}
    for h, d in HOLES.items():
        X, ext = nodes(E[d]); o = RS.rotscale(E[d], X, DELTA, pv=oM['pv'], s_fix=oM['s'], ref=oM['o0']); o['hole'] = h; o['dflap_deg'] = d
        o['xmin_ext_check'] = float(ext['xmin'] - extM['xmin']); out[h] = o
    xa = max(o['xmax'] for o in out.values())
    for o in out.values(): o['te_anchor_cx'] = xa; o['main_le_x'] = TE_X - xa; o['low_z'] = LOW + o['zmin']
    return out
if __name__ == '__main__':
    for h, o in entries().items():
        print(h, 's %.4f cx %.4f dz %.4f xmin %.4f xmax %.4f zmin %.4f xlow %.4f chords %s mainLE %.4f TE %.4f top %.4f xchk %.1e' % (o['s'], o['cx'], o['dz'], o['xmin'], o['xmax'], o['zmin'], o['x_low_from_le'], [round(c, 4) for c in o['chords']], o['main_le_x'], o['main_le_x'] + o['xmax'], LOW + o['zmax'], o['xmin_ext_check']))
    for X in (-940, -839, -600, -346): print(X, 'skirt min CAD %.1f  ep top CAD %.1f  80-true CAD %.1f' % (skirt_min_cad(X), ep_top_cad(X), 80 - raise_mm(X)))

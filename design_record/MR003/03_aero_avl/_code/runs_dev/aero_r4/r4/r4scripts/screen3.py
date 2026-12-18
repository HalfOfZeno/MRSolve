import sys, json, time; sys.path.insert(0, '/home/claude/aero_r4')
import cand as C, rotscale as RS, polar4 as P4, numpy as np
CXB = {'A': 579, 'D': 579, 'B': 572, 'C': 523}
E = {}
for f in ('pol_a.json', 'pol_b.json'):
    for e in json.load(open(f)): E['%s%+d' % (e['tag'], e['dflap'])] = e
def nodes_of(e):
    base = list(e['ang']); base[-1] -= e['dflap']
    El, ang0, les0, piv, ct = P4.geometry(e['tag'], e['split'], base, CXB[e['tag']]); ang2, les2, X, ext = P4.setting(El, ang0, les0, piv, e['dflap'])
    return [1.25 * (x - [ext['xmin'], 0]) for x in X]
out = {}
for job in sys.argv[1].split(','):
    k, dl = job.split('@'); dl = float(dl); e = E[k]
    o = RS.rotscale(e, nodes_of(e), dl); t = time.time()
    d, W = C.evaluate(C.make_u(o), thetas=(-0.37, 0.0)); d['entry'] = o; out[job] = d
    try:
        s = C.car_static(d, 65, rw=C.RW['M']); p = s['parts']['FW']
        msg = 'static FW %.3f / %.3f E %.3f h %.1f | car ClA %.3f CdA %.3f CoP %.4f' % (p['ClA'], p['CdA'], p['E'], p['hFW'], s['ClA'], s['CdA'], s['CoP'])
    except Exception as ex: msg = 'NOT CONVERGED ' + str([r['err'] for r in d['rows']])
    r = d['rows'][1]
    print('%-8s s %.3f c %s cx %.3f dz %.3f | free ClA %.4f CdAp %.4f CdAi %.4f err %.0e | %s | Ev0.1 %.3f rot %.1f..%.1f | %.0fs' % (job, o['s'], [round(c, 3) for c in o['chords']], o['cx'], o['dz'], r['ClA'], r['CdA_p'], r['CdA_i_trefftz'], r['err'], msg, d['glaw']['Ev'][1], 0, 0, time.time() - t), flush=True)
    json.dump(out, open('screen3_%s.json' % sys.argv[2], 'w'), default=float)

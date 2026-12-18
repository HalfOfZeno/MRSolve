import sys, json, time; sys.path.insert(0, '/home/claude/aero_r4')
import cand as C, familyB as FB
E = {}
for f in ('pol_a.json', 'pol_b.json') + tuple(sys.argv[3:]):
    for e in json.load(open(f)): E['%s%+d' % (e['tag'], e['dflap'])] = e
out = {}; kw = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
for k in sys.argv[1].split(','):
    t = time.time(); d, W = C.evaluate(C.make_u(E[k], **kw), thetas=(-0.37, 0.0)); out[k] = d
    s = C.car_static(d, 65, rw=C.RW['M']); p = s['parts']['FW']
    print('%-5s %s free th0 ClA %.4f CdAp %.4f CdAi %.4f | static FW %.3f / %.3f E %.3f h %.1f | car ClA %.3f CdA %.3f CoP %.4f | seg %s Ev0.1 %.3f | %.0fs' % (k, kw, d['rows'][1]['ClA'], d['rows'][1]['CdA_p'], d['rows'][1]['CdA_i_trefftz'], p['ClA'], p['CdA'], p['E'], p['hFW'], s['ClA'], s['CdA'], s['CoP'], [round(x, 3) for x in d['rows'][1]['seg_ClA']], d['glaw']['Ev'][1], time.time() - t), flush=True)
    json.dump(out, open('screen2_%s_%s.json' % (sys.argv[1].replace(',', '_'), len(kw)), 'w'), default=float)
s = C.car_static(json.load(open('/home/claude/aero2/r3map/r3_rows_FW_M.json')), 65, rw=C.RW['M']); p = s['parts']['FW']
print('r3 at hFW0 65 (d1): FW %.3f / %.3f E %.3f h %.1f | car ClA %.3f CdA %.3f CoP %.4f' % (p['ClA'], p['CdA'], p['E'], p['hFW'], s['ClA'], s['CdA'], s['CoP']))

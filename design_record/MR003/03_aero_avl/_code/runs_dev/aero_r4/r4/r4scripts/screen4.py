import sys, json, time; sys.path.insert(0, '/home/claude/aero_r4')
import cand as C, rotscale as RS, polar4 as P4, numpy as np
exec(open('screen3.py').read().split('out = {}')[0].split('import cand')[1].split('\n', 1)[1])
out = {}
for job in sys.argv[1].split(';'):
    k, dl, kw = job.split('@'); dl = float(dl); kw = json.loads(kw); e = E[k]
    o = RS.rotscale(e, nodes_of(e), dl); t = time.time()
    d, W = C.evaluate(C.make_u(o, **kw), thetas=(-0.37, 0.0)); d['entry'] = o; d['kw'] = kw; out[job] = d
    s = C.car_static(d, 65, rw=C.RW['M']); p = s['parts']['FW']; r = d['rows'][1]
    print('%-40s free ClA %.4f CdAp %.4f CdAi %.4f | static FW %.3f / %.3f E %.3f | car ClA %.3f CdA %.3f CoP %.4f | %.0fs' % (job, r['ClA'], r['CdA_p'], r['CdA_i_trefftz'], p['ClA'], p['CdA'], p['E'], s['ClA'], s['CdA'], s['CoP'], time.time() - t), flush=True)
    json.dump(out, open('screen4_%s.json' % sys.argv[2], 'w'), default=float)

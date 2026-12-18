"""FW r4 map part rows (rev B / r3 method; fw4.py). usage: final_rows.py HOLE [noskirt]"""
import sys, json, time; sys.path.insert(0, '/home/claude/aero_r4')
import cand as C, r4def as D, fw4
h = sys.argv[1]; skirt = not (len(sys.argv) > 2 and sys.argv[2] == 'noskirt')
o = D.entries()[h]; t = time.time()
kw = dict(low=o['low_z'], te_x=D.TE_X, y_out=D.Y_OUT, foot_w=D.FOOT_W, ep_top=0.321, ep_skirt=(0.0445 if skirt else None), te_anchor_cx=o['te_anchor_cx'])
G = C.make_u(o, **kw)
d, W = C.evaluate(G, note='r4 hole %s (%+g deg flap), %s' % (h, o['dflap_deg'], 'skirt Z 48.5-38.3 outboard of the tyre + footplate' if skirt else 'no skirt (endplate bottom at the wing low point) + footplate'))
d.update(hole=h, flap_deg=32 + o['dflap_deg'], entry={k: v for k, v in o.items() if k != 'nodes'}, kw=kw, b=2 * D.Y_OUT)
tag = h + ('' if skirt else '_noskirt'); json.dump(d, open('r4_rows_FW_%s.json' % tag, 'w'), indent=1, default=float)
for r in d['rows']: print('th %+.2f ClA %.4f CdA_p %.4f CdA_i %.4f xcp %.4f margin %+.1f err %.0e ok %d' % (r['theta'], r['ClA'], r['CdA_p'], r['CdA_i_trefftz'], r['xcp'], r['margin_out'], r['err'], r['ok']))
print('Ev', ' '.join('%.3f' % e for e in d['glaw']['Ev']))
s = C.car_static(d, 65, rw=C.RW['M']); p = s['parts']['FW']
print('%s static (d1, hFW0 65) FW %.4f / %.4f E %.3f hFW %.1f x %.4f | car ClA %.3f CdA %.3f CoP %.4f | %.0fs' % (tag, p['ClA'], p['CdA'], p['E'], p['hFW'], p['x'], s['ClA'], s['CdA'], s['CoP'], time.time() - t))

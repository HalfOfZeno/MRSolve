import sys, json, numpy as np, time; sys.path.insert(0,'/home/claude/aero_r4'); sys.path.insert(0,'/home/claude/aero2/r3map')
import fw4, mapgen as MG
fe = {int(e['ang'][1]): e for e in json.load(open('/home/claude/aero2/r3map/fw_pol_r3.json'))}; f1 = json.load(open('/home/claude/aero2/tc/fw_main_pol.json'))[0]
e2 = fw4.scale(fe[24], 1.25); e1 = fw4.scale(f1, 1.25)
po = fw4.Pol(e2); pc = fw4.Pol(e1); pc.cx = po.cx; pc.dz = po.dz     # r3 convention: main-only polar on the lattice chord
xle = -0.346 - po.cx
G = dict(ref=1, segs=[dict(name='c', pol=pc, xle=xle, low=0.090, y0=0.0, y1=0.2235, ns=10), dict(name='o', pol=po, xle=xle, low=0.090, y0=0.2235, y1=0.71, ns=20)],
         fences=[], ep=dict(y=0.71, x0=-0.839, x1=-0.344, zlo=0.089, zhi=0.335), foot=dict(x0=-0.829, x1=-0.344, w=0.030, z=0.089), xlow=-0.7386)
t=time.time(); W = fw4.Wing(G).setup(); r = W.solve(0.0); print('%.1fs'%(time.time()-t), {k: r[k] for k in ('ClA','CdA_p','CdA_i_trefftz','xcp_car','err')}, 'xcp rel', r['xcp_car']-xle)
print('r3: ClA 0.9911 CdA_p 0.0671 CdA_i 0.1515 xcp 0.2441')
t=time.time(); Ev = W.glaw(); print('%.1fs'%(time.time()-t), ' '.join('%.3f'%e for e in Ev))
print('r3: 3.417 2.892 2.669 2.414 2.203 2.035 1.862 1.693 1.600 1.526 1.432 1.362 1.267 1.206 1.134 1.094 1.048 1.029')

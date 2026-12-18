import sys, json, numpy as np; sys.path.insert(0,'/home/claude/aero_r4')
import cand as C, fw4, vlm
E={e['tag']+'%+d'%e['dflap']:e for e in json.load(open('pol_a.json'))}
G=C.make(E['A+0'])
def ev(G, hcs=(0.1,0.15,0.3)):
    W=fw4.Wing(G); cx=G['segs'][G['ref']]['pol'].cx
    def Lf(h):
        P, strip, _ = W.panels('flat', h); d = np.zeros(len(P)); d[strip >= 0] = np.radians(3.0); return -vlm.solve(P, True, dinc=-d)['Fz']
    L0=Lf(20*cx); return [round(Lf(hc*cx)/L0,3) for hc in hcs]
print('full', ev(G))
G2=dict(G); G2['fences']=[]; print('nofence', ev(G2))
G3=dict(G2); G3['foot']=None; print('nofoot', ev(G3))
G4=dict(G3); G4['segs']=[G['segs'][1]]; G4['ref']=0; print('outboard only', ev(G4))
G5=dict(G4); G5['segs']=[dict(G['segs'][1], y0=0.0)]; print('outboard full span', ev(G5))

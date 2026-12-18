import sys, json, numpy as np
sys.path.insert(0,'/home/claude/susp/arb/v2'); sys.path.insert(0,'/home/claude/susp/uprights/tro')
import arbcore as C, tromodel as tm
from scipy.spatial import cKDTree
P=tm.P; TRO=P(-86.819,553.334,345.328); R0,o0=tm.frame(tm.LBJ,tm.UBJ,TRO); wcl=R0@(tm.WC0-o0)
selF=json.load(open('/home/claude/susp/arb/v2/sel_F.json')); NM=['Bx','Bz','Yb','gam','La','psi','rp','sx']; gF=C.geom_bar('F',dict(zip(NM,selF['x'])))
HX5=dict(head_r=1.150*25.4/2,ball_half=0.813*25.4/2)   # HXAM-5T inner [S SUS_007]; tie-rod tube r1 as r1c (envelope r 8 [A])
best={}; worst=(1e9,None); npose=0
for s in np.linspace(-27,27,7):
    xg=np.array([0,*TRO])
    for tl in np.radians(np.linspace(-7,8,31)):
        x,ok,L,TI=tm.solve_pose(TRO,tl,s,xg)
        if not ok: continue
        xg=x; U=tm.rot(tm.UBJ,tm.UFA,tm.aU,x[0]); Rm,o=tm.frame(L,U,x[1:]); dz=(o+Rm.T@wcl)[2]-tm.WC0[2]
        if dz<-25.05 or dz>32.75: continue
        TO=x[1:]; tie=np.vstack([C.cyl(TI,TO,8.0),C.cyl(TI-P(0,1,0)*HX5['ball_half'],TI+P(0,1,0)*HX5['ball_half'],HX5['head_r'],2.0)])
        arb=np.vstack(list(C.parts('F',gF,dz).values())+list(C.bar_pts(gF).values()))
        d=cKDTree(C.fold(arb)).query(C.fold(tie))[0].min()
        npose+=1
        if d<worst[0]: worst=(float(d),dict(rack=float(s),dz=float(dz)))
print(npose,json.dumps(dict(min_ARBF_to_tierod=worst)))
json.dump(dict(min_ARBF_to_tierod=worst),open('arbF_vs_steer_r1d.json','w'))

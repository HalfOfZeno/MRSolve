"""Front T 2.6.4 swept clearance with the true static camber (upright r02a cambered bore): rim/tyre vs tie rod (r1d STEP), pushrod, pushrod mount, wishbones.
Wheel spin axis in the upright frame tilted by the static camber (left wheel: top inboard -> outboard axis tilts up)."""
import sys, json, math, numpy as np
exec(open('/home/claude/susp/s1e/base.py').read())
import pickle, os
c=corners['front']
cache='pts_front.pkl'
if os.path.exists(cache): PTS=pickle.load(open(cache,'rb'))
else:
    PTS={k:samples(*c[k]) for k in ['lower','upper','push','pmount','tierod']}
    sh=cq.importers.importStep('/home/claude/susp/steer_r1d/MR003_steering_r1d.step').solids().vals()
    PTS['tr_out']=samples('/home/claude/susp/steer_r1d/MR003_steering_r1d.step',[66]); PTS['tr_tube']=samples('/home/claude/susp/steer_r1d/MR003_steering_r1d.step',[63])
    pickle.dump(PTS,open(cache,'wb'))
def run(camber_deg=-3.0312,TO=None,rack=27.0,nr=9,ntl=61,tr_scale_out=1.0,verbose=False):
    TO0=c['TO'] if TO is None else np.asarray(TO,float)
    aL=c['LRA']-c['LFA']; aU=c['URA']-c['UFA']
    dLU=np.linalg.norm(c['UBJ']-c['LBJ']); dLT=np.linalg.norm(TO0-c['LBJ']); dUT=np.linalg.norm(TO0-c['UBJ']); dT=np.linalg.norm(TO0-c['TI'])
    R0,o0=frame(c['LBJ'],c['UBJ'],TO0); wcl=R0@(c['WC']-o0); cb=math.radians(-camber_deg)
    axl=R0@P(0,math.cos(cb),math.sin(cb))           # camber -3.03 -> axis (0, cos 3.03, +sin 3.03): top of the left wheel inboard
    lp0=c['PRI']-c['PRO']; worst={}; rows=[]
    trpts={k:PTS[k] for k in ('tr_tube','tr_out')}
    if TO is not None:   # tie-rod bodies re-mapped to the candidate TRO: tube stretched about TRI, outer rod end moved rigidly to the new TRO
        L0=c['TO']-c['TI']; Ln=TO0-c['TI']; M0=align(L0,Ln); e0=L0/np.linalg.norm(L0); sc=np.linalg.norm(Ln)/np.linalg.norm(L0)
        t=PTS['tr_tube']-c['TI']; t=t+np.outer((t@e0)*(sc-1),e0); trpts['tr_tube']=t@M0.T+c['TI']
        trpts['tr_out']=(PTS['tr_out']-c['TO'])@M0.T+TO0
    if tr_scale_out!=1.0:  # slimmer outer rod end: scale the head about its centre (TRO) normal to the link
        e=(TO0-c['TI']); e/=np.linalg.norm(e); v=trpts['tr_out']-TO0; a=v@e; trpts['tr_out']=TO0+np.outer(a,e)+(v-np.outer(a,e))*tr_scale_out
    for s in np.linspace(-rack,rack,nr):
        TI=c['TI']+P(0,s,0); xg=np.array([0.0,*TO0])
        for tl in np.radians(np.linspace(-7,8,ntl)):
            L=rot(c['LBJ'],c['LFA'],aL,tl)
            f=lambda x:[np.linalg.norm(rot(c['UBJ'],c['UFA'],aU,x[0])-L)-dLU,np.linalg.norm(x[1:]-L)-dLT,np.linalg.norm(x[1:]-rot(c['UBJ'],c['UFA'],aU,x[0]))-dUT,np.linalg.norm(x[1:]-TI)-dT]
            x,info,ier,_=fsolve(f,xg,xtol=1e-11,full_output=True)
            if ier!=1 or np.max(np.abs(f(x)))>1e-6: continue
            xg=x; tu=x[0]; UB=rot(c['UBJ'],c['UFA'],aU,tu); TOc=x[1:]
            Rm,o=frame(L,UB,TOc); WC=o+Rm.T@wcl; ax=Rm.T@axl; dz=WC[2]-c['WC'][2]
            if dz<-25.05 or dz>32.75: continue
            Ml=rotmat(aL,tl); Mu=rotmat(aU,tu)
            cur={'lower':(PTS['lower']-c['LFA'])@Ml.T+c['LFA'],'upper':(PTS['upper']-c['UFA'])@Mu.T+c['UFA'],'pmount':(PTS['pmount']-c['LFA'])@Ml.T+c['LFA']}
            Mt=align(TO0-c['TI'],TOc-TI)
            cur['tierod_tube']=(trpts['tr_tube']-c['TI'])@Mt.T+TI; cur['tierod_outer_rodend']=(trpts['tr_out']-c['TI'])@Mt.T+TI
            PRO=rot(c['PRO'],c['LFA'],aL,tl); Mp=align(lp0,c['PRI']-PRO); cur['push']=(PTS['push']-c['PRO'])@Mp.T+PRO
            for k,q in cur.items():
                d=wdist(q,WC,ax)
                for w in d:
                    m=float(d[w].min()); key=f'{k}-{w}'
                    if key not in worst or m<worst[key][0]: worst[key]=(round(m,2),round(float(s),1),round(float(dz),1))
    return worst
if __name__=='__main__':
    for cam in (0.0,-3.0312):
        w=run(cam); print('camber',cam); [print('   ',k,v) for k,v in sorted(w.items(),key=lambda t:t[1][0]) if 'rim' in k]
        json.dump(w,open(f'sweep_cam{cam}.json','w'),indent=1)

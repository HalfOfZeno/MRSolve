"""Front-left steering geometry evaluation for a candidate TRO (TRI fixed at r1c). Car frame, mm.
Metrics: T 2.6.4 clearance (tie rod + rod ends + upright clevis ears to the Keizer rim model), whole-car turning radius
(zero slip, outside-wheel turn centre on the rear axle line, FW r4 endplate corners + tyre edge), bump steer RMS over heave +-30,
Ackermann % at full rack, tie-rod angle to the rack axis, steering-arm length, rack-to-wheel ratio."""
import numpy as np, json, math, cadquery as cq, trimesh
from scipy.optimize import fsolve, brentq
from scipy.ndimage import distance_transform_edt, map_coordinates
from shapely.geometry import Polygon
from shapely import contains_xy
P=lambda *v: np.array(v,float)
HERE='/home/claude/susp/uprights/'
W=json.load(open(HERE+'wheels_r2.json')); RB=W['RB']; RIMW=W['RIMW']; FLH,FLT,SHELL=17.5,6.5,159.0
tyre=Polygon([(a,r) for a,r in W['profile']]).buffer(0)
rim=Polygon([(-RIMW/2-FLT,SHELL),(-RIMW/2-FLT,RB+FLH),(-RIMW/2,RB+FLH),(-RIMW/2,RB),(RIMW/2,RB),(RIMW/2,RB+FLH),(RIMW/2+FLT,RB+FLH),(RIMW/2+FLT,SHELL)]).union(Polygon([(-6,0),(6,0),(6,SHELL),(-6,SHELL)]))
h=0.25; A=np.arange(-170,170+h,h); R_=np.arange(0,290+h,h); AA,RR=np.meshgrid(A,R_,indexing='ij')
SDF={}
for k,g in {'rim':rim,'tyre':tyre}.items():
    m=contains_xy(g,AA,RR); SDF[k]=(distance_transform_edt(~m)-distance_transform_edt(m))*h
def wdist(pts,WC,ax,k):
    v=pts-WC; a=v@ax; r=np.linalg.norm(v-np.outer(a,ax),axis=1); ok=(np.abs(a)<169)&(r<289); d=np.full(len(pts),99.0)
    if ok.any(): d[ok]=map_coordinates(SDF[k],[(a[ok]-A[0])/h,(r[ok]-R_[0])/h],order=1)
    return d
def rot(p,o,a,t):
    a=a/np.linalg.norm(a); v=p-o; return o+v*np.cos(t)+np.cross(a,v)*np.sin(t)+a*(a@v)*(1-np.cos(t))
def rotmat(a,t):
    a=a/np.linalg.norm(a); K=np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]]); return np.eye(3)+np.sin(t)*K+(1-np.cos(t))*K@K
def align(u,v):
    u=u/np.linalg.norm(u); v=v/np.linalg.norm(v); c=np.cross(u,v); s=np.linalg.norm(c)
    return np.eye(3) if s<1e-12 else rotmat(c,math.atan2(s,u@v))
def frame(a,b,c):
    e1=(b-a)/np.linalg.norm(b-a); n=np.cross(e1,c-a); n/=np.linalg.norm(n); e2=np.cross(n,e1); return np.array([e1,e2,n]),a
LFA,LRA,UFA,URA=P(-203.4602,223.4750,177.7706),P(146.5868,227.6500,201.7557),P(-188.6503,223.4750,329.4826),P(146.7189,230.0116,356.4500)
LBJ,UBJ,TI0,WC0=P(-23.8375,562.4034,197.3786),P(-22.4385,535.8039,380.8320),P(-122.72,144.75,309.1408),P(0,625,255.832)
TRO_R1C=P(-104.8191,554.8337,340.3277); TRO_OLD_DS=P(-112.9153,548.7564,337.8929)
aL,aU=LRA-LFA,URA-UFA; RACK=33.84; WB=1550.0
FWC=[P(-941.0,733.0,0),P(-901.0,743.5,0)]       # FW r4 endplate outer front corners (left) [C from the r4 STEP bounds]
def _samples(step,idx,n=3000):
    sh=cq.importers.importStep(step).solids().vals(); out=[]
    for i in idx:
        vs,fs=sh[i].tessellate(0.3,0.3); m=trimesh.Trimesh(np.array([v.toTuple() for v in vs]),np.array(fs))
        out.append(np.vstack([m.vertices,trimesh.sample.sample_surface_even(m,n)[0]]))
    return out
import os, pickle
cache=HERE+'tro/samples.pkl'
if os.path.exists(cache): SM=pickle.load(open(cache,'rb'))
else:
    U='/mnt/user-data/uploads/MR003_CAD/'
    tube,rin,rout=_samples(U+'susp_r2/steering_issue/MR003_steering_r1c_rh.step',[66,67,68])
    ds=[s.mirror('XZ') for s in cq.importers.importStep(U+'uprights/MR003_upright_designspace_F_r1_rh.step').solids().vals()]
    ears=[]
    for i in (4,5):
        vs,fs=ds[i].tessellate(0.2,0.2); m=trimesh.Trimesh(np.array([v.toTuple() for v in vs]),np.array(fs)); ears.append(np.vstack([m.vertices,trimesh.sample.sample_surface_even(m,3000)[0]]))
    wb=_samples(U+'details/MR003_wishbones_r1_rh.step',[32,33,34,35,48,49],1500)
    SM=dict(tube=tube,rin=rin,rout=rout,ears=np.vstack(ears),lower=np.vstack(wb[:4]),upper=np.vstack(wb[4:]))
    pickle.dump(SM,open(cache,'wb'))
from scipy.spatial import cKDTree
def solve_pose(TRO,tl,s,xg):
    dLU=np.linalg.norm(UBJ-LBJ); dLT=np.linalg.norm(TRO-LBJ); dUT=np.linalg.norm(TRO-UBJ); dT=np.linalg.norm(TRO-TI0)
    L=rot(LBJ,LFA,aL,tl); TI=TI0+P(0,s,0)
    f=lambda x:[np.linalg.norm(rot(UBJ,UFA,aU,x[0])-L)-dLU,np.linalg.norm(x[1:]-L)-dLT,np.linalg.norm(x[1:]-rot(UBJ,UFA,aU,x[0]))-dUT,np.linalg.norm(x[1:]-TI)-dT]
    x,_,ier,_=fsolve(f,xg,xtol=1e-11,full_output=True)
    return x, ier==1 and max(abs(np.array(f(x))))<1e-6, L, TI
def evaluate(TRO,racks=None,tls=None,full=False):
    TRO=np.asarray(TRO,float)
    R0,o0=frame(LBJ,UBJ,TRO); wcl=R0@(WC0-o0); axl=R0@P(0,1,0)
    # tie-rod samples relative to the r1c link, re-mapped to this TRO
    L0=TRO_R1C-TI0; Ln=TRO-TI0; M0=align(L0,Ln); sc=np.linalg.norm(Ln)/np.linalg.norm(L0); e0=L0/np.linalg.norm(L0)
    tube=(SM['tube']-TI0); tube=tube+np.outer((tube@e0)*(sc-1),e0); tube=tube@M0.T          # stretched about TRI
    rin=(SM['rin']-TI0)@M0.T; rout=(SM['rout']-TRO_R1C)@M0.T                              # rel. TRI / TRO
    ears=SM['ears']+(TRO-TRO_OLD_DS)                                                            # frozen clevis ears moved to this TRO (fixed to the upright)
    ears_l=(R0@(ears-o0).T).T
    racks=np.linspace(-RACK,RACK,9) if racks is None else racks
    tls=np.radians(np.linspace(-7,8,31)) if tls is None else tls
    res=dict(tie_elev=0.0,tie_plan=0.0,clr_tie=99.0,clr_ear=99.0,ear_r=0.0,tie_ang=0.0,clr_tie_upper=99.0,clr_tie_lower=99.0,at=None)
    kdU=None; xg0=np.array([0.0,*TRO])
    toe={}; lock={}
    for s in racks:
        xg=xg0.copy()
        for tl in tls:
            x,ok,L,TI=solve_pose(TRO,tl,s,xg)
            if not ok: continue
            xg=x; U=rot(UBJ,UFA,aU,x[0]); TO=x[1:]; Rm,o=frame(L,U,TO); WC=o+Rm.T@wcl; ax=Rm.T@axl; dz=WC[2]-WC0[2]
            if dz<-25.05 or dz>32.75: continue
            M=align(TRO-TI0,TO-TI); e=(TO-TI)/np.linalg.norm(TO-TI)
            tr=np.vstack([tube@M.T*(np.linalg.norm(TO-TI)/np.linalg.norm(TRO-TI0))**0+TI, rin@M.T+TI, rout@M.T+TO])
            d=wdist(tr,WC,ax,'rim'); i=np.argmin(d)
            if d[i]<res['clr_tie']: res['clr_tie']=float(d[i]); res['at']=dict(rack=float(s),dz=float(dz),pt=tr[i].round(1).tolist())
            ang=math.degrees(math.acos(abs(e[1]))); res['tie_ang']=max(res['tie_ang'],ang); res['tie_elev']=max(res['tie_elev'],math.degrees(math.asin(abs(e[2])))); res['tie_plan']=max(res['tie_plan'],math.degrees(math.atan2(abs(e[0]),abs(e[1]))))
            if full:
                Ml=rotmat(aL,tl); Mu=rotmat(aU,x[0])
                lo=(SM['lower']-LFA)@Ml.T+LFA; up=(SM['upper']-UFA)@Mu.T+UFA
                res['clr_tie_upper']=min(res['clr_tie_upper'],float(cKDTree(up).query(tr)[0].min()))
                res['clr_tie_lower']=min(res['clr_tie_lower'],float(cKDTree(lo).query(tr)[0].min()))
    # ears: fixed to the upright -> static check in the wheel frame
    v=ears-WC0; a=v[:,1]; r=np.hypot(v[:,0],v[:,2]); res['ear_r']=float(r.max()); res['clr_ear']=float(wdist(ears,WC0,P(0,1,0),'rim').min())
    # ride-height steer curve, bump steer, Ackermann, turning radius
    def ride(s,dz_t=0.0):
        xg=xg0.copy()
        def g(tl):
            x,ok,L,TI=solve_pose(TRO,tl,s,xg); U=rot(UBJ,UFA,aU,x[0]); Rm,o=frame(L,U,x[1:]); return (o+Rm.T@wcl)[2]-WC0[2]-dz_t
        tl=brentq(g,-0.2,0.2,xtol=1e-10); x,ok,L,TI=solve_pose(TRO,tl,s,xg); U=rot(UBJ,UFA,aU,x[0]); Rm,o=frame(L,U,x[1:])
        WC=o+Rm.T@wcl; ax=Rm.T@axl; return WC,ax,math.degrees(math.atan2(ax[0],ax[1]))
    _,_,t0=ride(0.0)
    dzs=np.linspace(-30,30,13); bs=np.array([ride(0.0,z)[2]-t0 for z in dzs]); res['bump_rms']=float(np.sqrt(np.mean(bs**2))); res['toe_p30']=float(bs[-1])
    WCo,axo,do=ride(-RACK); WCi,axi,di=ride(RACK); do=abs(do-t0); di=abs(di-t0)
    res['outer_deg']=do; res['inner_deg']=di
    tw=2*625.0; ideal=math.degrees(math.atan(WB/(WB/math.tan(math.radians(do))-tw))); res['ack_pct']=100*(di-do)/(ideal-do)
    cp=WCo-P(0,0,255.832); t=(WB-cp[0])/axo[0]; O=cp+t*axo
    res['R_tyre_edge']=float(np.hypot(*(cp-O)[:2])+119.4); res['R_fw']=float(max(np.hypot(*(c-O)[:2]) for c in FWC)); res['turn_centre_Y']=float(O[1])
    # steering arm (perpendicular TRO to kingpin axis) and rack-to-wheel ratio near centre
    k=(UBJ-LBJ)/np.linalg.norm(UBJ-LBJ); v=TRO-LBJ; res['arm']=float(np.linalg.norm(v-(v@k)*k))
    res['ratio_deg_per_mm']=float((ride(1.0)[2]-ride(-1.0)[2])/2.0)
    res['tie_len']=float(np.linalg.norm(TRO-TI0))
    return res

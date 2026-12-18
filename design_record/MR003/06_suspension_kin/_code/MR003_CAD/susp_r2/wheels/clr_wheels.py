"""Swept clearance: Hoosier 43167 + Keizer 13x8 (wheels_r2) vs wishbones, tie rods / toe link, pushrods, FW endplates.
Front left with rack +-33.84 mm, both corners over the design travel -25...+32.7 mm. Left side; right is the mirror."""
import numpy as np, json, cadquery as cq, trimesh, math, sys
from scipy.optimize import fsolve
from scipy.ndimage import distance_transform_edt, map_coordinates
from shapely.geometry import Polygon
from shapely import contains_xy
P=lambda *v: np.array(v,float)
W=json.load(open('wheels_r2.json'))
IN=25.4; RB=W['RB']; RIMW=W['RIMW']; FLH=17.5; FLT=6.5; SHELL=159.0
tyre=Polygon([(a,r) for a,r in W['profile']]).buffer(0)
rim=Polygon([(-RIMW/2-FLT,SHELL),(-RIMW/2-FLT,RB+FLH),(-RIMW/2,RB+FLH),(-RIMW/2,RB),(RIMW/2,RB),(RIMW/2,RB+FLH),(RIMW/2+FLT,RB+FLH),(RIMW/2+FLT,SHELL)])
disc=Polygon([(-6,0),(6,0),(6,SHELL),(-6,SHELL)])
solid={'tyre':tyre,'rim':rim.union(disc)}
# signed-distance grids in (a, r): positive outside the solid, negative inside
h=0.25; A=np.arange(-170,170+h,h); R=np.arange(0,290+h,h); AA,RR=np.meshgrid(A,R,indexing='ij')
sdf={}
for k,g in solid.items():
    m=contains_xy(g,AA,RR)
    sdf[k]=(distance_transform_edt(~m)-distance_transform_edt(m))*h
def wdist(pts,WC,ax):
    v=pts-WC; a=v@ax; r=np.linalg.norm(v-np.outer(a,ax),axis=1)
    ok=(np.abs(a)<169)&(r<289)
    out={}
    for k in sdf:
        d=np.full(len(pts),99.0)
        if ok.any(): d[ok]=map_coordinates(sdf[k],[(a[ok]-A[0])/h,(r[ok]-R[0])/h],order=1)
        out[k]=d
    return out
def rot(p,o,a,t):
    a=a/np.linalg.norm(a); v=p-o; return o+v*np.cos(t)+np.cross(a,v)*np.sin(t)+a*(a@v)*(1-np.cos(t))
def rotmat(a,t):
    a=a/np.linalg.norm(a); K=np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]]); return np.eye(3)+np.sin(t)*K+(1-np.cos(t))*K@K
def align(u,v):   # rotation taking unit u to unit v
    u=u/np.linalg.norm(u); v=v/np.linalg.norm(v); c=np.cross(u,v); s=np.linalg.norm(c)
    if s<1e-12: return np.eye(3)
    return rotmat(c,math.atan2(s,u@v))
def frame(a,b,c):
    e1=(b-a)/np.linalg.norm(b-a); n=np.cross(e1,c-a); n/=np.linalg.norm(n); e2=np.cross(n,e1); return np.array([e1,e2,n]),a
def samples(step,idx,n=4000):
    sh=cq.importers.importStep(step).solids().vals(); out=[]
    for i in idx:
        vs,fs=sh[i].tessellate(0.3,0.3); m=trimesh.Trimesh(np.array([v.toTuple() for v in vs]),np.array(fs))
        out.append(np.vstack([m.vertices,trimesh.sample.sample_surface_even(m,n)[0]]))
    return np.vstack(out)
U='/mnt/user-data/uploads/MR003_CAD/'
WB=U+'details/MR003_wishbones_r1_rh.step'
corners={
 'front':dict(LFA=P(-203.4602,223.4750,177.7706),LRA=P(146.5868,227.6500,201.7557),UFA=P(-188.6503,223.4750,329.4826),URA=P(146.7189,230.0116,356.4500),
   LBJ=P(-23.8375,562.4034,197.3786),UBJ=P(-22.4385,535.8039,380.8320),TI=P(-122.7200,144.7500,309.1408),TO=P(-104.8191,554.8337,340.3277),
   WC=P(0,625,255.832),PRO=P(-70.8329,529.9470,192.3520),PRI=P(-266.2350,228.9930,372.7160),
   lower=(WB,[32,33,34,35]),upper=(WB,[48,49]),tierod=(U+'susp_r2/steering_issue/MR003_steering_r1c_rh.step',[66,67,68]),
   push=(U+'MR003_actuation_front_F05C_rh.step',[8,11]),pmount=(U+'MR003_actuation_front_F05C_rh.step',[9]),racks=np.linspace(-33.84,33.84,9)),
 'rear':dict(LFA=P(1414.4931,287.9750,193.6072),LRA=P(1689.2502,287.9750,159.8185),UFA=P(1386.5874,293.8750,314.3033),URA=P(1721.7534,293.8750,348.7971),
   LBJ=P(1490.0,541.0016,196.9173),UBJ=P(1490.0,515.0557,364.7602),TI=P(1668.3906,253.0,198.2957),TO=P(1618.4056,540.3665,219.9201),
   WC=P(1550,605,255.832),PRO=P(1550.0,531.0016,186.9173),PRI=P(1735.9889,334.9910,327.2202),
   lower=(WB,[40,41,42,43]),upper=(WB,[54,55]),tierod=None,
   push=(U+'MR003A_release/MR003A_SUS_003_RearActuationRR5.step',[16]),pmount=(U+'MR003A_release/MR003A_SUS_003_RearActuationRR5.step',[17]),racks=[0.0])}
def toe_link_pts(TI,TO,n=60):   # rear toe link not in a STEP: 15.875 OD tube [A] + 28 mm rod-end housing at TLO [A]
    d=(TO-TI)/np.linalg.norm(TO-TI); e=np.cross(d,[0,0,1]); e/=np.linalg.norm(e); f=np.cross(d,e); pts=[]
    for s in np.linspace(0,1,n):
        c=TI+(TO-TI)*s; rr=7.94 if s<0.93 else 14.0
        for t in np.linspace(0,2*np.pi,24,endpoint=False): pts.append(c+rr*(np.cos(t)*e+np.sin(t)*f))
    return np.array(pts)
res={}
for cn,c in corners.items():
    aL=c['LRA']-c['LFA']; aU=c['URA']-c['UFA']
    dLU=np.linalg.norm(c['UBJ']-c['LBJ']); dLT=np.linalg.norm(c['TO']-c['LBJ']); dUT=np.linalg.norm(c['TO']-c['UBJ']); dT=np.linalg.norm(c['TO']-c['TI'])
    R0,o0=frame(c['LBJ'],c['UBJ'],c['TO']); wcl=R0@(c['WC']-o0); axl=R0@P(0,1,0)
    pts={k:samples(*c[k]) for k in ['lower','upper','push','pmount']}
    pts['tierod']=samples(*c['tierod']) if c['tierod'] else toe_link_pts(c['TI'],c['TO'])
    lp0=c['PRI']-c['PRO']
    worst={}; table=[]; xg=np.array([0.0,*c['TO']])
    for s in c['racks']:
        TI=c['TI']+P(0,s,0)
        for tl in np.radians(np.linspace(-7,8,61)):
            L=rot(c['LBJ'],c['LFA'],aL,tl)
            f=lambda x:[np.linalg.norm(rot(c['UBJ'],c['UFA'],aU,x[0])-L)-dLU,np.linalg.norm(x[1:]-L)-dLT,np.linalg.norm(x[1:]-rot(c['UBJ'],c['UFA'],aU,x[0]))-dUT,np.linalg.norm(x[1:]-TI)-dT]
            x,info,ier,_=fsolve(f,xg,xtol=1e-11,full_output=True)
            if ier!=1 or np.max(np.abs(f(x)))>1e-6: continue
            xg=x; tu=x[0]; UB=rot(c['UBJ'],c['UFA'],aU,tu); TO=x[1:]
            Rm,o=frame(L,UB,TO); WC=o+Rm.T@wcl; ax=Rm.T@axl
            dz=WC[2]-c['WC'][2]
            if dz<-25.05 or dz>32.75: continue
            steer=math.degrees(math.atan2(ax[0],ax[1]))
            # bodies to the current pose
            Ml=rotmat(aL,tl); Mu=rotmat(aU,tu)
            cur={'lower':(pts['lower']-c['LFA'])@Ml.T+c['LFA'],'upper':(pts['upper']-c['UFA'])@Mu.T+c['UFA'],
                 'pmount':(pts['pmount']-c['LFA'])@Ml.T+c['LFA']}
            Mt=align(c['TO']-c['TI'],TO-TI); cur['tierod']=(pts['tierod']-c['TI'])@Mt.T+TI
            PRO=rot(c['PRO'],c['LFA'],aL,tl); Mp=align(lp0,c['PRI']-PRO); cur['push']=(pts['push']-c['PRO'])@Mp.T+PRO
            row=dict(rack=round(float(s),2),dz=round(float(dz),2),steer_deg=round(steer,2))
            for k,q in cur.items():
                d=wdist(q,WC,ax)
                for w in d:
                    m=float(d[w].min()); key=f'{k}-{w}'; row[key]=round(m,2)
                    if key not in worst or m<worst[key][0]: worst[key]=(round(m,2),row['rack'],row['dz'],row['steer_deg'])
            table.append(row)
    res[cn]=dict(worst=worst,n_poses=len(table))
    import csv
    with open(f'clr_{cn}_sweep.csv','w',newline='') as fh:
        w=csv.DictWriter(fh,fieldnames=list(table[0].keys())); w.writeheader(); w.writerows(table)
    print(cn,len(table),'poses'); [print('  ',k,v) for k,v in sorted(worst.items(),key=lambda t:t[1][0])]
    sys.stdout.flush()
json.dump(res,open('clr_wheels.json','w'),indent=1)

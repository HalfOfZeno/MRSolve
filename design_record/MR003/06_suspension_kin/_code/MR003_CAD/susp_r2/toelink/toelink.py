"""MR003 rear toe link r01 (HXAM-4T both ends, 5/8 in 4130 tube, jam nuts T 10.2.6): kinematics, rod-end pins/misalignment, swept clearance, CAD."""
import sys, json, math, numpy as np, cadquery as cq, pickle, csv
sys.path.insert(0,'/home/claude/susp/arb/v2'); sys.path.insert(0,'/home/claude/susp/uprights/tro')
import arbcore as C, arbcad as AC, tromodel as tm
from scipy.optimize import fsolve
from scipy.spatial import cKDTree
P=lambda *v: np.array(v,float); un=lambda v: v/np.linalg.norm(v)
g={}; exec(open('/home/claude/susp/kin.py').read().split('sols=[]')[0],g)
TLI,TLO0,WC0,LFA,aL,UFA,aU=g['TLI'],g['TLO0'],g['WC0'],g['LFA'],g['aL'],g['UFA'],g['aU']
R0,o0=g['R0'],g['o0']
poses=[]; xg=np.array([0.0,*TLO0])
for tl in np.r_[np.radians(np.linspace(0,9,46)),np.radians(np.linspace(0,-9,46))]:
    if tl==0: xg=np.array([0.0,*TLO0])
    L,f=g['pose'](tl); x=fsolve(f,xg,xtol=1e-12); xg=x; U=C.rot(g['UBJ0'],UFA,aU,x[0]); T=x[1:4]
    M,o=g['frame'](L,U,T); WC=o+M.T@(R0@(WC0-o0)); dz=WC[2]-WC0[2]
    if -25.05<=dz<=32.75: poses.append(dict(dz=dz,tl=tl,tu=x[0],Rg=M.T@R0,o=o,WC=WC,T=T,ax=M.T@(R0@P(0,1,0))))
poses.sort(key=lambda p:p['dz']); i0=int(np.argmin([abs(p['dz']) for p in poses]))
Lv=[un(p['T']-TLI) for p in poses]; L0=Lv[i0]
# best pins: inner fixed, outer fixed to the upright; scan the angle in the plane normal to the link at ride
e1=un(np.cross(L0,[0,0,1.0])); e2=np.cross(L0,e1)
def mis_in(p0): return max(math.degrees(math.asin(min(1,abs(p0@L)))) for L in Lv)
def mis_out(p0): return max(math.degrees(math.asin(min(1,abs((pp['Rg']@p0)@L)))) for pp,L in zip(poses,Lv))
angs=np.radians(np.arange(0,180,1.0))
pi=min(([math.cos(a)*e1+math.sin(a)*e2 for a in angs]),key=mis_in); po=min(([math.cos(a)*e1+math.sin(a)*e2 for a in angs]),key=mis_out)
res=dict(TLI=TLI.tolist(),TLO=TLO0.tolist(),length=float(np.linalg.norm(TLO0-TLI)),pin_inner=pi.tolist(),pin_outer=po.tolist(),mis_inner_max=mis_in(pi),mis_outer_max=mis_out(po),
         mis_outer_if_pin_carZ=mis_out(un(P(0,0,1)-(P(0,0,1)@L0)*L0)),dz_range=[poses[0]['dz'],poses[-1]['dz']])
print(json.dumps(res,indent=0)[:900])
# --- toe-link solids at ride (left)
def link_solids(Pi,Po,pin_i,pin_o):
    d=AC.drop_link(Pi,Po,pin_i,pin_o,tube_od=15.875,tube_w=0.058*25.4); return d
LK=link_solids(TLI,TLO0,pi,po)
# sample link at ride in the link frame for sweeping
def samp(s,n=4000):
    import trimesh
    vs,fs=s.tessellate(0.3,0.3); m=trimesh.Trimesh(np.array([v.toTuple() for v in vs]),np.array(fs)); return np.vstack([m.vertices,trimesh.sample.sample_surface_even(m,n)[0]])
lk_pts={n:samp(s) for n,s in LK.items()}
# --- obstacles
U='/mnt/user-data/uploads/MR003_CAD/'; REL='/mnt/attach/outputs/MR003A_release_step/'
dt=cq.importers.importStep(REL+'MR003A_DRV_002_DrivetrainNewChain.step').solids().vals()
shaft=samp(dt[6],8000); cvi=samp(dt[7],4000); cvo=samp(dt[8],4000)
ci=np.array(dt[7].BoundingBox().center.toTuple()); co=np.array(dt[8].BoundingBox().center.toTuple())
wbs=cq.importers.importStep(U+'MR003A_release/MR003A_SUS_002_WishbonesTabNormal.step').solids().vals()
lower=np.vstack([samp(wbs[i],3000) for i in (40,41,42,43)]); upper=np.vstack([samp(wbs[i],3000) for i in (54,55)])
co_loc=R0@(co-o0)
ARB=json.load(open('/mnt/user-data/outputs/MR003_susp_r2/arb/MR003-SUS-ARB-results-r01a.json'))
selR=json.load(open('/home/claude/susp/arb/v2/sel_R.json')); NM=['Bx','Bz','Yb','gam','La','psi','rp','sx']; gR=C.geom_bar('R',dict(zip(NM,selR['x'])))
out={}; rows=[]
for p in poses:
    T=p['T']; L=un(T-TLI); M=C.align(L0,L)
    pts={n:(v-TLI)@M.T+TLI for n,v in lk_pts.items()}; allp=np.vstack(list(pts.values()))
    # half shaft: inner CV fixed, outer CV with the upright, shaft aligned ci -> co(z)
    co_z=p['o']+p['Rg']@(R0.T@co_loc) if False else p['o']+ (p['Rg']@(co-o0))
    Ms=C.align(co-ci,co_z-ci); sh=(shaft-ci)@Ms.T+ci; cvo_z=(cvo-o0)@p['Rg'].T+p['o']
    lo=(lower-LFA)@C.rotm(aL,p['tl']).T+LFA; up=(upper-UFA)@C.rotm(aU,p['tu']).T+UFA
    arbp=np.vstack(list(C.parts('R',gR,p['dz']).values())+list(C.bar_pts(gR).values()))
    d=dict(half_shaft=cKDTree(np.vstack([sh,cvi,cvo_z])).query(allp)[0].min(),lower_wishbone=cKDTree(lo).query(allp)[0].min(),upper_wishbone=cKDTree(up).query(allp)[0].min(),
           arb_rear_r01a=cKDTree(arbp).query(allp)[0].min(),rim=float(tm.wdist(allp,p['WC'],p['ax'],'rim').min()),tyre=float(tm.wdist(allp,p['WC'],p['ax'],'tyre').min()))
    rows.append(dict(dz=p['dz'],**{k:float(v) for k,v in d.items()}))
    for k,v in d.items():
        if k not in out or v<out[k][0]: out[k]=(round(float(v),2),round(p['dz'],2))
res['clearance_min']=out; print(json.dumps(out))
json.dump(dict(res=res,rows=rows),open('toelink_r01.json','w'),indent=1)
# CAD out
OUT='/mnt/user-data/outputs/MR003_susp_r2/toelink/'; import os; os.makedirs(OUT,exist_ok=True)
sh=[]; 
for s in LK.values(): sh+=[s,s.mirror('XZ')]
bolts=[AC.cylinder(TLI-pi*14,TLI+pi*14,AC.RE['bore']/2),AC.cylinder(TLO0-po*14,TLO0+po*14,AC.RE['bore']/2)]; sh+=bolts+[b.mirror('XZ') for b in bolts]
c=cq.Compound.makeCompound(sh)
cq.exporters.export(cq.Workplane().add(c),OUT+'MR003-SUS-TOELINK-CAD-r01.step'); cq.exporters.export(cq.Workplane().add(c.mirror('XZ')),OUT+'MR003-SUS-TOELINK-CAD-r01_SW.step')
from OCP.BRepGProp import BRepGProp; from OCP.GProp import GProp_GProps
def vol(s): q=GProp_GProps(); BRepGProp.VolumeProperties_s(s.wrapped,q); return q.Mass()
print('mass per link g %.1f'%(sum(vol(s) for s in LK.values())*7.85e-3))

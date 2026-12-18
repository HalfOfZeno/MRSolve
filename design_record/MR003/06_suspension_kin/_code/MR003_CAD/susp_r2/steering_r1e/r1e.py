import cadquery as cq, numpy as np, pickle, sys
sys.path.insert(0,'/home/claude/susp/arb/v2'); import arbcad as AC
src='/home/claude/susp/steer_r1d/MR003_steering_r1d.step'; ss=cq.importers.importStep(src).solids().vals()
TRI=np.array([-122.72,144.75,309.1408]); TRO=np.array([-86.819,553.334,345.328])
def tube_idx(sg):
    for i,s in enumerate(ss):
        b=s.BoundingBox()
        if abs(s.Volume()-14053)<300 and np.sign(b.ymin+b.ymax)==sg: return i
out=list(ss); new_parts=[]
for sg in (1,-1):
    i=tube_idx(sg); m=np.array([1,sg,1.0]); tri,tro=TRI*m,TRO*m; e=(tro-tri)/np.linalg.norm(tro-tri)
    v=np.array([p.toTuple() for p in ss[i].Vertices()]); sa=(v-tri)@e; L=np.linalg.norm(tro-tri)
    a_in=tri+e*sa.min(); a_out=tro-e*70.0
    tube=AC.tube(a_in,a_out,15.875/2,15.875/2-0.889)
    fit=AC.cylinder(tro-e*70.0,tro-e*38.0,12.7/2).cut(AC.cylinder(tro-e*55.0,tro-e*37.0,6.8/2))      # 4130 neck fitting, M8 tapped 18 deep [A]
    plug=AC.cylinder(tro-e*80.0,tro-e*70.0,15.875/2-0.889)                                          # spigot welded into the tube end
    out[i]=tube; new_parts+=[fit.fuse(plug)]
c=cq.Compound.makeCompound(out+new_parts)
O='/mnt/user-data/outputs/MR003_susp_r2/steering_r1e/'; import os; os.makedirs(O,exist_ok=True)
cq.exporters.export(cq.Workplane().add(c),O+'MR003-SUS-STEER-CAD-r1e.step'); cq.exporters.export(cq.Workplane().add(c.mirror('XZ')),O+'MR003-SUS-STEER-CAD-r1e_SW.step')
import trimesh
def samp(s,n=8000):
    vs,fs=s.tessellate(0.3,0.3); mm=trimesh.Trimesh(np.array([v.toTuple() for v in vs]),np.array(fs)); return np.vstack([mm.vertices,trimesh.sample.sample_surface_even(mm,n)[0]])
iL=tube_idx(1); pickle.dump(np.vstack([samp(out[iL]),samp(new_parts[0],4000)]),open('tube_r1e.pkl','wb')); print('ok')

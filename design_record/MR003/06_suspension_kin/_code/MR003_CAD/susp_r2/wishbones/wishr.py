"""Rear lower wishbone pushrod mount moved from the R05B point to RR5 RPRO (rigid move of the pushrod eye by d = RR5 - R05B)."""
import cadquery as cq, numpy as np, json, sys
sys.path.insert(0,'/home/claude/susp/arb/v2'); import arbcad as AC
from OCP.BRepGProp import BRepGProp; from OCP.GProp import GProp_GProps
def vol(s): q=GProp_GProps(); BRepGProp.VolumeProperties_s(s.wrapped,q); return q.Mass()
U='/mnt/user-data/uploads/MR003_CAD/MR003A_release/MR003A_SUS_002_WishbonesTabNormal.step'
ss=cq.importers.importStep(U).solids().vals()
OLD=np.array([1550.0,525.3942,186.9409]); NEW=np.array([1550.0,531.0016,186.9173])     # [S] skeleton r6.3g6 RPRO_L (R05B) / RR5 issue CSV RPRO_L
def find_hole(s,P0):
    best=None
    for f in s.Faces():
        if f.geomType()!='CYLINDER': continue
        c=f._geomAdaptor().Cylinder(); a=c.Axis().Direction(); l=c.Location(); ax=np.array([a.X(),a.Y(),a.Z()]); lo=np.array([l.X(),l.Y(),l.Z()])
        v=P0-lo; dperp=np.linalg.norm(v-(v@ax)*ax)
        if c.Radius()<5 and np.linalg.norm(v)<40 and (best is None or dperp<best[0]): best=(dperp,ax,lo+(v@ax)*ax,c.Radius())
    return best
out=list(ss); info={}
for idx,sgn in ((40,1),(12,-1)):
    s=ss[idx]; m=np.array([1,sgn,1.0]); P0=OLD*m; d=(NEW-OLD)*m
    dp,ax,pc,r=find_hole(s,P0)
    E=s.intersect(AC.cylinder(pc-ax*16,pc+ax*16,14.0))
    new=s.fuse(E.translate(cq.Vector(*(d/2)))).fuse(E.translate(cq.Vector(*d)))
    new=new.cut(AC.cylinder(pc+d-ax*25,pc+d+ax*25,r)).clean()
    chk=find_hole(new,P0+d)
    info[idx]=dict(hole_axis=ax.tolist(),old_pin_centre=pc.tolist(),new_pin_centre=(pc+d).tolist(),hole_r=r,offset_old_hole_to_point=dp,eye_vol=vol(E),vol_old=vol(s),vol_new=vol(new),newhole_offset=chk[0])
    out[idx]=new
print(json.dumps(info,indent=0))
OUT='/mnt/user-data/outputs/MR003_susp_r2/wishbones/'; import os; os.makedirs(OUT,exist_ok=True)
c=cq.Compound.makeCompound(out)
cq.exporters.export(cq.Workplane().add(c),OUT+'MR003-SUS-WISHR-CAD-r02.step'); cq.exporters.export(cq.Workplane().add(c.mirror('XZ')),OUT+'MR003-SUS-WISHR-CAD-r02_SW.step')
json.dump(info,open(OUT+'wishr_r02_change.json','w'),indent=1)

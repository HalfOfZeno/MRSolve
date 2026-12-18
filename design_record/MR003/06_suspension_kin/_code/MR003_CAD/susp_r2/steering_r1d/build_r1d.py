"""Steering r1d (22 Nov 2026): r1c + TRO moved on the upright (r1c + (18.0, -1.5, 5.0) mm, lead-accepted option a), rack not moved,
positive rack stops +-27.0 mm, inner (rack-end) rod end -> Timken/Aurora HXAM-5T high-misalignment (22 deg max [S]).
Reads the r1c _rh assembly, rebuilds the tie rods, writes r1d _rh + car frame."""
import cadquery as cq, numpy as np, math
V=cq.Vector
src='/mnt/user-data/uploads/MR003_CAD/susp_r2/steering_issue/MR003_steering_r1c_rh.step'
A=cq.Assembly.importStep(src)
TRI=np.array([-122.72,144.75,309.1408]); TRO_OLD=np.array([-104.8191,554.8337,340.3277]); TRO_NEW=np.array([-86.8191,553.3337,345.3277])
def shp(ch):
    s=ch.obj if isinstance(ch.obj,cq.Shape) else cq.Workplane().add(ch.obj).val() if ch.obj is not None else None
    if s is None and ch.shapes: s=ch.shapes[0] if len(ch.shapes)==1 else cq.Compound.makeCompound(ch.shapes)
    return s.moved(ch.loc) if ch.loc is not None else s
def rotmat(a,t):
    a=a/np.linalg.norm(a); K=np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]]); return np.eye(3)+np.sin(t)*K+(1-np.cos(t))*K@K
def align(u,v):
    u=u/np.linalg.norm(u); v=v/np.linalg.norm(v); c=np.cross(u,v); s=np.linalg.norm(c); return np.eye(3) if s<1e-12 else rotmat(c,math.atan2(s,u@v))
def rigid(s,R,o_from,o_to):
    from OCP.gp import gp_Trsf
    T=gp_Trsf(); t=o_to-R@o_from
    T.SetValues(*R[0],t[0],*R[1],t[1],*R[2],t[2]); return s.transformShape(T) if False else cq.Shape.cast(__import__('OCP.BRepBuilderAPI',fromlist=['BRepBuilderAPI_Transform']).BRepBuilderAPI_Transform(s.wrapped,T,True).Shape())
def hxam5t(c,e):
    """Timken/Aurora HXAM-5T simplified [S Pegasus 3064 sheet]: head OD 1.150 in, head thickness 0.355 in, ball width 0.813 in, bore 0.3125 in; 7/16-20 shank."""
    IN=25.4; e=e/np.linalg.norm(e); z=np.array([0,0,1.0]); n=np.cross(e,z); n/=np.linalg.norm(n)   # pin axis ~ vertical
    pin=np.cross(n,e); pin/=np.linalg.norm(pin)
    head=cq.Solid.makeCylinder(1.150*IN/2,0.355*IN,V(*(c-pin*0.355*IN/2)),V(*pin))
    ball=cq.Solid.makeSphere(0.70*IN/2).intersect(cq.Solid.makeBox(40,40,0.813*IN,V(-20,-20,-0.813*IN/2)))
    ball=ball.cut(cq.Solid.makeCylinder(0.3125*IN/2,40,V(0,0,-20),V(0,0,1)))
    R=align(np.array([0,0,1.0]),pin); ball=rigid(ball,R,np.zeros(3),c)
    shank=cq.Solid.makeCylinder(0.4375*IN/2,32,V(*(c+e*(1.150*IN/2-2))),V(*e))
    return head.fuse(shank).cut(cq.Solid.makeCylinder(0.70*IN/2+0.3,0.355*IN+2,V(*(c-pin*(0.355*IN/2+1))),V(*pin))).fuse(ball).clean()
out=cq.Assembly(name='MR003_steering_r1d_rh'); rep=[]
kids={ch.name:ch for ch in A.children}
for ch in A.children:
    s=shp(ch); nm=ch.name; col=ch.color
    if 'tierod' not in nm:
        out.add(s,name=nm.replace('r1c','r1c'),color=col); continue
    bb=s.BoundingBox(); sgn=1 if (bb.ymin+bb.ymax)>0 else -1
    tri=TRI*[1,sgn,1]; told=TRO_OLD*[1,sgn,1]; tnew=TRO_NEW*[1,sgn,1]
    eo=(told-tri)/np.linalg.norm(told-tri); en=(tnew-tri)/np.linalg.norm(tnew-tri); R=align(eo,en)
    if 'rodend_out' in nm:
        s2=rigid(s,R,told,tnew); out.add(s2,name=nm,color=col)
    elif 'rodend_in' in nm:
        out.add(hxam5t(tri,en),name=nm.replace('rodend_in','rodend_in_HXAM5T'),color=col)
    elif 'tube' in nm:
        v=np.array([p.toTuple() for p in s.Vertices()]); sa=(v-tri)@eo; s0,s1=sa.min(),sa.max(); Lo=np.linalg.norm(told-tri); Ln=np.linalg.norm(tnew-tri)
        a0=tri+en*s0; a1=tnew-en*(Lo-s1)
        tube=cq.Solid.makeCylinder(15.875/2,np.linalg.norm(a1-a0),V(*a0),V(*en)).cut(cq.Solid.makeCylinder(15.875/2-0.889,np.linalg.norm(a1-a0),V(*a0),V(*en)))
        out.add(tube,name=nm,color=col); rep.append((nm,sgn,round(s1-s0,2),round(np.linalg.norm(a1-a0),2),round(Ln,3)))
print(rep)
out.save('MR003_steering_r1d_rh.step')
car=cq.Assembly(name='MR003_steering_r1d')
for ch in out.children: car.add(shp(ch).mirror('XZ'),name=ch.name[:-3] if ch.name.endswith('_rh') else ch.name,color=ch.color)
car.save('MR003_steering_r1d.step'); print('saved')

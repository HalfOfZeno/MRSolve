"""MR003 wheel/tyre re-model r2 (22 Nov 2026): Hoosier 20.0x7.5-13 (43167) on Keizer 13x8.
[S] Hoosier product bulletin 13 Aug 2025: OD 20.6 in, tread 8.0 in, section 9.4 in, measured on 13x8.
Car frame X rearward, Y left, Z up, mm. Wheel centres from the r6.3e skeleton (FWC/RWC, Z = loaded radius 255.832)."""
import cadquery as cq, numpy as np, json, math
IN=25.4
OD,TREAD,SECT=20.6*IN,8.0*IN,9.4*IN; RO=OD/2
RB=13*IN/2            # bead seat radius 165.1 [S nominal 13 in]
RIMW=8*IN             # inner flange-to-flange width 203.2 [S 13x8]
FLH=17.5              # J flange height [A, ETRTO J]
FLT=6.5               # flange thickness [A]
SHELL_IN=159.0        # Keizer shell inner radius [S uprights r1 design space: brake-clearance r 154 = 5 mm inside the shell]
R_MW=RB+0.50*(RO-RB)  # max section width radius [A]
SAG=6.6               # crown drop at the tread edge [A] -> crown radius
Rc=((TREAD/2)**2+SAG**2)/(2*SAG)
def tyre_profile():
    a=TREAD/2; h=SECT/2-1.5   # -1.5: spline overshoot so the max width lands on 238.8 [C]
    # bead hugs the J flange (inner face a, flange top RB+FLH, flange outer a+FLT), then bulges to max width at R_MW
    side=[(a,RB),(a+0.3,RB+FLH-5),(a+FLT+1.5,RB+FLH+2.5),(a+FLT+9,RB+31),(h-1.2,R_MW-12),(h,R_MW),(h-1.5,R_MW+18),(h-8,RO-SAG-22),(a+6,RO-SAG-4),(a,RO-SAG)]
    xs=np.linspace(a,-a,25)
    crown=[(x, RO-Rc+math.sqrt(Rc**2-x**2)) for x in xs]
    left=[(-y,r) for y,r in side[::-1]]
    return side+crown[1:-1]+left
def solid_wheel(wc):
    x0,y0,z0=wc
    pts=tyre_profile()   # (axial a, radius r); local XY: X = radius, Y = axial, revolved about local Y (= car Y)
    prof=cq.Workplane('XY').moveTo(pts[0][1],pts[0][0]).spline([(r,a) for a,r in pts[1:]],includeCurrent=True).close()
    tyre=prof.revolve(360,(0,0,0),(0,1,0)).val()
    rimprof=[(SHELL_IN,-RIMW/2-FLT),(RB+FLH,-RIMW/2-FLT),(RB+FLH,-RIMW/2),(RB,-RIMW/2),(RB,RIMW/2),(RB+FLH,RIMW/2),(RB+FLH,RIMW/2+FLT),(SHELL_IN,RIMW/2+FLT),(SHELL_IN,6),(0,6),(0,-6),(SHELL_IN,-6)]
    rim=cq.Workplane('XY').polyline(rimprof).close().revolve(360,(0,0,0),(0,1,0)).val()
    rim=rim.cut(cq.Solid.makeCylinder(28.55,20,cq.Vector(0,-10,0),cq.Vector(0,1,0)))
    for k in range(4):
        t=math.radians(45+90*k); rim=rim.cut(cq.Solid.makeCylinder(7.0,20,cq.Vector(50*math.cos(t),-10,50*math.sin(t)),cq.Vector(0,1,0)))
    mv=cq.Location(cq.Vector(x0,y0,z0))
    tyre=tyre.moved(mv); rim=rim.moved(mv)
    tyre=tyre.cut(cq.Solid.makeBox(1400,400,100,cq.Vector(x0-700,y0-200,-100)))   # loaded flat at Z 0
    return tyre,rim
WC={'FL':(0.0,625.0,255.832),'FR':(0.0,-625.0,255.832),'RL':(1550.0,605.0,255.832),'RR':(1550.0,-605.0,255.832)}
asm=cq.Assembly(name='MR003A_SUS_005_WheelsHoosier43167Keizer8'); asr=cq.Assembly(name='MR003A_SUS_005_WheelsHoosier43167Keizer8_rh')
rep={}
for w,c in WC.items():
    t,r=solid_wheel(c)
    asm.add(t,name=f'TYRE_{w}_Hoosier_20.0x7.5-13_43167',color=cq.Color(0.03,0.03,0.03)); asm.add(r,name=f'RIM_{w}_Keizer_13x8_closed',color=cq.Color(0.08,0.08,0.09))
    asr.add(t.mirror('XZ'),name=f'TYRE_{w}_Hoosier_20.0x7.5-13_43167_rh',color=cq.Color(0.03,0.03,0.03)); asr.add(r.mirror('XZ'),name=f'RIM_{w}_Keizer_13x8_closed_rh',color=cq.Color(0.08,0.08,0.09))
    bt=t.BoundingBox(); rep[w]=dict(tyre_valid=t.isValid(),rim_valid=r.isValid(),tyre_vol_L=round(t.Volume()/1e6,2),
        y=[round(bt.ymin,1),round(bt.ymax,1)],x=[round(bt.xmin,1),round(bt.xmax,1)],z=[round(bt.zmin,1),round(bt.zmax,1)])
    print(w,rep[w],flush=True)
asm.save('MR003_wheels_r2.step'); asr.save('MR003_wheels_r2_rh.step')
json.dump(dict(OD=OD,TREAD=TREAD,SECT=SECT,RB=RB,RIMW=RIMW,R_MW=R_MW,crown_R=Rc,wheels=rep,profile=tyre_profile()),open('wheels_r2.json','w'),indent=1)
print('saved')

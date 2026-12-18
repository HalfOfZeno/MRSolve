"""Full-lock wheel angles and turning radius at rack +-30 (ride height), front left kinematics as clr_wheels.py; right = mirror."""
import numpy as np, math, json
from scipy.optimize import fsolve, brentq
P=lambda *v: np.array(v,float)
LFA,LRA,UFA,URA=P(-203.4602,223.4750,177.7706),P(146.5868,227.6500,201.7557),P(-188.6503,223.4750,329.4826),P(146.7189,230.0116,356.4500)
LBJ,UBJ,TI0,TO0,WC0=P(-23.8375,562.4034,197.3786),P(-22.4385,535.8039,380.8320),P(-122.72,144.75,309.1408),P(-104.8191,554.8337,340.3277),P(0,625,255.832)
def rot(p,o,a,t):
    a=a/np.linalg.norm(a); v=p-o; return o+v*np.cos(t)+np.cross(a,v)*np.sin(t)+a*(a@v)*(1-np.cos(t))
def frame(a,b,c):
    e1=(b-a)/np.linalg.norm(b-a); n=np.cross(e1,c-a); n/=np.linalg.norm(n); e2=np.cross(n,e1); return np.array([e1,e2,n]),a
aL,aU=LRA-LFA,URA-UFA; dLU=np.linalg.norm(UBJ-LBJ); dLT=np.linalg.norm(TO0-LBJ); dUT=np.linalg.norm(TO0-UBJ); dT=np.linalg.norm(TO0-TI0)
R0,o0=frame(LBJ,UBJ,TO0); wcl=R0@(WC0-o0); axl=R0@P(0,1,0); cpl=R0@(WC0-P(0,0,255.832)-o0)
def pose(tl,s,xg):
    L=rot(LBJ,LFA,aL,tl); TI=TI0+P(0,s,0)
    f=lambda x:[np.linalg.norm(rot(UBJ,UFA,aU,x[0])-L)-dLU,np.linalg.norm(x[1:]-L)-dLT,np.linalg.norm(x[1:]-rot(UBJ,UFA,aU,x[0]))-dUT,np.linalg.norm(x[1:]-TI)-dT]
    x=fsolve(f,xg,xtol=1e-12); U=rot(UBJ,UFA,aU,x[0]); R,o=frame(L,U,x[1:]); return o+R.T@wcl,R.T@axl,x
out={}
for s in [-30.0,0.0,30.0]:
    xg=np.array([0,*TO0])
    tl=brentq(lambda t: pose(t,s,xg)[0][2]-255.832,-0.1,0.1)
    WC,ax,_=pose(tl,s,xg); steer=math.degrees(math.atan2(ax[0],ax[1]))   # + = wheel front (−X) turned toward −Y... sign per atan2(ax_x, ax_y)
    CP=WC-P(0,0,255.832)
    out[s]=dict(steer_deg=steer,WC=WC.tolist(),ax=ax.tolist(),CP=CP.tolist())
toe0=out[0.0]['steer_deg']
L_WB=1550.0
# right turn: left wheel = outside at rack -30 (per sweep sign: rack -30 -> steer -21.1), right wheel = inside = mirror of left at rack +30
o_=out[-30.0]; i_=out[30.0]
d_out=abs(o_['steer_deg']); d_in=abs(i_['steer_deg'])
# turn centre for each wheel: line through its CP perpendicular to its heading (= along the projected axle), meet the rear axle line X = 1550
def centre(w,mirror=False):
    cp=np.array(w['CP']); ax=np.array(w['ax'])
    if mirror: cp=cp*[1,-1,1]; ax=ax*[1,-1,1]
    t=(L_WB-cp[0])/ax[0]; return cp+t*ax
Oo=centre(o_); Oi=centre(i_,mirror=True)
Ro=np.hypot(*(np.array(o_['CP'])-Oo)[:2]); Ri=np.hypot(*(np.array(i_['CP'])*[1,-1,1]-Oi)[:2])
res=dict(rack_stop_mm=30.0,toe_at_zero_rack_deg=toe0,outside_wheel_deg=d_out,inside_wheel_deg=d_in,
  turn_centre_outside_Y=Oo[1],turn_centre_inside_Y=Oi[1],R_outside_CP_m=Ro/1000,R_inside_CP_m=Ri/1000,
  R_outside_tyre_outer_edge_m=(Ro+119.4)/1000,turning_diameter_outer_edge_m=2*(Ro+119.4)/1000,
  ackermann_pct=None)
# Ackermann % (ideal inside angle for this outside angle)
tr=1250.0; d_in_ideal=math.degrees(math.atan(L_WB/(L_WB/math.tan(math.radians(d_out))-tr)))
res['ackermann_pct']=100*(d_in-d_out)/(d_in_ideal-d_out)
for k in out: out[k]={a:(round(v,3) if isinstance(v,float) else [round(t,2) for t in v]) for a,v in out[k].items()}
res['poses']=out
print(json.dumps(res,indent=1)); json.dump(res,open('lock_rack30.json','w'),indent=1)

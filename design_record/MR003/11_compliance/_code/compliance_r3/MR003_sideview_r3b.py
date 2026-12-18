import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt, numpy as np, math
from frame import P, MEM, HP
import ergo_cad
from ergo_cad import run
fig,ax=plt.subplots(figsize=(16,9),dpi=110)
for m in MEM:
    if m['a'] in P and m['b'] in P:
        a,b=P[m['a']],P[m['b']]
        if a[1]>=-1 and b[1]>=-1: ax.plot([a[0],b[0]],[a[2],b[2]],'-',color='0.72',lw=1.1)
for nm,(poly,_) in HP.items(): ax.plot(poly[:,0],poly[:,2],'-',color='0.45',lw=2)
cols={'95M':'#2a78d6','5F':'#c4501f','TALL':'#2f9e5b'}; labs={'95M':'95th male','5F':'5th female','TALL':'1930 mm driver'}
for w in ('95M','5F','TALL'):
    d,pz,sol,armo,kw=run(w); c=cols[w]
    leg=[pz['TOE'],pz['ANK'],pz['K'],pz['H']]; ax.plot([p[0] for p in leg],[p[2] for p in leg],'-o',color=c,lw=2.2,ms=4,label=f'{labs[w]} ({d["H"]:.0f} mm)')
    tr=[pz['H'],pz['NECK'],pz['HEAD']]; ax.plot([p[0] for p in tr],[p[2] for p in tr],'-',color=c,lw=2.2)   # trunk to C7, then neck C7 -> head centre
    ax.plot(pz['NECK'][0],pz['NECK'][2],'o',color=c,ms=5); ax.plot(pz['HEAD'][0],pz['HEAD'][2],'+',color=c,ms=10,mew=2)
    ax.plot([pz['HEEL'][0],pz['TOE'][0]],[pz['HEEL'][2],pz['TOE'][2]],'-',color=c,lw=1.2)
    ax.add_patch(plt.Circle((pz['HEAD'][0],pz['HEAD'][2]),150,fill=False,color=c,lw=1.6))
    S,E,G=armo[1]['S'],armo[1]['E'],armo[1]['G']; ax.plot([S[0],E[0],G[0]],[S[2],E[2],G[2]],'-',color=c,lw=1.6)
# wheel at X 290 (adopted) and r1b (X 240, grey)
for (cx,cz,D,t),st in (((240.0,605.0,220.0,20.0),dict(color='0.6',lw=3,label='wheel r1b, X 240')),((290.0,605.0,220.0,20.0),dict(color='k',lw=4,label='wheel adopted, X 290'))):
    t=math.radians(t); ax.plot([cx-D/2*math.sin(t),cx+D/2*math.sin(t)],[cz-D/2*math.cos(t),cz+D/2*math.cos(t)],'-',**st)
# Percy: FS template, placed 25 mm from the head-restraint pad (T 4.3.4): hip 200, shoulder 200, head 300 circles, links 490 / 280
H=np.array(P['PERCY_HIP']);S=np.array(P['PERCY_SH'])
pad=P['HR_L'][0]-12.7-2.0-40.0; hx=pad-25-150; dx=hx-S[0]; HD=np.array([hx,0,S[2]+math.sqrt(280**2-dx**2)])
for c_,r in ((H,100),(S,100),(HD,150)): ax.add_patch(plt.Circle((c_[0],c_[2]),r,fill=False,ls='--',color='k',lw=1.4))
ax.plot([H[0],S[0],HD[0]],[H[2],S[2],HD[2]],'k--',lw=1.4,label='Percy (FS T 4.3), 25 mm from the pad')
ax.plot([pad,pad],[HD[2]-120,HD[2]+120],'-',color='#7a3fb0',lw=5,label='head-restraint pad face')
# helmet clearance lines (T 4.3.1) and their 50 mm offset
FHt=np.array([P['F1_L'][0],719.0]); MHt=np.array([P['M1_L'][0],1321.62]); CTf=np.array([P['CT_L'][0],P['CT_L'][2]-15.875])
for a,b in ((FHt,MHt),(MHt,CTf)):
    v=(b-a)/np.linalg.norm(b-a); n=np.array([v[1],-v[0]])
    if n[1]>0: n=-n
    ext=lambda p,k: p+v*k
    p0,p1=ext(a,-150),ext(b,150); ax.plot([p0[0],p1[0]],[p0[1],p1[1]],':',color='#7a3fb0',lw=1.6)
    q0,q1=p0+n*50,p1+n*50; ax.plot([q0[0],q1[0]],[q0[1],q1[1]],'-',color='#7a3fb0',lw=0.8,alpha=0.6)
ax.plot([],[],':',color='#7a3fb0',label='T 4.3.1 helmet lines (thin: 50 mm offset)')
ax.plot([-125.97],[308.07],'ks',ms=7,label='rack axis'); ax.plot(P['PEDAL_FACE'][0],P['PEDAL_FACE'][2],'k^',ms=8,label='pedal face')
ax.annotate('neck: C7 (dot) to helmet centre (+)',xy=(1025,760),xytext=(1120,560),fontsize=10,arrowprops=dict(arrowstyle='->',color='0.3'))
ax.set_aspect('equal'); ax.set_xlim(-650,1500); ax.set_ylim(0,1400); ax.grid(alpha=.25); ax.legend(loc='upper left',fontsize=10,framealpha=0.95)
ax.set_xlabel('X rearward (mm)'); ax.set_ylabel('Z (mm)')
ax.set_title('MR003 r6.3e cockpit, side view: Percy template and ANSUR II drivers in pose B')
plt.savefig('/tmp/cz/MR003_cockpit_side_drivers_r3b.png',bbox_inches='tight',facecolor='white')
print('ok Percy head',HD.round(1))

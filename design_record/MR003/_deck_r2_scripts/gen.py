import csv, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
r=list(csv.DictReader(open('/mnt/user-data/uploads/MR003_render/susp_kin.csv')))
rows=[x for x in r if 481<=int(x['frame'])<=515]
di=np.array([abs(float(x['steer_FL'])) for x in rows]); do=np.array([abs(float(x['steer_FR'])) for x in rows])
t,L=1.25,1.55
o=np.linspace(0.01,24,200); ideal=np.degrees(np.arctan(1/(1/np.tan(np.radians(o))-t/L)))
plt.rcParams.update({'font.size':13})
fig,ax=plt.subplots(figsize=(10,6.25),dpi=160)
ax.plot(o,ideal,color='#7b3fa0',lw=2.2,label='100 % Ackermann (t = 1.25 m, L = 1.55 m)')
ax.plot(o,o,color='0.55',lw=1.8,ls='--',label='Parallel steer')
ax.plot(do,di,color='#e8590c',lw=3,label='MR003 solved sweep, rack 0 to +27 mm')
ax.plot([do[-1]],[di[-1]],'o',color='#e8590c',ms=8)
ax.annotate(f'full rack: inner {di[-1]:.2f}°, outer {do[-1]:.2f}°',(do[-1],di[-1]),xytext=(-310,25),textcoords='offset points',arrowprops=dict(arrowstyle='->',color='0.3'))
ax.set_xlabel('outer road-wheel angle (deg)'); ax.set_ylabel('inner road-wheel angle (deg)')
ax.set_title('MR003 steering: inner vs outer road-wheel angle (corner solver, susp_kin.csv)',fontsize=13)
ax.grid(alpha=0.3); ax.legend(loc='upper left',frameon=False); ax.set_xlim(0,25); ax.set_ylim(0,36)
fig.tight_layout(); fig.savefig('gen/steering_ackermann.png'); plt.close()
# aerofoil
cats=['FW main','RW main','Flap']; s=[2.217,2.213,2.187]; b=[2.291,2.293,2.221]
fig,ax=plt.subplots(figsize=(10,6.25),dpi=160); x=np.arange(3); w=0.36
b1=ax.bar(x-w/2,s,w,color='#4a6fa5',label='Selig S1223'); b2=ax.bar(x+w/2,b,w,color='#e8590c',label='Blend f = 0.4 (S1223 / FX74-CL5-140)')
for bars in (b1,b2):
  for bb in bars: ax.text(bb.get_x()+bb.get_width()/2,bb.get_height()+0.005,f'{bb.get_height():.3f}',ha='center',va='bottom',fontsize=12)
ax.set_xticks(x); ax.set_xticklabels(cats); ax.set_ylim(2.1,2.33); ax.set_ylabel('worst-Ncrit $C_{l,max}$ (NeuralFoil, Ncrit 5 and 9)')
ax.set_title('Aerofoil selection: worst-case maximum lift by wing element',fontsize=13); ax.legend(frameon=False,loc='upper right'); ax.grid(axis='y',alpha=0.3)
fig.tight_layout(); fig.savefig('gen/aerofoil_clmax.png'); plt.close()

import scipy.io as sio, numpy as np, pandas as pd, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
U='/mnt/user-data/uploads'; O='/mnt/user-data/outputs/fig/'
plt.rcParams.update({'font.size':9,'axes.spines.top':False,'axes.spines.right':False,'axes.grid':True,'grid.alpha':.25})
B='#2a6fdb'; R='#d9534f'; G='#5cb85c'; K='#555555'
# (a) lap trace
m=sio.loadmat(U+'/FSAE_SimSuite/runs/_dev/dash3/MR003_d2_traces_dash.mat',squeeze_me=True,struct_as_record=False)
ev=m['cars'].events
rows=[(i,e.event,str(e.slug),e.kind,float(e.weight),float(e.lap_time_s)) for i,e in enumerate(ev)]
pd.DataFrame(rows,columns=['i','event','slug','kind','weight','lap_time_s']).to_csv(O+'a_trace_events.csv',index=False)
ax_=[e for e in ev if e.event=='autocross']; e=max(ax_,key=lambda e:e.weight)
fig,a=plt.subplots(2,1,figsize=(8,4.6),sharex=True,gridspec_kw={'height_ratios':[3,1.3]})
a[0].plot(e.s,e.V*3.6,color=B,lw=1.2); a[0].set_ylabel('speed (km/h)')
a[0].set_title(f'Car d2 QSS lap, autocross {e.slug} (weight {e.weight:g}), lap {e.lap_time_s:.2f} s [C e133/d2data]',fontsize=9,loc='left')
a[1].step(e.s,e.gear,where='post',color=K,lw=1); a[1].set_ylabel('gear'); a[1].set_xlabel('distance s (m)')
fig.tight_layout(); fig.savefig(O+'a1_lap_speed_gear.png',dpi=150); plt.close()
fig,a=plt.subplots(figsize=(5.2,5))
for e2 in ev:
    if e2.event in('autocross','endurance'): a.scatter(e2.lat_g,e2.long_g,s=2,alpha=.25,color=B if e2.event=='autocross' else R,lw=0)
a.scatter([],[],color=B,label='autocross courses'); a.scatter([],[],color=R,label='endurance courses')
a.axhline(0,color=K,lw=.5); a.axvline(0,color=K,lw=.5); a.set_xlabel('lateral (g)'); a.set_ylabel('longitudinal (g)'); a.set_aspect('equal')
a.set_title('g-g, car d2, all AX/EN courses [C d2 traces]',fontsize=9,loc='left'); a.legend(markerscale=4,fontsize=8,loc='lower left')
fig.tight_layout(); fig.savefig(O+'a2_gg.png',dpi=150); plt.close()
# (b) scoring
sbe=pd.read_csv(U+'/MR003_CAD/MR003/04_sim/lapsim/MR003-PERF-SCORE-DATA-e137-F01-ScoreByEvent.csv')
fl=pd.read_csv(U+'/MR003_CAD/MR003/04_sim/gearing/MR003-PERF-GEARING-DATA-e147-FloorGearSweep.csv')
r=fl[fl.rear_T==52].iloc[0]
fig,a=plt.subplots(1,2,figsize=(9,3.8),gridspec_kw={'width_ratios':[1.5,1]})
x=np.arange(len(sbe)); w=.27
for j,(c,col) in enumerate([('capped',B),('uncapped',G),('FSG',R)]):
    a[0].bar(x+(j-1)*w,sbe[c],w,color=col,label=c)
a[0].set_xticks(x); a[0].set_xticklabels(sbe.event); a[0].set_ylabel('points'); a[0].legend(fontsize=8)
a[0].set_title('Points per event, car d2, model A, 13/52 [C e137]',fontsize=9,loc='left')
lab=['capped','uncapped','FSG']; A=[r.A_capped,r.A_uncapped,r.A_FSG]; Bv=[r.B_capped,r.B_uncapped,r.B_FSG]
x2=np.arange(3); a[1].bar(x2-.18,A,.36,color='#9db8e6',label='model A (slip floor)'); a[1].bar(x2+.18,Bv,.36,color=B,label='model B (22 Nov default)')
for i in range(3): a[1].text(x2[i]+.18,Bv[i]+4,f'{Bv[i]:.2f}',ha='center',fontsize=7); a[1].text(x2[i]-.18,A[i]+4,f'{A[i]:.2f}',ha='center',fontsize=7)
a[1].set_xticks(x2); a[1].set_xticklabels(lab); a[1].set_ylim(0,690); a[1].legend(fontsize=7,loc='upper right')
a[1].set_title('Totals, model A vs B, 13/52 [C e147]',fontsize=9,loc='left')
fig.tight_layout(); fig.savefig(O+'b_points_event_modelAB.png',dpi=150); plt.close()
# (c) aero map + AVL
hf=pd.read_csv(U+'/MR003_CAD/MR003/04_sim/lapsim/MR003-AER-MAP-DATA-e135-hF_hR45.csv'); hr=pd.read_csv(U+'/MR003_CAD/MR003/04_sim/lapsim/MR003-AER-MAP-DATA-e135-hR_hF35.csv')
fig,a=plt.subplots(1,3,figsize=(11,3.5))
for d,xc,lab_,st in [(hf,'hF_mm','front sweep (hR 45)','-'),(hr,'hR_mm','rear sweep (hF 35)','--')]:
    a[0].plot(d[xc],d.ClA,st,color=B,label=lab_); a[0].plot(d[xc],d.CdA,st,color=R)
    a[1].plot(d[xc],d.CoP,st,color=K,label=lab_)
a[0].set_xlabel('ride height (mm)'); a[0].set_ylabel('ClA (blue), CdA (red) (m²)'); a[0].legend(fontsize=7); a[0].set_title('Aero map, car d2 [C e135]',fontsize=9,loc='left')
a[1].set_xlabel('ride height (mm)'); a[1].set_ylabel('CoP (front share)'); a[1].legend(fontsize=7); a[1].set_title('CoP vs ride height [C e135]',fontsize=9,loc='left')
hc=np.array([.24,.30,.40,.60,1.0,2.0]); ours=[1.726,1.553,1.383,1.221,1.104,1.033]
cl={0.24:0.33360,0.30:0.30050,0.40:0.26794,0.60:0.23673,1.0:0.21418,2.0:0.20053}; ref=0.19430
avl=[cl[h]/ref for h in hc]
a[2].plot(hc,ours,'o-',color=B,label='MR003 VLM'); a[2].plot(hc,avl,'s--',color=R,mfc='none',label='AVL 3.52 (.ft runs)')
a[2].set_xlabel('h/c'); a[2].set_ylabel('E = CL(h)/CL(free air)'); a[2].legend(fontsize=7); a[2].set_title('FW ground enhancement [S crosscheck; C .ft]',fontsize=9,loc='left')
fig.tight_layout(); fig.savefig(O+'c_aero_map_avl.png',dpi=150); plt.close()
pd.DataFrame({'h_over_c':hc,'E_ours':ours,'E_avl':avl,'CLtot_avl':[cl[h] for h in hc]}).to_csv(O+'c_avl_ground.csv',index=False)
# (d) torque + gearing
tq=pd.read_csv(U+'/MR003_CAD/MR003/04_sim/gearing/MR003-PERF-GEARING-DATA-e137-F08-TorqueCurves.csv')
fig,a=plt.subplots(1,2,figsize=(10,3.7))
a[0].plot(tq.rpm,tq.torque_base_Nm,color=K,label='restricted, base'); a[0].plot(tq.rpm,tq.torque_tuned_Nm,color=B,label='restricted, tuned runners')
a[0].axvspan(10250,14250,color=B,alpha=.07,label='lap-sim full-throttle band')
a[0].set_xlabel('rpm'); a[0].set_ylabel('crank torque (N·m)'); a[0].legend(fontsize=7); a[0].set_title('Restricted torque [C e137 F08]',fontsize=9,loc='left')
a[1].plot(fl.rear_T,fl.A_uncapped,'o--',color='#9db8e6',label='uncapped, model A'); a[1].plot(fl.rear_T,fl.B_uncapped,'o-',color=B,label='uncapped, model B')
a2=a[1].twinx(); a2.plot(fl.rear_T,fl.B_capped,'s-',color=G,label='capped, model B'); a2.set_ylabel('capped (points)',color=G); a2.grid(False)
a[1].set_xlabel('rear sprocket (front 13T)'); a[1].set_ylabel('uncapped (points)'); a[1].axvline(52,color=K,lw=.6,ls=':')
h1,l1=a[1].get_legend_handles_labels(); h2,l2=a2.get_legend_handles_labels(); a[1].legend(h1+h2,l1+l2,fontsize=7,loc='lower right')
a[1].set_title('Final-drive sweep, 13/52 kept [C e147]',fontsize=9,loc='left')
fig.tight_layout(); fig.savefig(O+'d_torque_gearing.png',dpi=150); plt.close()
# (e) frame evolution
fr=pd.DataFrame([('r5a',np.nan,1123.4,np.nan,'META K_NmPerDeg (single value)'),('r5b',np.nan,891.1,np.nan,'META K_NmPerDeg (single value)'),
 ('r6',30.40,1107,906,'META'),('r6.1',28.36,826,659,'META'),('r6.2',29.24,777,654,'META'),('r6.3b',29.99,923,831,'META'),('r6.3c',29.29,923,831,'META'),
 ('r6.3d',29.64,924,832,'META'),('r6.3e',29.93,925.3,839.6,'e062 FE; META tube_kg'),('r6.3g6',np.nan,922.7,837.1,'FRM_008'),('r6.3g8',30.13,925.0,837.4,'g8 note; tube_kg = r6.3e + 2 x 0.10 [C]')],
 columns=['rev','tube_kg','K_engine_in','K_engine_out','source'])
fr.to_csv(O+'e_frame_evolution.csv',index=False)
fig,a=plt.subplots(figsize=(9,3.8)); x=np.arange(len(fr))
a.plot(x,fr.K_engine_in,'o-',color=B,label='K engine in'); a.plot(x,fr.K_engine_out,'s--',color=B,mfc='none',label='K engine out')
a.set_ylabel('torsional stiffness (N·m/deg)'); a.set_xticks(x); a.set_xticklabels(fr.rev)
a2=a.twinx(); a2.plot(x,fr.tube_kg,'d-',color=R,label='tube mass'); a2.set_ylabel('tube mass (kg)',color=R); a2.set_ylim(27,31.5); a2.grid(False)
h1,l1=a.get_legend_handles_labels(); h2,l2=a2.get_legend_handles_labels(); a.legend(h1+h2,l1+l2,fontsize=7,loc='upper right')
a.set_title('Frame evolution r5a → r6.3g8 (r4 not on disk) [S skeleton META; C FE]',fontsize=9,loc='left')
fig.tight_layout(); fig.savefig(O+'e_frame_evolution.png',dpi=150); plt.close()
# (f) MC + tornado
mc=pd.read_csv(U+'/MR003_CAD/MR003/04_sim/mc/MR003-PERF-MC-DATA-e134-F02-Samples.csv'); tor=pd.read_csv(U+'/MR003_CAD/MR003/04_sim/mc/MR003-PERF-SENS-DATA-e136-Tornado.csv')
fig,a=plt.subplots(1,2,figsize=(11,3.9))
a[0].hist(mc.uncapped,bins=60,color=G,alpha=.6,label='uncapped'); a[0].hist(mc.capped,bins=60,color=B,alpha=.8,label='capped')
for q,v in zip(['P10','P50','P90'],np.percentile(mc.capped,[10,50,90])): a[0].axvline(v,color=B,lw=.7,ls=':')
a[0].set_xlabel('points'); a[0].set_ylabel('samples'); a[0].legend(fontsize=7); a[0].set_title(f'Monte Carlo, {len(mc):,} samples, car d2, model A [C e134/e145]',fontsize=9,loc='left')
tor['span']=(tor.uncapped_hi-tor.uncapped_lo).abs(); t=tor.sort_values('span')
y=np.arange(len(t)); base=t.base_uncapped.iloc[0]
a[1].barh(y,t.uncapped_lo-base,color=R,label='low setting'); a[1].barh(y,t.uncapped_hi-base,color=B,label='high setting')
a[1].set_yticks(y); a[1].set_yticklabels(t.param,fontsize=7); a[1].axvline(0,color=K,lw=.6); a[1].set_xlabel(f'Δ uncapped points vs base {base:.2f}')
a[1].legend(fontsize=7); a[1].set_title('Tornado, uncapped [C e136]',fontsize=9,loc='left')
fig.tight_layout(); fig.savefig(O+'f_mc_tornado.png',dpi=150); plt.close()
print(len(ev), e.slug, np.percentile(mc.capped,[10,50,90]), mc.capped.mean(), mc.uncapped.mean(), len(tor))
print(tor[['param','capped_lo','capped_hi','uncapped_lo','uncapped_hi']].to_string())

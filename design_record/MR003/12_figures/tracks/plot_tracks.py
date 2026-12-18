import sys, re, csv, numpy as np, scipy.io as sio, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
src, out = sys.argv[1], sys.argv[2]
m = sio.loadmat(src, squeeze_me=True, struct_as_record=False)
EV = {'accel':'Acceleration','skidpad':'Skidpad','autocross':'Autocross','endurance':'Endurance'}
def nice(slug):
    if not slug: return None
    g = re.match(r'stage1i_gen(\d+)', slug)
    if g: return f'Generated course {g.group(1)} (stage1i)'
    if slug=='fsg2023_layout': return 'FSG 2023 layout'
    g = re.match(r'([a-z]+?)(\d{4})_', slug); return f'{g.group(1).upper()} {g.group(2)}'
BG='#0b0b10'; plt.rcParams.update({'text.color':'w','font.family':'DejaVu Sans'})
cm = plt.get_cmap('turbo')
evs = list(m['cars'].events)
vmax_all = max(e.V.max() for e in evs)*3.6
norm = plt.Normalize(0, np.ceil(vmax_all/10)*10)
rows=[]; recs=[]
for i,e in enumerate(evs, 1):
    slug = e.slug if isinstance(e.slug,str) else ''
    name = nice(slug) or EV[e.event]
    kind = 'rule' if e.kind=='rule' else e.kind
    v = e.V*3.6; x,y = e.x.astype(float), e.y.astype(float)
    L = float(np.sum(np.hypot(np.diff(x),np.diff(y))))
    rec = dict(i=i,name=name,event=EV[e.event],kind=kind,slug=slug or e.event,x=x,y=y,v=v,t=float(e.lap_time_s),L=L)
    recs.append(rec)
    vm = 3.6*(e.s[-1]-e.s[0])/(e.t[-1]-e.t[0])  # distance / trace time
    rows.append([name, EV[e.event], {'rule':'rule-defined','real':'real','generated':'generated'}[kind], f'{L:.1f}', f'{rec["t"]:.3f}', f'{vm:.2f}', f'{v.max():.2f}', f'{v.min():.2f}'])
def draw(ax, r, lw, big):
    pts = np.c_[r['x'],r['y']].reshape(-1,1,2); seg = np.concatenate([pts[:-1],pts[1:]],1)
    lc = LineCollection(seg, cmap=cm, norm=norm, lw=lw, capstyle='round'); lc.set_array(0.5*(r['v'][:-1]+r['v'][1:])); ax.add_collection(lc)
    ax.plot(r['x'][0], r['y'][0], 'o', ms=10 if big else 5, mfc='w', mec=BG, mew=1.5, zorder=5)
    if big:
        k = min(len(r['x'])-1, max(3, len(r['x'])//60))
        ax.annotate('', xy=(r['x'][k],r['y'][k]), xytext=(r['x'][0],r['y'][0]), arrowprops=dict(arrowstyle='-|>',color='w',lw=1.5), zorder=6)
        ax.annotate('START', (r['x'][0],r['y'][0]), xytext=(10,10), textcoords='offset points', fontsize=10, weight='bold')
    ax.set_aspect('equal'); ax.axis('off'); ax.set_facecolor(BG)
    xr=np.ptp(r['x']); yr=np.ptp(r['y']); pad=0.06*max(xr,yr,20)
    ax.set_xlim(r['x'].min()-pad, r['x'].max()+pad); ax.set_ylim(r['y'].min()-pad-(0.06*max(xr,yr,20) if big else 0), r['y'].max()+pad)
    return lc
def scalebar(ax, big=True):
    x0,x1 = ax.get_xlim(); y0,y1 = ax.get_ylim()
    # after equal-aspect adjustment use data limits of axes box
    ax.apply_aspect(); x0,x1 = ax.get_xlim(); y0,y1 = ax.get_ylim()
    bx = x0+0.03*(x1-x0); by = y0+0.04*(y1-y0)
    ax.plot([bx,bx+20],[by,by],color='w',lw=3 if big else 1.5,solid_capstyle='butt')
    ax.text(bx+10, by+0.015*(y1-y0), '20 m', ha='center', va='bottom', fontsize=11 if big else 6)
files=[]
for r in recs:
    fig = plt.figure(figsize=(1600/150,1000/150), dpi=150, facecolor=BG)
    ax = fig.add_axes([0.03,0.04,0.80,0.80]); lc = draw(ax, r, 3.2, True); scalebar(ax)
    cax = fig.add_axes([0.87,0.12,0.018,0.66]); cb = fig.colorbar(lc, cax=cax)
    cb.set_label('speed [km/h]', color='w'); cb.ax.tick_params(colors='w'); cb.outline.set_edgecolor('#555')
    fig.text(0.03,0.94, (r['name'] if r['name']==r['event'] else f'{r["name"]} · {r["event"]}'), fontsize=18, weight='bold')
    fig.text(0.03,0.895, f'MR003 d2 QSS · lap {r["t"]:.2f} s · v_max {r["v"].max():.1f} km/h · v_min {r["v"].min():.1f} km/h', fontsize=12, color='#cfcfd8')
    fn = f'MR003_d2_track_{r["i"]:02d}_{r["event"].lower()}_{r["slug"]}.png'
    fig.savefig(f'{out}/{fn}', dpi=150, facecolor=BG); plt.close(fig); files.append(fn)
n=len(recs); nc=6; nr=int(np.ceil(n/nc))
fig, axs = plt.subplots(nr, nc, figsize=(16,2.7*nr+0.9), dpi=150, facecolor=BG)
for ax in axs.flat: ax.axis('off'); ax.set_facecolor(BG)
for ax,r in zip(axs.flat, recs):
    draw(ax, r, 1.6, False); scalebar(ax, False)
    ax.set_title(f'{r["name"]}\n{r["event"]} · {r["t"]:.2f} s', fontsize=8, color='w')
fig.subplots_adjust(left=0.01,right=0.92,top=0.92,bottom=0.02,wspace=0.08,hspace=0.35)
cax = fig.add_axes([0.94,0.15,0.012,0.65]); cb = fig.colorbar(plt.cm.ScalarMappable(norm=norm,cmap=cm), cax=cax)
cb.set_label('speed [km/h]', color='w'); cb.ax.tick_params(colors='w'); cb.outline.set_edgecolor('#555')
fig.suptitle(f'MR003 d2 QSS · all {n} scored courses · common speed scale', fontsize=15, weight='bold', color='w')
fig.savefig(f'{out}/MR003_d2_tracks_overview.png', dpi=150, facecolor=BG); plt.close(fig)
with open(f'{out}/MR003_d2_tracks_summary.csv','w',newline='') as f:
    w=csv.writer(f); w.writerow(['course','event','real_generated','length_m','lap_time_s','v_mean_kmh','v_max_kmh','v_min_kmh']); w.writerows(rows)
print('\n'.join(files)); print(norm.vmax)

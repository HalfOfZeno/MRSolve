import os,glob,csv,json,re,datetime
from collections import Counter
H=os.path.expanduser('~/mnt'); FS=H+'/FSAE_SimSuite/runs'; D=FS+'/_dev'; C=H+'/MR003_CAD'; DST=C+'/MR003/08_design_record'
def win(p):
    p=p.replace(H+'/FSAE_SimSuite','C:\\Users\\yoges\\Documents\\FSAE_SimSuite').replace(H+'/MR003_CAD','C:\\MR003_CAD').replace(H+'/MR003_render','E:\\MR003_render')
    return p.replace('/','\\')
def arch(a): return '08_design_record\\'+a.replace('/','\\')
def mdate(p):
    try: return datetime.datetime.fromtimestamp(os.path.getmtime(p)).strftime('%Y-%m-%d')
    except Exception: return ''
def tail(p,n=1):
    try:
        L=[l.strip() for l in open(p,errors='ignore') if l.strip() and re.search(r'\d',l)]
        return ' | '.join(L[-n:])[:220]
    except Exception: return ''
rows=[]; k=[0]
def add(id_,sub,kind,date,inp,res,src,ar):
    if not id_:
        k[0]+=1; id_='DR-%03d'%k[0]
    rows.append([id_,sub,kind,date,inp,res,src,ar])
KR={'e062':'r6.3e final: K 925.3 / 839.6 N·m/deg engine in/out; worst U_tip 0.959 (F1_R-FL1_R) [C]',
'e128':'RR5 rear actuation accepted 21 Nov; MR 1.016 at ride [C e146]','e133':'d2 score 572.537 / 604.060 / 412.415 (model A) + dynamic clearance [C]',
'e134':'MC samples: capped mean 566.85, P10 552.17, P50 571.78, P90 573.14; uncapped mean 603.72 sd 27.04 [C]',
'e135':'d2 data tables: kinematics, aero map slices, laps index, mass, rpm histogram','e136':'tornado: driver skill 577.17-631.27 uncapped, ClA ±10 % 592.89-615.96 [C]',
'e137':'deck figures F01-F09; points per event (model A) 72.54 / 75 / 100 / 325 capped [C]','e139':'d2b 572.525 / 605.045 / 413.190 [C]',
'e140':'final drive best 13/52 (model A) 572.537 / 604.060 / 412.415; wing holes L/M vs M/M [C]','e141':'setup sheet: 4.25 / 3.34 Hz ride; fuel 3.87 L weighted, 4.20 L worst [C]',
'e142':'dashboard import gateFailed at frameStructure (leadingNumber NaN); fix proposed','e144-e146':'e144 skirt 572.537 / 604.060 / 412.415; e145 MC; e146 d2 315.71 kg basis, MR 0.888 / 1.016 [C]',
'e147':'model B 13/52: 572.07 / 600.40 / 409.19; A inflated by -0.46 / -3.66 / -3.23 [C]'}
KM={'KIN':'kinematics','FEA':'frame FE','SIM':'lapsim','DATA':'lapsim','FIG':'lapsim','CODE':'scoring'}
jm=list(csv.DictReader(open(C+'/MR003/00_admin/MR003-ADM-JOBMAP-DATA-r01.csv',encoding='utf-8-sig')))
for r in jm:
    j=r['job_id']; sysi=r['SYS-ITEM']; kind=KM.get(r['KIND'],'lapsim')
    if 'MC' in sysi: kind='Monte Carlo'
    if 'SENS' in sysi: kind='sensitivity'
    if 'SCORE' in sysi: kind='scoring'
    if 'TABS' in sysi: kind='component FE'
    rp=r['repo_path (unchanged)']
    src='C:\\Users\\yoges\\Documents\\FSAE_SimSuite\\'+rp if rp.startswith('runs') else rp
    if sysi.startswith('SUS'): ap='06_suspension_kin\\runs_dev\\'+rp.split('\\')[2]
    elif sysi.startswith('FRM'): ap='07_frame_fe\\runs_dev\\mhb\\final'
    else: ap='01_lapsim\\runs_dev\\dash3'
    if kind in ('Monte Carlo','sensitivity'): ap+=' (+ 09_mc_sensitivity\\04_sim\\mc)'
    add(j,sysi,kind,'2026-11-22' if j>='e133' else '',r['description'],KR.get(j,'see '+(r['exported_to_tree'][:120] or 'job output')),src,'08_design_record\\'+ap)
add('e145','PERF-MC','Monte Carlo','2026-11-22','20,000 truncated-normal samples; CFD downforce 0.80±0.10, CdA 1±0.075, driver 0.95±0.025; CCF 15 cars','capped mean 566.85 (P10 552.17 / P90 573.14); uncapped 603.72 sd 27.04; var share driver 0.83 / downforce 0.17 / CdA 0.01; LOO 0.38 pts [C]','C:\\Users\\yoges\\Documents\\FSAE_SimSuite\\runs\\_dev\\mhb\\mrq\\out\\e145.txt',arch('02_scoring/runs_dev/mhb_mrq/out'))
for p in sorted(glob.glob(FS+'/2026*/run.json')):
    try: d=json.load(open(p))
    except Exception: continue
    sel=[s['name'] for s in d.get('stages',[]) if s.get('selected')]
    summ=''
    for s in d.get('stages',[]):
        if s.get('selected') and s.get('summary'):
            summ+=s['name']+': '+json.dumps(s['summary'])[:160]+' '
    kind='scoring' if 'score' in sel else ('kinematics' if 'corners' in sel else 'lapsim')
    add('','PERF-'+str(d.get('solveline','')),kind,str(d.get('created',''))[:10],'spec %s, ctx %s, stages %s'%(d['spec'].get('id'),d['ctx'].get('name'),'/'.join(sel)),('status %s, %.0f s; '%(d.get('status'),d.get('wall_s') or 0))+(summ.strip() or 'no stage summary'),win(os.path.dirname(p)),arch('02_scoring/run_records/'+os.path.basename(os.path.dirname(p))))
stems={}
for p in glob.glob(D+'/avl/*'):
    b=os.path.basename(p); st=re.sub(r'(_b\d|_i2)?\.(avl|cmd|log|ft|txt)$','',b); stems.setdefault(st,[]).append(p)
for st in sorted(stems):
    fts=[p for p in stems[st] if p.endswith('.ft')]; res=[]
    for f in sorted(fts):
        t=open(f,errors='ignore').read(); m1=re.search(r'CLtot =\s*([-\d.E+]+)',t); m2=re.search(r'CDind =\s*([-\d.E+]+)',t); m3=re.search(r' e =\s*([-\d.E+]+)',t)
        if m1: res.append('%s CLtot %s CDind %s e %s'%(os.path.basename(f)[:-3],m1.group(1),m2.group(1) if m2 else '?',m3.group(1) if m3 else '?'))
    if not res:
        lg=[p for p in stems[st] if p.endswith('.log') or p.endswith('.txt')]
        res=['log: '+tail(lg[0])] if lg else ['see deck']
    add('','AER-AVL','AVL',mdate(stems[st][0]),'AVL 3.52 deck %s (%d files)'%(st,len(stems[st])),'; '.join(res)[:300]+' [C]',win(D+'/avl/'+st+'.*'),arch('03_aero_avl/runs_dev/avl'))
def study(folder,sub,kind,label,sysi,inp):
    if not os.path.isdir(folder): return
    reps=sorted(glob.glob(folder+'/*.md'))+sorted(glob.glob(folder+'/*.txt'))
    res=''
    for rp in reps:
        t=tail(rp)
        if t:
            res='%s: %s'%(os.path.basename(rp),t); break
    add('',sysi,kind,mdate(folder),inp,(res+' [log tail]') if res else 'see folder',win(folder),arch(sub+'/'+label))
for d in ['aero_revA','aero_r3','aero_r4','a2','aero2','aeroP1']:
    study(D+'/'+d,'03_aero_avl','aero map','runs_dev/'+d,'AER-MAP','aero map family / wing study '+d)
for d in ['ie2','turbo']: study(D+'/'+d,'04_powertrain_ie','engine / IE','runs_dev/'+d,'IE','intake/exhaust study '+d)
study(C+'/ie','04_powertrain_ie','engine / IE','MR003_CAD/ie','IE-EXH','IE envelopes, capsules, plenum, exhaust H2/H2a')
for d in ['mass','novel','amr','revC']: study(D+'/'+d,'05_mass_layout_opt','mass / layout','runs_dev/'+d,'PERF-MASS','mass / layout study '+d)
for d in ['body','pullrod','pushup','rearact','rearact4','rearact5','steer']:
    study(D+'/'+d,'06_suspension_kin','inverse suspension' if d in ('body','steer') else 'kinematics','runs_dev/'+d,'SUS-KIN','kinematics / actuation study '+d)
for sd in sorted(glob.glob(C+'/susp_r2/*/')):
    sd=sd.rstrip('/'); study(sd,'06_suspension_kin','kinematics','MR003_CAD/susp_r2/'+os.path.basename(sd),'SUS-KIN','susp_r2 '+os.path.basename(sd))
add('','SUS-KIN','kinematics','2026-11-23','render suspension sweep','susp_kin.csv (TTX25 droop / stroke check source)','E:\\MR003_render\\susp_kin.csv',arch('06_suspension_kin/MR003_render/susp_kin.csv'))
for d in ['frame','frame2','tube125','tube125b','hosts']+['hosts%d'%i for i in range(2,12)]:
    study(D+'/'+d,'07_frame_fe','frame FE','runs_dev/'+d,'FRM-FRAME','frame layout / tube sizing / host study '+d)
done=set(os.path.basename(r['repo_path (unchanged)']) for r in jm)
for p in sorted(glob.glob(D+'/mhb/*.mat')+glob.glob(D+'/mhb/final/*.mat')):
    if os.path.basename(p) in done: continue
    add('','FRM-FRAME','frame FE',mdate(p),'mhb frame FE run '+os.path.basename(p),'see .mat (+ members / hot-end CSVs)',win(p),arch('07_frame_fe/runs_dev/mhb/'+os.path.relpath(p,D+'/mhb')))
add('FRM_007','FRM-FRAME','frame FE','2026-11-22','independent Python 3-D beam FE, r6.3e, 14 cases','K 925.6 / 839.8 vs MRSolve 925.3 / 839.6 (+0.02 %); 21 members >1 at 180 MPa, worst 1.63 [C]','C:\\MR003_CAD\\closeout\\MR003A_FRM_007_*',arch('07_frame_fe/closeout_FRM_007'))
add('FRM_008','FRM-FRAME','frame FE','2026-11-22','bulkhead -4 / -6 mm (r6.3g / g6) + FW mount F1 r3','K 922.7 / 837.1 (g6); worst U_tip 0.9584; F1 r3 bolt 2.21 kN FoS 1.90 [C]','C:\\MR003_CAD\\structures_r2\\FRM_008',arch('07_frame_fe/structures_r2/FRM_008'))
add('FRM_g7','FRM-FRAME','frame FE','2026-11-22','r6.3g7 loads, ear 1, tabs','see dloads.json / fe2_cmp.json','C:\\MR003_CAD\\structures_r2\\FRM_g7',arch('07_frame_fe/structures_r2/FRM_g7'))
add('FRM_g8','FRM-FRAME','frame FE','2026-11-22','r6.3g8: PB-PM 31.75 x 2.108, re-centred RR5 ears (fe_r6p3g8.zip)','K 925.0 / 837.4 N·m/deg; worst U_tip 0.9407; buckling 0.2378; tabs 79 solids 3.54 kg [C]','C:\\MR003_CAD\\structures_r2\\FRM_g8',arch('07_frame_fe/structures_r2/FRM_g8'))
add('DRV_003','DRV-CP','topology','2026-11-22','2-D SIMP carrier plates, 30 cases, vf 0.15-0.30','0.427 kg/plate vs 0.636; min FoS 1.52; buckling SF 5.2 [C]','C:\\MR003_CAD\\structures_r2\\MR003A_DRV_003_*',arch('08_components_topo_fe/structures_r2'))
add('AER_005','AER-RWMNT','component FE','2026-11-22','S1 swan neck sandwich (wrinkling, buckling)','r2k wrinkle FoS 1.89, compression 1.86, buckling 1.53, 0.650 kg/neck [C]','C:\\MR003_CAD\\structures_r2\\S1',arch('08_components_topo_fe/structures_r2/S1'))
add('UPR_002','UPR','component FE','2026-11-22','P2 tet FE, 30 rows/corner, two mass bases','99.99th pct 297 MPa (FoS ≈1.5); 1,097 MPa singular hot spot; bearing s0 1.4 F / 1.6 R [C]','C:\\MR003_CAD\\uprights_r2',arch('08_components_topo_fe/uprights_r2'))
for p in sorted(glob.glob(C+'/MR003/03_analysis/topo/uprights_r1/topo/tp_cfg_*.txt')):
    add('','UPR-TOPO','topology',mdate(p),'SolidWorks topology config '+os.path.basename(p)[7:-4],'config / log only (study run from the UI)',win(p),arch('08_components_topo_fe/03_analysis/topo/uprights_r1/topo/'+os.path.basename(p)))
add('IA_001','IA','component FE','2026-11-22','standard IA + AIP options','T 3.19.4 111.9 kN <= 120 kN; AIP A edge 1.31 -> 1.54 [C]','C:\\MR003_CAD\\structures_r2\\MR003A_IA_001_StandardIA.md',arch('08_components_topo_fe/structures_r2'))
for p in sorted(glob.glob(D+'/mhb/rad/*.txt')):
    b=os.path.basename(p)
    kind='Monte Carlo' if b.startswith('mc_') else ('mass / layout' if b.startswith('mass') else ('BO / GP' if 'cop' in b else ('CFD' if b.startswith('rad') else ('sensitivity' if b.startswith('rh') else 'scoring'))))
    add('','PERF-RAD',kind,mdate(p),'mhb/rad job '+b[:-4],tail(p)+' [log tail]',win(p),arch('09_mc_sensitivity/runs_dev/mhb_rad/'+b))
for p in sorted(glob.glob(D+'/mhb/rad/*.mat')):
    b=os.path.basename(p)
    if os.path.exists(p[:-4]+'.txt'): continue
    add('','PERF-RAD','mass / layout' if b.startswith('mass') else ('Monte Carlo' if b.startswith('mc') else 'scoring'),mdate(p),'mhb/rad result '+b,'see .mat',win(p),arch('09_mc_sensitivity/runs_dev/mhb_rad/'+b))
add('CFD_r1','AER-CFD','CFD','2026-11-22','CFD geometry r1 / package r02 (15 and 25 m/s, ride-height grid, yaw 3/6 deg)','geometry only: no CFD solved yet','C:\\MR003_CAD\\cfd; C:\\MR003_CAD\\MR003\\03_analysis\\cfd',arch('10_cfd'))
add('COMP_r02','ADM-COMPLIANCE','compliance','2026-11-23','compliance workbook r02','r01: 459 rows, 1 FAIL (T 4.8), 310 OPEN [S onboarding]; r02 see workbook','C:\\MR003_CAD\\MR003\\00_admin\\MR003-ADM-COMPLIANCE-DATA-r02.xlsx',arch('11_compliance/00_admin'))
add('RULES_r3b','ADM-RULES','compliance','2026-11-21','rules audit r3b','84 rows; 49 rule members PASS T 3.2.1 nominal; T 4.5.3/4.5.4 parked FAIL [S]','C:\\MR003_CAD\\compliance_r3',arch('11_compliance/compliance_r3'))
add('RULES_004','ADM-RULES','compliance','2026-11-22','close-out audit','Nord-Lock not a positive lock (T 10.2.2) [S]','C:\\MR003_CAD\\closeout\\MR003A_RULES_004_*',arch('11_compliance/closeout'))
add('PERF_001','PERF','scoring','2026-11-22','close-out e137-e147','model B 572.07 / 600.40 / 409.19; keep 13/52; L/M wing holes [C]','C:\\MR003_CAD\\closeout\\MR003A_PERF_001_FloorGearingSetupFuel.md',arch('02_scoring/closeout'))
for lab,src in [('IE_001 muffler keep-out','MR003A_IE_001_*'),('IE_002 exhaust H2a','MR003A_IE_002_*'),('FUEL_001 tank','MR003A_FUEL_001_*')]:
    add('','IE','engine / IE','2026-11-22',lab,'see note in closeout','C:\\MR003_CAD\\closeout\\'+src,arch('04_powertrain_ie/closeout'))
with open(DST+'/MR003-ADM-DESIGNRECORD-INDEX-r01.csv','w',newline='',encoding='utf-8') as f:
    w=csv.writer(f); w.writerow(['id','subsystem','kind','date','inputs','key result','source path','archive path']); w.writerows(rows)
print(len(rows)); print(Counter(r[2] for r in rows))

import os, shutil, glob, csv, fnmatch
H=os.path.expanduser('~/mnt')
FS=H+'/FSAE_SimSuite/runs'; C=H+'/MR003_CAD'; R=H+'/MR003_render'
DST=C+'/MR003/08_design_record'
RES={'.csv','.json','.txt','.md','.png','.xlsx','.avl','.run','.st','.fs','.dat','.mat'}
AVLX={'.log','.cmd','.ft'}
CODE={'.m','.py'}
SKIPPAT=['/backup_','/_cache','LoadCaseManager','-GGD','/_parked','/.git/','~$']
MAXB=100*1024*1024
copied=[]; skipped=[]
def dest_for(sub,label,rel,ext):
    if ext in CODE: return os.path.join(DST,sub,'_code',label,rel)
    return os.path.join(DST,sub,label,rel)
def take(src,sub,label,rel,zipok=False):
    ext=os.path.splitext(src)[1].lower()
    if any(p in src for p in SKIPPAT):
        skipped.append((src,'scratch/temp/backup')); return
    isavl = '/avl' in src.replace(FS,'') or ext in ('.avl',)
    ok = ext in RES or ext in CODE or (isavl and ext in AVLX) or (zipok and ext=='.zip')
    if not ok: return
    try: sz=os.path.getsize(src)
    except OSError: return
    if sz>MAXB: skipped.append((src,'>100MB')); return
    if ext=='.zip' and 'script' in os.path.basename(src).lower():
        d=os.path.join(DST,sub,'_code',label,rel)
    else: d=dest_for(sub,label,rel,ext)
    os.makedirs(os.path.dirname(d),exist_ok=True)
    if not os.path.exists(d) or os.path.getsize(d)!=sz:
        shutil.copy2(src,d)
    copied.append((src,d,sz))
def tree(src,sub,label,excl=(),zipok=False):
    if os.path.isfile(src):
        take(src,sub,label,os.path.basename(src),zipok); return
    for root,ds,fs in os.walk(src):
        ds[:]=[x for x in ds if os.path.join(root,x) not in excl]
        for f in fs:
            p=os.path.join(root,f); take(p,sub,label,os.path.relpath(p,src),zipok)
def files(pattern,sub,label,zipok=False):
    for p in sorted(glob.glob(pattern)):
        if os.path.isfile(p): take(p,sub,label,os.path.basename(p),zipok)
D=FS+'/_dev'
for d in ['dash','dash2','dash3']: tree(D+'/'+d,'01_lapsim','runs_dev/'+d)
tree(C+'/MR003/04_sim/lapsim','01_lapsim','04_sim/lapsim'); tree(C+'/MR003/04_sim/setup','01_lapsim','04_sim/setup')
files(R+'/drive_lap_23nov.csv','01_lapsim','MR003_render'); files(R+'/susp_kin.csv','06_suspension_kin','MR003_render')
for p in sorted(glob.glob(FS+'/2026*')): tree(p,'02_scoring','run_records/'+os.path.basename(p))
tree(D+'/mrq','02_scoring','runs_dev/mrq'); tree(D+'/mhb/mrq','02_scoring','runs_dev/mhb_mrq')
files(C+'/closeout/MR003A_PERF_001*','02_scoring','closeout')
for d in ['avl','a2','aero2','aeroP1','aero_r3','aero_r4','aero_revA']: tree(D+'/'+d,'03_aero_avl','runs_dev/'+d)
tree(C+'/aero','03_aero_avl','MR003_CAD/aero'); tree(C+'/aero_mounts','03_aero_avl','MR003_CAD/aero_mounts')
for d in ['ie2','turbo']: tree(D+'/'+d,'04_powertrain_ie','runs_dev/'+d)
tree(C+'/ie','04_powertrain_ie','MR003_CAD/ie'); tree(C+'/radiator','04_powertrain_ie','MR003_CAD/radiator')
for pat in ['MR003A_IE_*','MR003A_FUEL_001*','MR003A_COL_*']: files(C+'/closeout/'+pat,'04_powertrain_ie','closeout')
tree(C+'/MR003/04_sim/gearing','04_powertrain_ie','04_sim/gearing')
files(C+'/MR003/00_admin/../../cbr600rr_dyno.csv','04_powertrain_ie','dyno')
for d in ['mass','novel','amr','revC']: tree(D+'/'+d,'05_mass_layout_opt','runs_dev/'+d)
for d in ['body','pullrod','pushup','rearact','rearact4','rearact5','steer']: tree(D+'/'+d,'06_suspension_kin','runs_dev/'+d)
tree(C+'/susp_r2','06_suspension_kin','MR003_CAD/susp_r2')
for d in ['frame','frame2','tube125','tube125b']+['hosts']+['hosts%d'%i for i in range(2,12)]: tree(D+'/'+d,'07_frame_fe','runs_dev/'+d)
tree(D+'/mhb','07_frame_fe','runs_dev/mhb',excl=(D+'/mhb/rad',D+'/mhb/mrq'))
for d in ['FRM_008','FRM_g7','FRM_g8']: tree(C+'/structures_r2/'+d,'07_frame_fe','structures_r2/'+d,zipok=True)
files(C+'/closeout/MR003A_FRM_007*','07_frame_fe','closeout_FRM_007')
for pat in ['MR003_frame_r6p3*_skeleton.csv','MR003-FRM-FRAME-SKEL-*.csv']: files(C+'/'+pat,'07_frame_fe','skeletons')
for p in sorted(glob.glob(C+'/structures_r2/*')):
    if os.path.isfile(p): take(p,'08_components_topo_fe','structures_r2',os.path.basename(p),True)
tree(C+'/structures_r2/S1','08_components_topo_fe','structures_r2/S1',zipok=True)
tree(C+'/uprights_r2','08_components_topo_fe','uprights_r2',zipok=True)
tree(C+'/uprights','08_components_topo_fe','uprights_r1')
tree(C+'/MR003/03_analysis/topo','08_components_topo_fe','03_analysis/topo')
files(C+'/closeout/MR003A_IA_*','08_components_topo_fe','closeout')
tree(C+'/MR003/04_sim/mc','09_mc_sensitivity','04_sim/mc'); tree(D+'/mhb/rad','09_mc_sensitivity','runs_dev/mhb_rad')
tree(C+'/MR003/03_analysis/cfd','10_cfd','03_analysis/cfd',zipok=True); tree(C+'/cfd','10_cfd','MR003_CAD/cfd',zipok=True)
files(C+'/MR003/00_admin/MR003-ADM-COMPLIANCE*','11_compliance','00_admin')
files(C+'/MR003/00_admin/MR003-ADM-OPENITEMS-DATA-r04.csv','11_compliance','00_admin'); files(C+'/MR003/00_admin/MR003-ADM-REGISTER-DATA-r05.csv','11_compliance','00_admin')
tree(C+'/MR003/00_admin/compliance_figs','11_compliance','00_admin/compliance_figs')
tree(C+'/compliance_r3','11_compliance','compliance_r3'); files(C+'/closeout/MR003A_RULES_004*','11_compliance','closeout')
tree(C+'/deck_figs','12_figures','existing/deck_figs'); tree(C+'/closeout/figs','12_figures','existing/closeout_figs'); tree(C+'/MR003/07_deck','12_figures','existing/07_deck')
for p in ['MR003_THEORY_AND_METHODS.md','MR003_master_handoff_r1.md','MR003_handoff_r2_22nov.md','MR003_final_pass_plan_r0.md']: files(C+'/'+p,'13_theory','MR003_CAD')
for p in ['MR003-ADM-ONBOARDING-NOTE-r01.md','MR003-ADM-JOBMAP-DATA-r01.csv','MR003-ADM-CODEMAP-NOTE-r01.md','MR003-ADM-FILEMAP-SIM-DATA-r01.csv','MR003-ADM-FILEMAP-DATA-r01.csv']: files(C+'/MR003/00_admin/'+p,'13_theory','00_admin')
os.makedirs(DST,exist_ok=True)
with open(DST+'/_copied_manifest.csv','w',newline='') as f:
    w=csv.writer(f); w.writerow(['source_path','archive_path','bytes'])
    for s,d,z in copied: w.writerow([s.replace(H,'mnt'),d.replace(DST,'08_design_record'),z])
with open(DST+'/_skipped_index.csv','w',newline='') as f:
    w=csv.writer(f); w.writerow(['source_path','reason'])
    for s,r in skipped: w.writerow([s.replace(H,'mnt'),r])
print(len(copied), sum(z for _,_,z in copied)/1e6,'MB; skipped',len(skipped))

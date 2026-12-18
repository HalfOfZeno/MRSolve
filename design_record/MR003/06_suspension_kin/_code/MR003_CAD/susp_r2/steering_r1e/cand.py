import sys, json, math, numpy as np
exec(open('/home/claude/susp/s1e/s1e.py').read().split("if __name__")[0])
import types
# finer droop-side run: patch the tl grid to dense
src=open('/home/claude/susp/s1e/s1e.py').read().split("if __name__")[0].replace("for tl in np.radians(np.linspace(-7,8,ntl)):","for tl in np.radians(TLS):").replace("for s in np.linspace(-rack,rack,nr):","for s in RACKS:")
exec(src)
TLS=np.r_[np.linspace(-7,-3,81),np.linspace(5,8,31)]   # droop band (+ bump end)
out={}
def go(tag,TO=None,stop=27.0,scale=1.0):
    global RACKS; RACKS=[-stop,-stop+3.0,stop]
    w=run(-3.0312,TO=TO,rack=stop,tr_scale_out=scale); out[tag]={k:v for k,v in w.items() if 'rim' in k}
    print(tag,{k:v[0] for k,v in sorted(out[tag].items(),key=lambda t:t[1][0])},flush=True)
TRO=np.array([-86.819,553.334,345.328])
go('r1d cambered')
go('stop 26',stop=26.0); go('stop 25',stop=25.0)
for dy,dz in ((-1,0),(-2,0),(0,2),(-1,1),(-2,2)): go(f'TRO dY{dy} dZ{dz}',TO=TRO+[0,dy,dz])
json.dump(out,open('cand_rim.json','w'),indent=1)

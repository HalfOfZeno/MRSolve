import sys, time; sys.path.insert(0,'/home/claude/aero2/tc')
import polars as PO
t=time.time(); o=PO.rig_polar(0.48,(4,24),rots=(0,),V=15,ncrit=9,split=(0.57,0.43),te=(3,2),names=('fwmain','fwflap')); print('2el',time.time()-t, o['cx'],o['dz'],[(q['rot'],q['Clc'],q['Cdc'],q['res']) for q in o['pol']])
t=time.time(); o=PO.rig_polar(0.48,(4,20,40),rots=(0,),V=15,ncrit=9,split=(0.5,0.28,0.22),te=(3,2,2),names=('m3','f13','f23')); print('3el',time.time()-t, o['cx'],o['dz'],[(q['rot'],q['Clc'],q['Cdc'],q['res'],q['aeq']) for q in o['pol']])

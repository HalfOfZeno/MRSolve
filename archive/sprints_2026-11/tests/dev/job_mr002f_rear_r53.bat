@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR002F_AXLE','rear'); setenv('MR002F_SEED','generic'); setenv('MR002F_NSTARTS','12'); setenv('MR002F_RNG','53');  run('tests/dev/dev_mr002f_corner.m')" > tests\results\mr002f_rear_r53.log 2>&1

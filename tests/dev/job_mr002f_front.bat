@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR002F_AXLE','front'); setenv('MR002F_SEED','generic'); run('tests/dev/dev_mr002f_corner.m')" > tests\results\mr002f_front_generic.log 2>&1

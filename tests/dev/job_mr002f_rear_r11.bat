@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR002F_AXLE','rear'); setenv('MR002F_SEED','generic'); setenv('MR002F_NSTARTS','5'); setenv('MR002F_RNG','11'); run('tests/dev/dev_mr002f_corner.m')" > tests\results\mr002f_rear_r11.log 2>&1

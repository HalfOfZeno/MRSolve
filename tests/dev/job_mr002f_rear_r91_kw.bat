@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR002F_AXLE','rear'); setenv('MR002F_NSTARTS','12'); setenv('MR002F_RNG','91'); setenv('MR002F_STAGES','actuation'); setenv('MR002F_KW','ref'); setenv('MR002F_SEEDFILE','solve_rear_generic_r11.mat'); setenv('MR002F_TAG','_kw'); run('tests/dev/dev_mr002f_corner.m')" > tests\results\mr002f_rear_r91_kw.log 2>&1

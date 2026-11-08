@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR002F_AXLE','front'); setenv('MR002F_NSTARTS','12'); setenv('MR002F_RNG','90'); setenv('MR002F_STAGES','actuation'); setenv('MR002F_KW','ref'); setenv('MR002F_BEND','12'); setenv('MR002F_RACK','mc'); setenv('MR002F_SEEDFILE','solve_front_design_r90.mat'); setenv('MR002F_TAG','_kw'); run('tests/dev/dev_mr002f_corner.m')" > tests\results\mr002f_front_r90_kw.log 2>&1

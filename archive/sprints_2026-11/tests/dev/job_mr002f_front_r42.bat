@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR002F_AXLE','front'); setenv('MR002F_SEED','generic'); setenv('MR002F_NSTARTS','5'); setenv('MR002F_RNG','42'); setenv('MR002F_ACK','2'); setenv('MR002F_ACKLO','35'); setenv('MR002F_BEND','0'); setenv('MR002F_RACK','mc'); setenv('MR002F_SEEDFILE','solve_front_generic_r21.mat'); run('tests/dev/dev_mr002f_corner.m')" > tests\results\mr002f_front_r42.log 2>&1

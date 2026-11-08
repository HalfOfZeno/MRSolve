@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR002F_AXLE','front'); setenv('MR002F_SEED','generic'); setenv('MR002F_NSTARTS','12'); setenv('MR002F_RNG','52'); setenv('MR002F_ACK','3'); setenv('MR002F_ACKLO','35'); setenv('MR002F_RACK','mc'); run('tests/dev/dev_mr002f_corner.m')" > tests\results\mr002f_front_r52.log 2>&1

@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR002F_AXLE','front'); run('tests/dev/dev_mr002f_corner.m')" > tests\results\mr002f_front.log 2>&1

@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR005F_AXLE','front'); setenv('MR005F_SEED','generic'); setenv('MR005F_ORDER','rctrail'); run('tests/dev/dev_mr005f_corner.m')" > tests\results\mr005f_front_rctrail.log 2>&1

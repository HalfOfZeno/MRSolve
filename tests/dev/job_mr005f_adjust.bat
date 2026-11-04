@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR005F_FRONT','solve_front_final.mat'); setenv('MR005F_REAR','solve_rear_final.mat'); run('tests/dev/dev_mr005f_adjust.m')" > tests\results\mr005f_adjust.log 2>&1

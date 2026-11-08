@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR002F_FRONT','solve_front_car_r90_kw.mat'); setenv('MR002F_REAR','solve_rear_car_r91_kw.mat'); setenv('MR002F_BARS','613 375; 525 313; 438 250'); run('tests/dev/dev_mr002f_barcheck.m')" > tests\results\mr002f_barcheck_pair.log 2>&1

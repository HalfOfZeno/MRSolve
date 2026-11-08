@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR005F_FRONT','solve_front_final.mat'); setenv('MR005F_K','4800'); run('tests/dev/dev_mr005f_ktest.m')" > tests\results\mr005f_k4800.log 2>&1

@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR005F_S1','seed'); setenv('MR005F_L0','1530'); run('tests/dev/dev_mr005f_stage1.m')" > tests\results\mr005f_s1_L1530.log 2>&1

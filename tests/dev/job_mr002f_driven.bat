@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR002F_FRONT','%~1'); setenv('MR002F_REAR','%~2'); run('tests/dev/dev_mr002f_driven.m')" > tests\results\mr002f_driven_%~n1__%~n2.log 2>&1

@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR003_FF=0.428
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr003_ff7dof.m')" > tests\results\mr003_ff7dof_4.log 2>&1

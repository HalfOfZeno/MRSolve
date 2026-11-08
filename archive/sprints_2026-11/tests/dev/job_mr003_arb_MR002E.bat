@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR003_CAR=MR002E
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr003_arb7dof.m')" > tests\results\mr003_arb_MR002E.log 2>&1

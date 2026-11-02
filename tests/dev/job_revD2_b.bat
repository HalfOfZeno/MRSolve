@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR002_TAG=b
set MR002_SEED=car
set MR002_TIEX0=1450
set MR002_TIEX1=1550
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr002_revD2_rear.m')" > tests\results\mr002_revD2_b.log 2>&1

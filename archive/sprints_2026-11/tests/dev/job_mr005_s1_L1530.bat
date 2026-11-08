@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR005_L0=1530
set MR005_TAG=L1530
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr005_stage1.m')" > tests\results\mr005_stage1_L1530.log 2>&1

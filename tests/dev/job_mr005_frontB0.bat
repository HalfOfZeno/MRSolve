@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR005_B_SHIFT=0
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr005_frontB.m')" > tests\results\mr005_frontB0.log 2>&1

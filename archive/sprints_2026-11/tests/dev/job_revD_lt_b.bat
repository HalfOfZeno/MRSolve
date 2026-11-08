@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR002_TAG=b
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr002_revD_laptime2.m')" > tests\results\mr002_revD_lt_b.log 2>&1

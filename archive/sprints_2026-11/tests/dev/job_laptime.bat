@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr002_revC_laptime.m')" > tests\results\mr002_revC_laptime.log 2>&1

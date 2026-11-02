@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR003_LEAN=8.0
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr003_leanscan.m')" > tests\results\mr003_lean80.log 2>&1

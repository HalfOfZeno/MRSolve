@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR004_EXPORT_ONLY=1
set MR004_FRONTS=-tray
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr004_stage3.m')" > tests\results\mr004_stage3_v1.log 2>&1

@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR004_EXPORT_ONLY=1
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr004_stage3.m')" > tests\results\mr004_stage3_prov.log 2>&1

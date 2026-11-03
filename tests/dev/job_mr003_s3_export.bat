@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR003_PICK=front_generic+rear_generic
set MR003_EXPORT_ONLY=1
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr003_stage3.m')" > tests\results\mr003_stage3_v2b.log 2>&1

@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr003_stage2c_frontbay.m')" > tests\results\mr003_s2c.log 2>&1
set MR003_PICK=front_generic+rear_generic
set MR003_EXPORT_ONLY=1
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr003_stage3.m')" > tests\results\mr003_stage3_v3.log 2>&1

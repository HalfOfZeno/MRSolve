@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR003_PICK=front_generic+rear_generic
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr003_stage3.m')" > tests\results\mr003_stage3_f.log 2>&1

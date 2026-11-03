@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr003_stage4_setup.m')" > tests\results\mr003_stage4_setup.log 2>&1

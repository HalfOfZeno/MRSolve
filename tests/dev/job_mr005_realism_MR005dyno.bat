@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR005_REAL=MR005dyno
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr005_realism.m')" > tests\results\mr005_realism_MR005dyno.log 2>&1

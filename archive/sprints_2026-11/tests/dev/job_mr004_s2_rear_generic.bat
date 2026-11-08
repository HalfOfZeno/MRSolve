@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR004_AXLE=rear
set MR004_SEED=generic
set MR004_NSTARTS=12
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr004_stage2.m')" > tests\results\mr004_s2_rear_generic.log 2>&1

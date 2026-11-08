@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR004_AXLE=front
set MR004_SEED=generic
set MR004_VARIANT=heel
set MR004_NSTARTS=12
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr004_stage2.m')" > tests\results\mr004_s2_front_generic_heel.log 2>&1

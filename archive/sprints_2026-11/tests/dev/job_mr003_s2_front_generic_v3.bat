@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR003_LAYOUT=MR003_layout.mat
set MR003_AXLE=front
set MR003_SEED=generic
set MR003_NSTARTS=16
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr003_stage2.m')" > tests\results\mr003_s2_front_generic_v3.log 2>&1

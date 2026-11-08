@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR005_AXLE=front
set MR005_SEED=car
set MR005_NSTARTS=8
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr005_stage2.m')" > tests\results\mr005_s2_front_car.log 2>&1

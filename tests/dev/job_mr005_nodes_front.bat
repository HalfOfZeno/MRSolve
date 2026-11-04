@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR005_NODES_AXLE=front
set MR005_NODES_FRONT=solve_front_car.mat
set MR005_NODES_REAR=solve_rear_MR004.mat
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr005_nodes.m')" > tests\results\mr005_nodes_front.log 2>&1

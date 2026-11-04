@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR004_NODES_AXLE=front
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr004_stage2b_nodes.m')" > tests\results\mr004_s2b_nodes_front.log 2>&1

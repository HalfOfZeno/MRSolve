@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR005_BENCH=MR002E
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr005_bench.m')" > tests\results\mr005_bench_MR002E.log 2>&1

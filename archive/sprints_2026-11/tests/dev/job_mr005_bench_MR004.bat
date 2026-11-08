@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR005_BENCH=MR004
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr005_bench.m')" > tests\results\mr005_bench_MR004.log 2>&1

@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR003_FF=0.447
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr003_7dofdiag.m')" > tests\results\mr003_diag_0.447.log 2>&1

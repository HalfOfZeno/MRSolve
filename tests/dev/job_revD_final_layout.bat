@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR002_MODE=layout
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr002_revD_final.m')" > tests\results\mr002_revD_final_layout.log 2>&1

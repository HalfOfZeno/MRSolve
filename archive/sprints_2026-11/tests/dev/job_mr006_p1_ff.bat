@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR006_P1','ff'); run('tests/dev/dev_mr006_p1.m')" > tests\results\mr006_p1_ff.log 2>&1

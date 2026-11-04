@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR005F_SEED','mr005'); setenv('MR005F_NSTARTS','10'); run('tests/dev/dev_mr005f_front.m')" > tests\results\mr005f_front_mr005.log 2>&1

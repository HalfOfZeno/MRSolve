@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR005_MAXSKU=3
set MR005_FAMILY=imperial
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr005_frame.m')" > tests\results\mr005_frame_imperial_3.log 2>&1

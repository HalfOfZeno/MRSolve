@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR005_MAXSKU=4
set MR005_FAMILY=imperial
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr005_frame.m')" > tests\results\mr005_frame_imperial_4.log 2>&1

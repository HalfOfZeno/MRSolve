@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mmdgrid_probe.m')" > tests\results\mmdgrid_probe.log 2>&1

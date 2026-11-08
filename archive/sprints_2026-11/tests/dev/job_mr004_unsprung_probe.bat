@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr004_unsprung_probe.m')" > tests\results\mr004_unsprung_probe.log 2>&1

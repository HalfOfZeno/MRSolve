@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('FUND_AXLE','front'); setenv('FUND_SEED','car'); run('tests/dev/dev_fund_corner.m')" > tests\results\fund_front_car.log 2>&1

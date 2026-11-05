@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR002F_TEST','0'); setenv('MR002F_FRONTS','car_r4[1-4]'); setenv('MR002F_REARS','r11'); run('tests/dev/dev_mr002f_build.m'); run('tests/dev/dev_mr002f_export.m'); run('tests/dev/dev_mr002f_readme.m')" > tests\results\mr002f_build.log 2>&1

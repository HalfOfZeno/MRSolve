@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR002F_TEST','0'); setenv('MR002F_SKIPSCORE','1'); setenv('MR002F_FRONTS','car_r90_kw'); setenv('MR002F_REARS','car_r91_kw'); run('tests/dev/dev_mr002f_build.m'); run('tests/dev/dev_mr002f_export.m'); run('tests/dev/dev_mr002f_readme.m')" > tests\results\mr002f_build_fast.log 2>&1

@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR005F_TAG','final_C'); setenv('MR005F_REL','R2'); run('tests/dev/dev_mr005f_package.m')" > tests\results\mr005f_pkg_final_C.log 2>&1

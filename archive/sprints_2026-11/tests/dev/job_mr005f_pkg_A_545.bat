@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR005F_TAG','A_545'); setenv('MR005F_REL','R2_A'); run('tests/dev/dev_mr005f_package.m')" > tests\results\mr005f_pkg_A_545.log 2>&1

@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR005F_FRONT','A'); setenv('MR005F_REAR','MR004'); setenv('MR005F_TAG','A_545'); setenv('MR005F_FAMILY','auto'); run('tests/dev/dev_mr005f_frame.m')" > tests\results\mr005f_frame_A_545.log 2>&1

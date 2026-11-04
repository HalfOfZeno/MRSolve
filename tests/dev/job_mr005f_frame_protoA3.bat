@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR005F_FRONT','A'); setenv('MR005F_TAG','protoA3'); setenv('MR005F_FAMILY','metric'); setenv('MR005F_DEBUG','1'); run('tests/dev/dev_mr005f_frame.m')" > tests\results\mr005f_frame_protoA3.log 2>&1

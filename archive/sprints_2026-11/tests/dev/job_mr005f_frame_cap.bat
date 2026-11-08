@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR005F_FRONT','fallback_front_capTest.mat'); setenv('MR005F_REAR','solve_rear_final.mat'); setenv('MR005F_TAG','final_cap'); setenv('MR005F_FAMILY','auto'); run('tests/dev/dev_mr005f_frame.m')" > tests\results\mr005f_frame_final_cap.log 2>&1

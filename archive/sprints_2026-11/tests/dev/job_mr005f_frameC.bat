@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; setenv('MR005F_NODES_IN','rctrail_slid.mat'); setenv('MR005F_NODES_OUT','rctrail_C.mat'); setenv('MR005F_NODES_MODES','C'); run('tests/dev/dev_mr005f_nodes.m'); setenv('MR005F_FRONT','rctrail_C.mat'); setenv('MR005F_REAR','solve_rear_final.mat'); setenv('MR005F_TAG','final_C'); setenv('MR005F_FAMILY','auto'); run('tests/dev/dev_mr005f_frame.m')" > tests\results\mr005f_frame_final_C.log 2>&1

@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR004_FRONTS=tray
set MR004_REQUIRE_NC=1
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr004_stage3.m')" > tests\results\mr004_stage3_v2.log 2>&1
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr004_stage4_setup.m')" > tests\results\mr004_stage4_setup.log 2>&1
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr004_stage5.m')" > tests\results\mr004_stage5.log 2>&1

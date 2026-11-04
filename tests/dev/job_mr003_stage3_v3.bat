@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
set MR003_EXPORT_ONLY=1
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr003_stage3.m')" > tests\results\mr003_stage3_v3.log 2>&1
set MR003_EXPORT_ONLY=
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr003_envelopes.m')" > tests\results\mr003_envelopes.log 2>&1
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr003_stage3.m')" > tests\results\mr003_stage3_v3full.log 2>&1
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr003_stage4_setup.m')" > tests\results\mr003_stage4_setup.log 2>&1
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; run('tests/dev/dev_mr003_stage5.m')" > tests\results\mr003_stage5.log 2>&1

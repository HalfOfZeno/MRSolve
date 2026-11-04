@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
rem MR004 v2 step 1 (4 Nov 2026): actuation node windows + frame-tube clearance re-solve, fronts and rears in parallel.
rem The v2 frame / tube sizing (job_mr004_stage3_v2b.bat) is launched by hand after the load-case corrections.
start "" /b cmd /c C:\Users\yoges\Documents\FSAE_SimSuite\tests\dev\job_mr004_s2b_nodes_rear.bat
call C:\Users\yoges\Documents\FSAE_SimSuite\tests\dev\job_mr004_s2b_nodes_front.bat

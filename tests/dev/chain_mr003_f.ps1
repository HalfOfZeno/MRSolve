# MR003 chain F (4 Nov 2026): chain E was killed at 01:44 local (MCP host restart) mid stage 3. Re-run stage 3 on the
# load-first pick with the v2c actuation (CAD export first), then stage 4 (per-event setup), then stage 5 (driveline /
# Endurance / Efficiency). Launched from Task Scheduler so it is not a child of the MCP MATLAB session.
$R = 'C:\Users\yoges\Documents\FSAE_SimSuite'
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage3_f.bat" -WindowStyle Hidden -Wait
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage4_setup.bat" -WindowStyle Hidden -Wait
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage5.bat" -WindowStyle Hidden -Wait

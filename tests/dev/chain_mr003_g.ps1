# MR003 chain G (4 Nov 2026, user: re-solve the FRONT corner only): pedal-box layout -> 2 front solves (wishbones free, rack
# above the pedal box, rocker under the upper FBHS, keep-outs) -> stage 3 (rear solves of v2c untouched) -> envelopes.
$R = 'C:\Users\yoges\Documents\FSAE_SimSuite'
Start-Process cmd.exe -ArgumentList '/c', "`"E:\MATLAB\R2026a\bin\matlab.exe`" -batch `"cd('$R'); setup; run('tests/dev/dev_mr003_stage1m_pedal.m')`" > $R\tests\results\mr003_stage1m.log 2>&1" -WindowStyle Hidden -Wait
foreach ($s in @('generic', 'car')) { Copy-Item "$R\reports\MR003\solve_front_$s.mat" "$R\reports\MR003\solve_front_${s}_v2c_full.mat" -Force }
$p = foreach ($s in @('generic', 'car')) { Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_s2_front_${s}_v3.bat" -WindowStyle Hidden -PassThru }
$p | Wait-Process
$env:MR003_EXPORT_ONLY = '1'
Start-Process cmd.exe -ArgumentList '/c', "cd /d $R && E:\MATLAB\R2026a\bin\matlab.exe -batch `"setup; run('tests/dev/dev_mr003_stage3.m')`" > $R\tests\results\mr003_stage3_v3.log 2>&1" -WindowStyle Hidden -Wait
$env:MR003_EXPORT_ONLY = ''
Start-Process cmd.exe -ArgumentList '/c', "cd /d $R && E:\MATLAB\R2026a\bin\matlab.exe -batch `"setup; run('tests/dev/dev_mr003_envelopes.m')`" > $R\tests\results\mr003_envelopes.log 2>&1" -WindowStyle Hidden -Wait
# after the CAD package: the rest of stage 3 (benchmark, compliance, 7-DOF, CoP), stage 4 (setup), stage 5 (driveline / Endurance / Efficiency)
Start-Process cmd.exe -ArgumentList '/c', "cd /d $R && E:\MATLAB\R2026a\bin\matlab.exe -batch `"setup; run('tests/dev/dev_mr003_stage3.m')`" > $R\tests\results\mr003_stage3_v3full.log 2>&1" -WindowStyle Hidden -Wait
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage4_setup.bat" -WindowStyle Hidden -Wait
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage5.bat" -WindowStyle Hidden -Wait

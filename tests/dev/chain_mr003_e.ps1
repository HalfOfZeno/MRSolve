# MR003 chain E (3 Nov 2026): tolerance-aware layout (1l) -> 4 suspension solves -> stage 3 (CAD export first) -> stage 4.
$R = 'C:\Users\yoges\Documents\FSAE_SimSuite'
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage1l.bat" -WindowStyle Hidden -Wait
$t = Get-Content "$R\tests\results\mr003_stage1l.log" -Raw -Encoding UTF8
if ($t -notmatch 'STAGE1J DONE') { exit 2 }
$p = foreach ($j in @('front_generic', 'front_car', 'rear_generic', 'rear_car')) { Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_s2_$j.bat" -WindowStyle Hidden -PassThru }
$p | Wait-Process
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage3.bat" -WindowStyle Hidden -Wait
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage4_setup.bat" -WindowStyle Hidden -Wait

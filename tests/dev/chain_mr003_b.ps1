# MR003 chain B (3 Nov 2026): stage 1j2 -> (stage 1k || 4 suspension solves) -> stage 3. Stops on error.
$R = 'C:\Users\yoges\Documents\FSAE_SimSuite'
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage1j2.bat" -WindowStyle Hidden -Wait
$t = Get-Content "$R\tests\results\mr003_stage1j2.log" -Raw -Encoding UTF8
if ($t -notmatch 'STAGE1J DONE') { exit 2 }
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage1k.bat" -WindowStyle Hidden
$jobs = @('front_generic', 'front_car', 'rear_generic', 'rear_car')
$p = foreach ($j in $jobs) { Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_s2_$j.bat" -WindowStyle Hidden -PassThru }
$p | Wait-Process
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage3.bat" -WindowStyle Hidden -Wait

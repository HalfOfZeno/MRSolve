# MR003 chain C (3 Nov 2026): re-solve the two FRONT corners (T.1.2-clear actuation box) -> stage 3 (rear solves kept).
$R = 'C:\Users\yoges\Documents\FSAE_SimSuite'
$p = foreach ($j in @('front_generic', 'front_car')) { Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_s2_$j.bat" -WindowStyle Hidden -PassThru }
$p | Wait-Process
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage3.bat" -WindowStyle Hidden -Wait

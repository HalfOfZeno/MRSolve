# MR003 chain D (3 Nov 2026): all four corners re-solved (tabs 14..25 for 5/16" rod ends, T.1.2-clear front actuation) -> stage 3.
$R = 'C:\Users\yoges\Documents\FSAE_SimSuite'
$p = foreach ($j in @('front_generic', 'front_car', 'rear_generic', 'rear_car')) { Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_s2_$j.bat" -WindowStyle Hidden -PassThru }
$p | Wait-Process
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage3.bat" -WindowStyle Hidden -Wait

# MR004 chain C (4 Nov 2026): v2 (pass 2, pedal tray). Wait for chain B's stage 3 and the tray fronts -> stage 3 full on the
# tray fronts -> stage 4 setups -> stage 5 driveline.
$R = 'C:\Users\yoges\Documents\FSAE_SimSuite'
function Wait-Jobs($pat) { while ($true) { $e = Get-CimInstance Win32_Process | Where-Object { $_.Name -eq 'cmd.exe' -and $_.CommandLine -like $pat }; if (-not $e) { break }; Start-Sleep -Seconds 60 } }
Start-Sleep -Seconds 60
Wait-Jobs '*job_mr004_s2_*'
Wait-Jobs '*job_mr004_stage3_v1*'
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr004_stage3_v2.bat" -WindowStyle Hidden -Wait

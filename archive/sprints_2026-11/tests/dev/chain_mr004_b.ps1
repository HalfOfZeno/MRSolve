# MR004 chain B (4 Nov 2026): v1 package. Wait for the rear re-solves -> launch the tray car front -> wait for the bs08 fronts
# -> stage 3 export-only on the non-tray fronts -> copy the package to reports/MR004/v1.
$R = 'C:\Users\yoges\Documents\FSAE_SimSuite'
function Wait-Jobs($pat) { while ($true) { $e = Get-CimInstance Win32_Process | Where-Object { $_.Name -eq 'cmd.exe' -and $_.CommandLine -like $pat }; if (-not $e) { break }; Start-Sleep -Seconds 60 } }
Start-Sleep -Seconds 20
Wait-Jobs '*job_mr004_s2_rear_*'
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr004_s2_front_car_tray.bat" -WindowStyle Hidden
Wait-Jobs '*_bs08.bat*'
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr004_stage3_v1.bat" -WindowStyle Hidden -Wait
New-Item -ItemType Directory -Force -Path "$R\reports\MR004\v1" | Out-Null
Get-ChildItem "$R\reports\MR004" -File | Where-Object { $_.Extension -in '.csv', '.txt', '.mat' -and $_.Name -notlike 'solve_*' } | Copy-Item -Destination "$R\reports\MR004\v1" -Force

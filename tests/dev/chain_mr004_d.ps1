# MR004 chain D (4 Nov 2026): v2 sizing on the fixed actuation. Wait for the node / clearance / transmission-angle
# actuation re-solves (job_mr004_s2b_nodes_front / _rear) -> stage 3 v2 (every review fix) -> stage 4 setups -> stage 5.
$R = 'C:\Users\yoges\Documents\FSAE_SimSuite'
function Wait-Jobs($pat) { while ($true) { $e = Get-CimInstance Win32_Process | Where-Object { $_.Name -eq 'cmd.exe' -and $_.CommandLine -like $pat }; if (-not $e) { break }; Start-Sleep -Seconds 60 } }
Start-Sleep -Seconds 30
Wait-Jobs '*job_mr004_s2b_nodes_*'
Wait-Jobs '*job_mr004_stage3_v2.bat*'
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr004_stage3_v2b.bat" -WindowStyle Hidden -Wait

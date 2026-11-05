$d = 'C:\Users\yoges\Documents\FSAE_SimSuite\reports\MR002F'
$need = @('solve_front_generic_r21.mat','solve_front_generic_r22.mat','solve_front_generic_r23.mat','solve_front_generic_r24.mat','solve_rear_generic_r11.mat','solve_rear_generic_r12.mat')
for ($i = 0; $i -lt 240; $i++) { $ok = $true; foreach ($n in $need) { if (-not (Test-Path (Join-Path $d $n))) { $ok = $false } }; if ($ok) { break }; Start-Sleep -Seconds 20 }
Start-Sleep -Seconds 20
"$(Get-Date -Format HH:mm:ss) all solves present=$ok, launching build" | Out-File -Append C:\Users\yoges\Documents\FSAE_SimSuite\tests\results\mr002f_buildwait.log
Start-Process -WindowStyle Minimized -FilePath 'C:\Users\yoges\Documents\FSAE_SimSuite\tests\dev\job_mr002f_build.bat'

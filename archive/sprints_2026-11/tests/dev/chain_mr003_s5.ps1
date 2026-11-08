# waits for chain E (stage 4 done, or stage 3 done if stage 4 errors) then runs stage 5 (driveline + Endurance/Efficiency)
$R = 'C:\Users\yoges\Documents\FSAE_SimSuite'
Start-Sleep -Seconds 120
while ($true) {
  $e = Get-CimInstance Win32_Process | Where-Object { $_.CommandLine -like '*chain_mr003_e*' }
  if (-not $e) { break }; Start-Sleep -Seconds 60 }
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage5.bat" -WindowStyle Hidden

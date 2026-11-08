# MR004 chain A (4 Nov 2026): waits for the four MR004 corner solves (dev_mr004_stage2 processes), then job_mr004_stage3.bat
# (pick + CAD export + frame members -> stage 4 setups -> stage 5 driveline).
$R = 'C:\Users\yoges\Documents\FSAE_SimSuite'
Start-Sleep -Seconds 30
while ($true) {
  $e = Get-CimInstance Win32_Process | Where-Object { $_.CommandLine -like '*dev_mr004_stage2.m*' }
  if (-not $e) { break }; Start-Sleep -Seconds 60 }
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr004_stage3.bat" -WindowStyle Hidden -Wait

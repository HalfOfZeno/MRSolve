# MR003 chain G2: waits for the two v3 front solves (dev_mr003_stage2 processes), then job_mr003_stage3_v3.bat
# (CAD export -> envelopes -> full stage 3 -> stage 4 -> stage 5). Replaces chain G's tail (quoting bug).
$R = 'C:\Users\yoges\Documents\FSAE_SimSuite'
Start-Sleep -Seconds 30
while ($true) {
  $e = Get-CimInstance Win32_Process | Where-Object { $_.CommandLine -like '*dev_mr003_stage2.m*' }
  if (-not $e) { break }; Start-Sleep -Seconds 60 }
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage3_v3.bat" -WindowStyle Hidden -Wait

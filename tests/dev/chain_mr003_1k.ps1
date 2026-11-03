$R = 'C:\Users\yoges\Documents\FSAE_SimSuite'
while ($true) { $t = Get-Content "$R\tests\results\mr003_stage1j.log" -Raw -Encoding UTF8
  if ($t -match 'STAGE1J DONE') { break }; if ($t -match 'ERROR: MATLAB error') { exit 1 }; Start-Sleep -Seconds 30 }
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage1k.bat" -WindowStyle Hidden

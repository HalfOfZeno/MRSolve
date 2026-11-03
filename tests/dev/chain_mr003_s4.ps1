$R = 'C:\Users\yoges\Documents\FSAE_SimSuite'
while ($true) { $t = Get-Content "$R\tests\results\mr003_stage3.log" -Raw -Encoding UTF8
  if ($t -match 'STAGE3 DONE') { break }; if ($t -match 'ERROR: MATLAB error') { break }; Start-Sleep -Seconds 60 }
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage4_setup.bat" -WindowStyle Hidden

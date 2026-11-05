$f = 'C:\Users\yoges\Documents\FSAE_SimSuite\reports\MR005F\solve_front_generic_rcroll.mat'
for ($i = 0; $i -lt 180; $i++) { if (Test-Path $f) { break }; Start-Sleep -Seconds 20 }
Start-Sleep -Seconds 30
"$(Get-Date -Format HH:mm:ss) rcroll found=$(Test-Path $f), launching final" | Out-File -Append C:\Users\yoges\Documents\FSAE_SimSuite\tests\results\mr005f_finalwait.log
Start-Process -WindowStyle Minimized -FilePath 'C:\Users\yoges\Documents\FSAE_SimSuite\tests\dev\job_mr005f_final.bat'

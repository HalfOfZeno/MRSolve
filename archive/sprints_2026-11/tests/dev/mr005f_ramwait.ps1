$d = 'C:\Users\yoges\Documents\FSAE_SimSuite\tests\dev'
for ($i = 0; $i -lt 360; $i++) { $f = (Get-CimInstance Win32_OperatingSystem).FreePhysicalMemory / 1MB; if ($f -ge 3.0) { break }; Start-Sleep -Seconds 20 }
"$(Get-Date -Format HH:mm:ss) free $f GB, launching" | Out-File -Append C:\Users\yoges\Documents\FSAE_SimSuite\tests\results\mr005f_ramwait.log
Start-Process -WindowStyle Minimized -FilePath "$d\job_mr005f_front_rcroll.bat"; Start-Sleep -Seconds 90
Start-Process -WindowStyle Minimized -FilePath "$d\job_mr005f_front_rctrail.bat"

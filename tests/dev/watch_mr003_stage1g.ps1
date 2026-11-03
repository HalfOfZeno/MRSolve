# Waits for the stage-1g FREE run (its block ends with "direct calibrated points"), then stops the held-lean runs
# (lean 8 / 9 - superseded by the stage-1g2 lean bisection) and launches stage 1g2. 3 Nov 2026.
$log = 'C:\Users\yoges\Documents\FSAE_SimSuite\tests\results\mr003_stage1g.log'
while ($true) {
  $t = (Get-Content $log -Raw -Encoding UTF8) -replace "`0", ''
  if ($t -match '== free[\s\S]*?direct calibrated points') { break }
  if ($t -match 'ERROR: MATLAB error') { exit 1 }
  Start-Sleep -Seconds 30
}
Start-Sleep -Seconds 5
taskkill /T /F /PID 16184 | Out-Null
Start-Sleep -Seconds 10
Start-Process -FilePath 'cmd.exe' -ArgumentList '/c', 'C:\Users\yoges\Documents\FSAE_SimSuite\tests\dev\job_mr003_stage1g2.bat' -WindowStyle Hidden

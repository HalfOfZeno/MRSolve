# MR003 pipeline chain (3 Nov 2026): stage 1i -> stage 1j -> 4 suspension solves (parallel) -> stage 3. Stops on error.
$R = 'C:\Users\yoges\Documents\FSAE_SimSuite'
function WaitFor($log, $ok) {
  while ($true) {
    if (Test-Path $log) { $t = Get-Content $log -Raw -Encoding UTF8
      if ($t -match $ok) { return $true }
      if ($t -match 'ERROR: MATLAB error') { return $false } }
    Start-Sleep -Seconds 30 }
}
if (-not (WaitFor "$R\tests\results\mr003_stage1i.log" 'STAGE1I DONE')) { exit 1 }
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage1j.bat" -WindowStyle Hidden -Wait
if (-not (WaitFor "$R\tests\results\mr003_stage1j.log" 'STAGE1J DONE')) { exit 2 }
$jobs = @('front_generic', 'front_car', 'rear_generic', 'rear_car')
$p = foreach ($j in $jobs) { Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_s2_$j.bat" -WindowStyle Hidden -PassThru }
$p | Wait-Process
Start-Process cmd.exe -ArgumentList '/c', "$R\tests\dev\job_mr003_stage3.bat" -WindowStyle Hidden -Wait

# chain_mr005_b (4 Nov 2026): MR005 stage 2 -> 3a (frame-in-the-loop pick) -> 3b (tube-size sweep) -> 3c (package +
# benchmark) -> stage 4 setup, stage 5 driveline and the 7-DOF realism runs in parallel (memory: <= 8 MATLAB processes).
$root = 'C:\Users\yoges\Documents\FSAE_SimSuite'; $r = "$root\reports\MR005"; $d = "$root\tests\dev"; $log = "$root\tests\results\chain_mr005_b.log"
"start $(Get-Date)" | Out-File $log
$need = 'solve_front_car.mat', 'solve_front_generic.mat', 'solve_rear_car.mat', 'solve_rear_generic.mat', 'stage3ctx.mat'
while (($need | Where-Object { -not (Test-Path "$r\$_") }).Count -gt 0) { Start-Sleep 30 }
Start-Sleep 5; "stage 2 + ctx done $(Get-Date)" | Out-File $log -Append
& cmd /c "$d\job_mr005_stage3a.bat"
if (-not (Test-Path "$r\stage3a.mat")) { "STAGE3A FAILED $(Get-Date)" | Out-File $log -Append; exit 1 }
"3a done $(Get-Date)" | Out-File $log -Append
& cmd /c "$d\job_mr005_sku_sweep.bat"
"sweep done $(Get-Date)" | Out-File $log -Append
& cmd /c "$d\job_mr005_stage3c.bat"
if (-not (Test-Path "$r\MR005_frame.mat")) { "STAGE3C FAILED $(Get-Date)" | Out-File $log -Append; exit 1 }
"3c done $(Get-Date)" | Out-File $log -Append
foreach ($j in 'job_mr005_realism_MR005', 'job_mr005_stage5') { Start-Process cmd -ArgumentList "/c $d\$j.bat" -WindowStyle Minimized; Start-Sleep 3 }
& cmd /c "$d\job_mr005_stage4_setup.bat"
"4 done $(Get-Date)" | Out-File $log -Append
if (Test-Path "$r\stage4_setup.mat") { & cmd /c "$d\job_mr005_realism_MR005dyno.bat" }
"CHAIN B DONE $(Get-Date)" | Out-File $log -Append

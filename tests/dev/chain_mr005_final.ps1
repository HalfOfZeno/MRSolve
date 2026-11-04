# chain_mr005_final (4 Nov 2026): MR005 final - node-constrained actuation solves -> final geometry (MR005 front + MR004
# rear, each with its node solve when feasible) -> export on the relaxed basis -> imperial-first tube-size sweep with the
# topology removal on + the like-for-like (FAT 45) frame in parallel -> 3c package -> the 7-DOF check of the final car.
$root = 'C:\Users\yoges\Documents\FSAE_SimSuite'; $r = "$root\reports\MR005"; $d = "$root\tests\dev"; $t = "$root\tests\results"; $log = "$t\chain_mr005_final.log"
"start $(Get-Date)" | Out-File $log
while (-not ((Select-String -Path "$t\mr005_nodes_front.log" -Pattern 'NODES front DONE' -Quiet) -and (Select-String -Path "$t\mr005_nodes_rear.log" -Pattern 'NODES rear DONE' -Quiet))) { Start-Sleep 20 }
$env:MR005_FRONT = 'solve_front_car.mat'; if (Test-Path "$r\solve_front_N.mat") { $env:MR005_FRONT = 'solve_front_N.mat' }
$env:MR005_REAR = 'solve_rear_MR004.mat'; if (Test-Path "$r\solve_rear_N.mat") { $env:MR005_REAR = 'solve_rear_N.mat' }
"nodes done $(Get-Date): front $env:MR005_FRONT rear $env:MR005_REAR" | Out-File $log -Append
Get-ChildItem "$r\frame_*_sku*.mat" -ErrorAction SilentlyContinue | ForEach-Object { Rename-Item $_.FullName ($_.Name -replace '^frame_', 'A_frame_') -Force }
& cmd /c "$d\job_mr005_final.bat"
if (-not (Select-String -Path "$t\mr005_final.log" -Pattern 'FINAL EXPORT DONE' -Quiet)) { "FINAL EXPORT FAILED $(Get-Date)" | Out-File $log -Append; exit 1 }
"export done $(Get-Date)" | Out-File $log -Append
Start-Process cmd -ArgumentList "/c $d\job_mr005_lfl45.bat" -WindowStyle Minimized
$env:MR005_SKULIST = 'imperial:3,imperial:4,imperial:5,imperial:6,metric:5'
& cmd /c "$d\job_mr005_sku_sweep.bat"
"sweep done $(Get-Date)" | Out-File $log -Append
$n = 0; while (-not (Test-Path "$r\lfl45.mat") -and $n -lt 60) { Start-Sleep 20; $n++ }
& cmd /c "$d\job_mr005_stage3c.bat"
"3c done $(Get-Date)" | Out-File $log -Append
Start-Process cmd -ArgumentList "/c $d\job_mr005_realism_MR005.bat" -WindowStyle Minimized
"CHAIN FINAL DONE $(Get-Date)" | Out-File $log -Append

# chain_mr005_c (4 Nov 2026): the 7-DOF realism runs of the earlier cars (MR002E, MR004) once the like-for-like benches
# have finished (memory), while the MR005 corner solves run.
$root = 'C:\Users\yoges\Documents\FSAE_SimSuite'; $r = "$root\reports\MR005"; $d = "$root\tests\dev"; $log = "$root\tests\results\chain_mr005_c.log"
"start $(Get-Date)" | Out-File $log
while (-not ((Test-Path "$r\bench_MR003.mat") -and (Test-Path "$r\bench_MR004.mat"))) { Start-Sleep 30 }
Start-Process cmd -ArgumentList "/c $d\job_mr005_realism_MR004.bat" -WindowStyle Minimized
"MR004 realism launched $(Get-Date)" | Out-File $log -Append
while (-not (Test-Path "$r\bench_MR002E.mat")) { Start-Sleep 30 }
Start-Process cmd -ArgumentList "/c $d\job_mr005_realism_MR002E.bat" -WindowStyle Minimized
"MR002E realism launched $(Get-Date)" | Out-File $log -Append

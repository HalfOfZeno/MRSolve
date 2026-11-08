# chain_mr005_a (4 Nov 2026): MR005 stage 1 -> pick -> stage 2 (4 corner solves) + the stage-3 frame context.
# Waits for the three wheelbase-seed searches, runs the pick, launches the corner solves (fronts first: the long pole), then
# the frame context once the like-for-like benches have freed their memory. Launched with Start-Process powershell -File.
$root = 'C:\Users\yoges\Documents\FSAE_SimSuite'; $r = "$root\reports\MR005"; $d = "$root\tests\dev"; $log = "$root\tests\results\chain_mr005_a.log"
"start $(Get-Date)" | Out-File $log
while (-not ((Test-Path "$r\stage1_L1530.mat") -and (Test-Path "$r\stage1_L1585.mat") -and (Test-Path "$r\stage1_L1650.mat"))) { Start-Sleep 20 }
Start-Sleep 5; "stage 1 done $(Get-Date)" | Out-File $log -Append
& cmd /c "$d\job_mr005_s1pick.bat"
if (-not (Test-Path "$r\MR005_layout.mat")) { "PICK FAILED $(Get-Date)" | Out-File $log -Append; exit 1 }
"pick done $(Get-Date)" | Out-File $log -Append
foreach ($j in 'job_mr005_s2_front_car', 'job_mr005_s2_front_generic', 'job_mr005_s2_rear_car', 'job_mr005_s2_rear_generic') {
    Start-Process cmd -ArgumentList "/c $d\$j.bat" -WindowStyle Minimized; Start-Sleep 5
}
"stage 2 launched $(Get-Date)" | Out-File $log -Append
while (-not ((Test-Path "$r\bench_MR003.mat") -and (Test-Path "$r\bench_MR004.mat"))) { Start-Sleep 30 }
Start-Process cmd -ArgumentList "/c $d\job_mr005_ctx.bat" -WindowStyle Minimized
"ctx launched $(Get-Date)" | Out-File $log -Append

$root = 'C:\Users\yoges\Documents\FSAE_SimSuite'
$d = Join-Path $root 'reports\MR002F'
$log = Join-Path $root 'tests\results\mr002f_scorewait.log'
$rear = 'solve_rear_generic_r11.mat'
$fronts = @('solve_front_car_r41.mat','solve_front_car_r42.mat','solve_front_car_r43.mat','solve_front_car_r44.mat')
$started = @{}
for ($i = 0; $i -lt 480; $i++) {
  foreach ($f in $fronts) {
    if (-not $started.ContainsKey($f) -and (Test-Path (Join-Path $d $f))) {
      Start-Sleep -Seconds 15
      Start-Process -WindowStyle Minimized -FilePath 'cmd.exe' -ArgumentList '/c', "$root\tests\dev\job_mr002f_score.bat", $f, $rear
      $started[$f] = $true
      "$(Get-Date -Format HH:mm:ss) scoring $f + $rear" | Out-File -Append $log
    }
  }
  $done = 0
  foreach ($f in $fronts) { $n = [IO.Path]::GetFileNameWithoutExtension($f); if (Test-Path (Join-Path $d "score_${n}__solve_rear_generic_r11.mat")) { $done++ } }
  if ($done -eq $fronts.Count) { break }
  Start-Sleep -Seconds 15
}
"$(Get-Date -Format HH:mm:ss) scores done=$done, launching build" | Out-File -Append $log
Start-Process -WindowStyle Minimized -FilePath "$root\tests\dev\job_mr002f_build.bat"

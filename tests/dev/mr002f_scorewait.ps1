param([string]$Fronts, [string]$Rears, [string]$BuildFronts, [string]$BuildRears, [string]$Tag = 'run', [int]$Max = 2, [int]$NoBuild = 0)
# 5 Nov 2026 (MR002F): score every front x rear pair as soon as both solve files exist (job_mr002f_score.bat), then launch
# the build (job_mr002f_build.bat <front regexp> <rear regexp>). Fronts / Rears: comma-separated solve file names.
$root = 'C:\Users\yoges\Documents\FSAE_SimSuite'
$d = Join-Path $root 'reports\MR002F'
$log = Join-Path $root "tests\results\mr002f_scorewait_$Tag.log"
$F = $Fronts.Split(','); $R = $Rears.Split(',')
$started = @{}
"$(Get-Date -Format HH:mm:ss) waiting: fronts $Fronts / rears $Rears" | Out-File -Append $log
for ($i = 0; $i -lt 1440; $i++) {
  $done = 0
  foreach ($f in $F) { foreach ($r in $R) {
    $key = "$f|$r"
    $nf = [IO.Path]::GetFileNameWithoutExtension($f); $nr = [IO.Path]::GetFileNameWithoutExtension($r)
    if (Test-Path (Join-Path $d "score_${nf}__${nr}.mat")) { $done++; continue }
    # at most $Max scoring sessions at once (MathWorks licensing refused 4 batch starts beside 6 sessions: error 5001)
    $running = @(Get-CimInstance Win32_Process -Filter "Name='cmd.exe'" | Where-Object { $_.CommandLine -match 'job_mr002f_score' }).Count
    if ($running -ge $Max) { continue }
    if (-not $started.ContainsKey($key) -and (Test-Path (Join-Path $d $f)) -and (Test-Path (Join-Path $d $r))) {
      Start-Sleep -Seconds 20
      Start-Process -WindowStyle Minimized -FilePath 'cmd.exe' -ArgumentList '/c', "$root\tests\dev\job_mr002f_score.bat", $f, $r
      $started[$key] = $true
      "$(Get-Date -Format HH:mm:ss) scoring $f + $r" | Out-File -Append $log
    }
  } }
  if ($done -eq ($F.Count * $R.Count)) { break }
  Start-Sleep -Seconds 20
}
"$(Get-Date -Format HH:mm:ss) scores done=$done, build ($BuildFronts / $BuildRears) NoBuild=$NoBuild" | Out-File -Append $log
if ($NoBuild -eq 0) { Start-Process -WindowStyle Minimized -FilePath 'cmd.exe' -ArgumentList '/c', "$root\tests\dev\job_mr002f_build.bat", $BuildFronts, $BuildRears }

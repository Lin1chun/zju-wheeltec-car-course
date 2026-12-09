param([int]$Seconds = 150)
$ErrorActionPreference = 'Stop'
$sp = New-Object System.IO.Ports.SerialPort('COM5', 115200, 'None', 8, 'One')
$sp.ReadTimeout = 100
$sp.DtrEnable = $false
$sp.RtsEnable = $false
$sp.Open()
function Pump([int]$Ms) {
  $sb = New-Object System.Text.StringBuilder
  $sw = [Diagnostics.Stopwatch]::StartNew()
  while ($sw.ElapsedMilliseconds -lt $Ms) {
    $n = $sp.BytesToRead
    if ($n -gt 0) { $b = New-Object byte[] $n; [void]$sp.Read($b,0,$n); [void]$sb.Append([Text.Encoding]::UTF8.GetString($b)) }
    else { Start-Sleep -Milliseconds 8 }
  }
  $sb.ToString()
}
# 硬复位
$sp.RtsEnable = $true; Start-Sleep -Milliseconds 150; $sp.RtsEnable = $false
[void](Pump 6000)
$all = New-Object System.Text.StringBuilder
$sw = [Diagnostics.Stopwatch]::StartNew()
while ($sw.Elapsed.TotalSeconds -lt $Seconds) {
  [void]$all.Append((Pump 500))
  if (($sw.Elapsed.TotalSeconds % 30) -lt 0.6) { Write-Host ("[{0:N0}s] {1} chars" -f $sw.Elapsed.TotalSeconds, $all.Length) }
}
$txt = $all.ToString()
$lines = ($txt -split "`n") | Where-Object { $_.Trim() -ne '' }
$err = ($lines | Where-Object { $_ -match 'error|Traceback|MEM' })
Write-Host ("总行 {0}，异常/MEM 行 {1}" -f $lines.Count, $err.Count)
$err | Select-Object -First 12 | ForEach-Object { Write-Host ("  ! " + $_.Trim()) }
$frames = ($lines | Where-Object { $_ -match '^\s*\[\s*\d+\]' })
Write-Host ("帧打印 {0} 行" -f $frames.Count)
if ($frames.Count -ge 2) {
  Write-Host ("首: " + $frames[0].Trim())
  Write-Host ("尾: " + $frames[-1].Trim())
}
# 打断后读堆
$sp.Write([byte[]]@(3),0,1); Start-Sleep -Milliseconds 200
$sp.Write([byte[]]@(3),0,1); Start-Sleep -Milliseconds 400
[void](Pump 300)
$cmd = "import gc;print('FREEMEM',gc.mem_free())"
$by = [Text.Encoding]::UTF8.GetBytes($cmd + "`r`n"); $sp.Write($by,0,$by.Length)
$r = Pump 2500
Write-Host ($r -replace "`r",'')
$sp.Close()

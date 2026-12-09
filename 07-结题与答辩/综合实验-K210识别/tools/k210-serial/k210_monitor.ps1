param([int]$Seconds = 40, [switch]$SoftReset)
$ErrorActionPreference = 'Stop'
$sp = New-Object System.IO.Ports.SerialPort('COM5', 115200, 'None', 8, 'One')
$sp.ReadTimeout = 150
$sp.DtrEnable = $false
$sp.RtsEnable = $false
$sp.Open()
function Pump([int]$Ms) {
  $sw = [Diagnostics.Stopwatch]::StartNew()
  $sb = New-Object System.Text.StringBuilder
  while ($sw.ElapsedMilliseconds -lt $Ms) {
    $n = $sp.BytesToRead
    if ($n -gt 0) { $b = New-Object byte[] $n; [void]$sp.Read($b,0,$n); [void]$sb.Append([Text.Encoding]::UTF8.GetString($b)) }
    else { Start-Sleep -Milliseconds 5 }
  }
  $sb.ToString()
}
if ($SoftReset) {
  for ($i=0;$i -lt 2;$i++){ $sp.Write([byte[]]@(3),0,1); Start-Sleep -Milliseconds 120 }
  [void](Pump 400)
  $sp.Write([byte[]]@(4),0,1)
}
$sw = [Diagnostics.Stopwatch]::StartNew()
$acc = New-Object System.Text.StringBuilder
while ($sw.Elapsed.TotalSeconds -lt $Seconds) {
  $t = Pump 500
  if ($t.Length -gt 0) { [void]$acc.Append($t); Write-Host -NoNewline $t }
}
$sp.Close()
Write-Host ""
Write-Host ("=== captured {0} chars ===" -f $acc.Length)

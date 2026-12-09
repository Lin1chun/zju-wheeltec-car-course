param([int]$Seconds = 40)
$ErrorActionPreference = 'Stop'
$sp = New-Object System.IO.Ports.SerialPort('COM5', 115200, 'None', 8, 'One')
$sp.ReadTimeout = 100
$sp.DtrEnable = $false
$sp.RtsEnable = $false
$sp.Open()
$buf = ''
$sw = [Diagnostics.Stopwatch]::StartNew()
$lines = New-Object System.Collections.ArrayList
while ($sw.Elapsed.TotalSeconds -lt $Seconds) {
  $n = $sp.BytesToRead
  if ($n -gt 0) {
    $b = New-Object byte[] $n; [void]$sp.Read($b,0,$n)
    $buf += [Text.Encoding]::UTF8.GetString($b)
    while ($buf.Contains("`n")) {
      $i = $buf.IndexOf("`n")
      $line = $buf.Substring(0, $i).TrimEnd("`r")
      $buf = $buf.Substring($i + 1)
      if ($line.Length -gt 0) { [void]$lines.Add([pscustomobject]@{ t = $sw.Elapsed.TotalSeconds; s = $line }) }
    }
  } else { Start-Sleep -Milliseconds 5 }
}
$sp.Close()
$prev = $null
foreach ($l in $lines) {
  $d = if ($prev -eq $null) { 0 } else { $l.t - $prev }
  if ($l.s -match '^\s*\[\s*\d+\]' -or $l.s -match 'MEM|error|Error|Trace') {
    Write-Host ("{0,7:N2}s (+{1,6:N2}) {2}" -f $l.t, $d, $l.s)
  }
  $prev = $l.t
}
Write-Host ("lines={0}" -f $lines.Count)

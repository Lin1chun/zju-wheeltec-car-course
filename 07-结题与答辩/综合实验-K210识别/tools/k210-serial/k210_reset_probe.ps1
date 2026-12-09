param([int]$Tries = 6)
$ErrorActionPreference = 'Continue'
$sp = New-Object System.IO.Ports.SerialPort('COM5', 115200, 'None', 8, 'One')
$sp.ReadTimeout = 150
$sp.Open()
function Pump([int]$Ms) {
  $sb = New-Object System.Text.StringBuilder
  $sw = [Diagnostics.Stopwatch]::StartNew()
  while ($sw.ElapsedMilliseconds -lt $Ms) {
    $n = $sp.BytesToRead
    if ($n -gt 0) { $b = New-Object byte[] $n; [void]$sp.Read($b,0,$n); [void]$sb.Append([Text.Encoding]::UTF8.GetString($b)) }
    else { Start-Sleep -Milliseconds 10 }
  }
  $sb.ToString()
}
for ($k = 1; $k -le $Tries; $k++) {
  switch ($k % 3) {
    1 { $sp.DtrEnable = $true;  Start-Sleep -Milliseconds 120; $sp.DtrEnable = $false }
    2 { $sp.RtsEnable = $true;  Start-Sleep -Milliseconds 120; $sp.RtsEnable = $false }
    0 { $sp.DtrEnable = $true; $sp.RtsEnable = $true; Start-Sleep -Milliseconds 200; $sp.DtrEnable = $false; $sp.RtsEnable = $false }
  }
  $t = Pump 2500
  Write-Host ("[try {0}] {1} chars: {2}" -f $k, $t.Length, ($t -replace "`r",'' -replace "`n",'|'))
  if ($t.Length -gt 0) { break }
}
$sp.Close()

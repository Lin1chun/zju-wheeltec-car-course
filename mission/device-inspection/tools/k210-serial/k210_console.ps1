param(
  [string]$Cmd = '',
  [int]$WaitAfterReset = 3,
  [int]$Capture = 8,
  [switch]$NoReset
)
$ErrorActionPreference = 'Stop'
$sp = New-Object System.IO.Ports.SerialPort('COM5', 115200, 'None', 8, 'One')
$sp.ReadTimeout = 150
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
function HardReset {
  $sp.RtsEnable = $true; Start-Sleep -Milliseconds 150; $sp.RtsEnable = $false
}
function SendLine([string]$s) {
  $by = [Text.Encoding]::UTF8.GetBytes($s + "`r`n")
  $sp.Write($by, 0, $by.Length)
}
$log = New-Object System.Text.StringBuilder
if (-not $NoReset) {
  [void](Pump 300)
  HardReset
  [void](Pump ($WaitAfterReset * 1000))
}
if ($Cmd -ne '') {
  SendLine $Cmd
  $t = Pump ($Capture * 1000)
  [void]$log.Append($t)
}
$sp.Close()
$log.ToString()

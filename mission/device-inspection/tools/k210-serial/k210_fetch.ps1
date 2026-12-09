param(
  [string]$Remote = '/flash/cal_view.jpg',
  [string]$Local  = '',
  [string]$Port   = 'COM5',
  [int]$Duration = 25
)
$ErrorActionPreference = 'Stop'
$sp = New-Object System.IO.Ports.SerialPort($Port, 115200, 'None', 8, 'One')
$sp.ReadTimeout = 100
$sp.DtrEnable = $false
$sp.RtsEnable = $false
$sp.Open()

$out = New-Object System.Text.StringBuilder
function Drain([int]$Ms) {
  $sw = [Diagnostics.Stopwatch]::StartNew()
  while ($sw.ElapsedMilliseconds -lt $Ms) {
    $n = $sp.BytesToRead
    if ($n -gt 0) {
      $b = New-Object byte[] $n
      $sp.Read($b, 0, $n) | Out-Null
      [void]$out.Append([Text.Encoding]::UTF8.GetString($b))
    } else { Start-Sleep -Milliseconds 5 }
  }
}
function Write-Slow([string]$s) {
  $bytes = [Text.Encoding]::UTF8.GetBytes($s)
  for ($i = 0; $i -lt $bytes.Length; $i += 256) {
    $len = [Math]::Min(256, $bytes.Length - $i)
    $sp.Write($bytes, $i, $len)
    Start-Sleep -Milliseconds 8
  }
}

for ($i = 0; $i -lt 3; $i++) { $sp.Write([byte[]]@(3), 0, 1); Start-Sleep -Milliseconds 120 }
Drain 400
$sp.Write([byte[]]@(5), 0, 1)      # 粘贴模式
Start-Sleep -Milliseconds 250
Drain 200

$code = @"
import ubinascii
d = open('$Remote','rb').read()
print('SOT', len(d))
for i in range(0, len(d), 1024):
    print(ubinascii.b2a_base64(d[i:i+1024]).decode().strip())
print('EOT')
"@ -replace "`r`n", "`n"

Write-Slow ($code + "`n")
Start-Sleep -Milliseconds 150
$sp.Write([byte[]]@(4), 0, 1)      # 执行
Drain ($Duration * 1000)
$sp.Close()

$txt = $out.ToString() -replace "`r", ''
[IO.File]::WriteAllText("$PSScriptRoot\fetch_raw.txt", $txt)
$m = [regex]::Match($txt, 'SOT\s+(\d+)(.*?)EOT', 'Singleline')
if (-not $m.Success) {
  "FETCH_FAIL head=" + $txt.Substring(0, [Math]::Min(300, $txt.Length))
  exit 1
}
$size = [int]$m.Groups[1].Value
# 每 1024 字节一段各自带 '=' 填充，必须逐行解码后再拼接
$ms = New-Object System.IO.MemoryStream
foreach ($ln in ($m.Groups[2].Value -split "`n")) {
  $s = $ln.Trim()
  if ($s -match '^[A-Za-z0-9+/]+={0,2}$') {
    $b = [Convert]::FromBase64String($s)
    $ms.Write($b, 0, $b.Length)
  }
}
$bytes = $ms.ToArray()
if ($Local) { [IO.File]::WriteAllBytes($Local, $bytes) }
"FETCH_OK remote=$Remote size=$size got=$($bytes.Length) local=$Local"

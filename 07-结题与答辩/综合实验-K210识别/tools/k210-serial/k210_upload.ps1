param(
  [Parameter(Mandatory=$true)][string]$File,
  [Parameter(Mandatory=$true)][string]$Dest,
  [string]$Port = 'COM5',
  [int]$ChunkB64 = 1024,
  [int]$PaceMs = 4,
  [switch]$Binary
)
$ErrorActionPreference = 'Stop'
$sp = New-Object System.IO.Ports.SerialPort($Port, 115200, 'None', 8, 'One')
$sp.ReadTimeout = 150
$sp.WriteTimeout = 8000
$sp.DtrEnable = $false
$sp.RtsEnable = $false
$sp.Open()

$script:acc = New-Object System.Text.StringBuilder
function Pump([int]$Ms) {
  $sw = [Diagnostics.Stopwatch]::StartNew()
  while ($sw.ElapsedMilliseconds -lt $Ms) {
    $n = $sp.BytesToRead
    if ($n -gt 0) {
      $b = New-Object byte[] $n
      [void]$sp.Read($b, 0, $n)
      [void]$script:acc.Append([Text.Encoding]::UTF8.GetString($b))
    } else { Start-Sleep -Milliseconds 3 }
  }
}
function Send([string]$s) {
  $by = [Text.Encoding]::UTF8.GetBytes($s)
  for ($i = 0; $i -lt $by.Length; $i += 256) {
    $len = [Math]::Min(256, $by.Length - $i)
    $sp.Write($by, $i, $len)
    Start-Sleep -Milliseconds $PaceMs
  }
}
function Exec([string]$code, [int]$WaitMs) {
  [void]$script:acc.Clear()
  Send $code
  Start-Sleep -Milliseconds 30
  $sp.Write([byte[]]@(4), 0, 1)
  $sw = [Diagnostics.Stopwatch]::StartNew()
  while ($sw.ElapsedMilliseconds -lt $WaitMs) {
    Pump 25
    $t = $script:acc.ToString()
    if ($t -match 'OK' -and $t.TrimEnd().EndsWith('>')) { break }
    if ($t -match 'Traceback' -and $t.TrimEnd().EndsWith('>')) { break }
  }
  return $script:acc.ToString()
}

for ($i = 0; $i -lt 3; $i++) { $sp.Write([byte[]]@(3), 0, 1); Start-Sleep -Milliseconds 100 }
Pump 400
$sp.Write([byte[]]@(1), 0, 1)
[void]$script:acc.Clear(); Pump 500

if ($Binary) {
  $bytes = [IO.File]::ReadAllBytes($File)
  $nBytes = $bytes.Length
  $b64 = [Convert]::ToBase64String($bytes)
} else {
  $code = [IO.File]::ReadAllText($File) -replace "`r`n", "`n"
  $nBytes = [Text.Encoding]::UTF8.GetByteCount($code)
  $b64 = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($code))
}
Write-Host ("[up] {0} -> {1}  bytes={2} b64={3} chunks={4}" -f (Split-Path $File -Leaf), $Dest, $nBytes, $b64.Length, [Math]::Ceiling($b64.Length / $ChunkB64))

$r = Exec "f=open('$Dest','wb')" 3000
if ($r -notmatch 'OK' -or $r -match 'Traceback') { Write-Host "[up] 打开失败: $($r -replace '\r','' -replace '\n',' ')" ; $sp.Write([byte[]]@(2),0,1); $sp.Close(); exit 1 }

$i = 0; $n = 0; $fail = 0
$swAll = [Diagnostics.Stopwatch]::StartNew()
while ($i -lt $b64.Length) {
  $len = [Math]::Min($ChunkB64, $b64.Length - $i)
  $r = Exec ("f.write(__import__('binascii').a2b_base64('" + $b64.Substring($i, $len) + "'))") 8000
  if ($r -match 'Traceback') {
    $fail++
    Write-Host "[up] chunk#$n 失败: $($r -replace '\r','' -replace '\n',' ')"
    if ($fail -ge 3) { Write-Host '[up] 连续失败，中止'; $sp.Write([byte[]]@(2),0,1); $sp.Close(); exit 1 }
  }
  $i += $len; $n++
  if (($n % 25) -eq 0) { Write-Host ("[up] {0:P0}  {1:N1}s" -f ($i / $b64.Length), $swAll.Elapsed.TotalSeconds) }
}

[void](Exec "f.close()" 3000)
$r = Exec "print('WROTE',__import__('os').stat('$Dest')[6])" 4000
$sp.Write([byte[]]@(2), 0, 1)
Pump 300
$sp.Close()

$m = [regex]::Match($r, 'WROTE\s+(\d+)')
if ($m.Success) {
  $ok = ([int]$m.Groups[1].Value -eq $nBytes)
  Write-Host ("[up] 板上 {0}B / 本地 UTF-8 {1}B  {2}" -f $m.Groups[1].Value, $nBytes, $(if ($ok) { '一致 OK' } else { '不一致 ⚠' }))
} else {
  Write-Host "[up] 未取到回执: $($r -replace '\r','' -replace '\n',' ')"
}

param(
  [string]$Mode = 'run',        # run（粘贴执行） | write（写文件） | cmd（单行命令）
  [string]$File = '',
  [string]$Text = '',
  [string]$Dest = '',
  [int]$Duration = 6,
  [int]$Chunk = 256,
  [int]$PaceMs = 8
)
$ErrorActionPreference = 'Stop'
$port = 'COM5'
$sp = New-Object System.IO.Ports.SerialPort($port, 115200, 'None', 8, 'One')
$sp.ReadTimeout = 100
$sp.WriteTimeout = 3000
$sp.DtrEnable = $false
$sp.RtsEnable = $false
$sp.Open()

$script:out = New-Object System.Text.StringBuilder
function Drain {
  param([int]$Ms)
  $sw = [Diagnostics.Stopwatch]::StartNew()
  while ($sw.ElapsedMilliseconds -lt $Ms) {
    try {
      $n = $sp.BytesToRead
      if ($n -gt 0) {
        $b = New-Object byte[] $n
        $sp.Read($b, 0, $n) | Out-Null
        [void]$script:out.Append([Text.Encoding]::UTF8.GetString($b))
      } else { Start-Sleep -Milliseconds 5 }
    } catch { Start-Sleep -Milliseconds 5 }
  }
}
function Write-Slow {
  param([string]$s)
  $bytes = [Text.Encoding]::UTF8.GetBytes($s)
  for ($i = 0; $i -lt $bytes.Length; $i += $Chunk) {
    $len = [Math]::Min($Chunk, $bytes.Length - $i)
    $sp.Write($bytes, $i, $len)
    Start-Sleep -Milliseconds $PaceMs
  }
}

# 打断正在运行的程序
for ($i = 0; $i -lt 3; $i++) { $sp.Write([byte[]]@(3), 0, 1); Start-Sleep -Milliseconds 120 }
Drain 400

switch ($Mode) {
  'cmd' {
    Write-Slow ($Text + "`r`n")
    Drain ($Duration * 1000)
  }
  'run' {
    $code = [IO.File]::ReadAllText($File) -replace "`r`n", "`n"
    $sp.Write([byte[]]@(5), 0, 1)         # Ctrl-E 粘贴模式
    Start-Sleep -Milliseconds 250
    Drain 200
    Write-Slow ($code + "`n")
    Start-Sleep -Milliseconds 150
    $sp.Write([byte[]]@(4), 0, 1)         # Ctrl-D 执行
    Drain ($Duration * 1000)
  }
  'write' {
    $code = [IO.File]::ReadAllText($File) -replace "`r`n", "`n"
    $sp.Write([byte[]]@(1), 0, 1)         # Ctrl-A raw REPL
    Start-Sleep -Milliseconds 400
    Drain 300
    Write-Slow "f=open('$Dest','wb')`r`n"
    Drain 150
    $b64 = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($code))
    $step = 512
    for ($i = 0; $i -lt $b64.Length; $i += $step) {
      $len = [Math]::Min($step, $b64.Length - $i)
      Write-Slow ("f.write(__import__('binascii').a2b_base64('" + $b64.Substring($i, $len) + "'))`r`n")
      Drain 60
    }
    Write-Slow "f.close()`r`n"
    Drain 300
    Write-Slow "print('WROTE',__import__('os').stat('$Dest')[6])`r`n"
    Drain 800
    $sp.Write([byte[]]@(2), 0, 1)         # Ctrl-B 退出 raw
    Drain 400
  }
}
$sp.Close()
$script:out.ToString() -replace "`r", ''

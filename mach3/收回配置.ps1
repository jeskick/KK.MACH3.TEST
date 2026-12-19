# 关掉 Mach3 后运行。把这台电脑 C:\Mach3 里改过的配置收进项目。
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
$src = 'C:\Mach3'
if (-not (Test-Path -LiteralPath $src)) {
    throw "没有找到 $src"
}

$xmlPath = Join-Path $src 'Mach3Mill.xml'
$xml = Get-Content -LiteralPath $xmlPath -Raw
if ($xml -notmatch '<Device>BL-UsbMach') {
    throw 'Mach3Mill.xml 里的运动控制卡不是 BL-UsbMach。没有收进项目，避免把笔记本上的控制卡配置冲掉。'
}

function Copy-In([string]$rel) {
    $from = Join-Path $src $rel
    $to = Join-Path $root $rel
    if (-not (Test-Path -LiteralPath $from)) {
        throw "缺少 $from"
    }
    $dir = Split-Path -Parent $to
    if (-not (Test-Path -LiteralPath $dir)) {
        New-Item -ItemType Directory -Path $dir | Out-Null
    }
    Copy-Item -LiteralPath $from -Destination $to -Force
    Write-Output $rel
}

Copy-In 'Mach3Mill.xml'
Copy-In 'KK.set'
Copy-In 'PlugIns\ShuttlePro.dll'
Copy-In 'GcodeLineHold.dll'

Get-ChildItem -LiteralPath (Join-Path $src 'Bitmaps\MillBitmaps') -File | ForEach-Object {
    $rel = 'Bitmaps\MillBitmaps\' + $_.Name
    if (Test-Path -LiteralPath (Join-Path $root $rel)) {
        Copy-In $rel
    }
}

Get-ChildItem -LiteralPath (Join-Path $src 'macros\Mach3Mill') -File | ForEach-Object {
    Copy-In ('macros\Mach3Mill\' + $_.Name)
}

Write-Output '已收进项目。BL-UsbMach.dll 不进入项目。接下来提交并推送。'

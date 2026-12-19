# 关掉 Mach3 后运行。用项目里的这一份覆盖 C:\Mach3。不删除、不覆盖 BL-UsbMach.dll。
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
$dest = 'C:\Mach3'
if (-not (Test-Path -LiteralPath $dest)) {
    throw "没有找到 $dest，先安装 Mach3。"
}

function Copy-Out([string]$rel) {
    if ($rel -eq 'PlugIns\BL-UsbMach.dll') { return }
    $from = Join-Path $root $rel
    $to = Join-Path $dest $rel
    if (-not (Test-Path -LiteralPath $from)) {
        throw "项目里缺少 $rel"
    }
    $dir = Split-Path -Parent $to
    if (-not (Test-Path -LiteralPath $dir)) {
        New-Item -ItemType Directory -Path $dir | Out-Null
    }
    Copy-Item -LiteralPath $from -Destination $to -Force
    Write-Output $rel
}

Copy-Out 'Mach3Mill.xml'
Copy-Out 'KK.set'
$oldScreen = Join-Path $dest '1024.set'
if (Test-Path -LiteralPath $oldScreen) {
    Remove-Item -LiteralPath $oldScreen -Force
    Write-Output '已删除 1024.set'
}
Copy-Out 'PlugIns\ShuttlePro.dll'
Copy-Out 'GcodeLineHold.dll'

Get-ChildItem -LiteralPath (Join-Path $root 'Bitmaps\MillBitmaps') -File | ForEach-Object {
    Copy-Out ('Bitmaps\MillBitmaps\' + $_.Name)
}

Get-ChildItem -LiteralPath (Join-Path $root 'macros\Mach3Mill') -File | ForEach-Object {
    Copy-Out ('macros\Mach3Mill\' + $_.Name)
}

Write-Output '已覆盖到 C:\Mach3。BL-UsbMach.dll 保持原样。'

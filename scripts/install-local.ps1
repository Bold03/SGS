param(
    [string]$XPlane = "D:\X Plane 11",
    [string]$BuildDir = "build-local",
    [string]$Platform = "win_x64"
)

$ErrorActionPreference = "Stop"

$repo = Split-Path -Parent $PSScriptRoot
$build = Join-Path $repo $BuildDir
$plugin = Join-Path $XPlane "Resources\plugins\SGS"

if (-not (Test-Path $XPlane)) {
    throw "X-Plane folder not found: $XPlane"
}

$xpl = Get-ChildItem -Path $build -Recurse -Filter "SGS.xpl" -File |
    Sort-Object LastWriteTime -Descending |
    Select-Object -First 1
if (-not $xpl) {
    throw "SGS.xpl not found under $build. Build the plugin first."
}

$targetPlatform = Join-Path $plugin $Platform
New-Item -ItemType Directory -Force -Path $targetPlatform | Out-Null
New-Item -ItemType Directory -Force -Path (Join-Path $plugin "assets\vehicles") | Out-Null
New-Item -ItemType Directory -Force -Path (Join-Path $plugin "configs\dev\wafo") | Out-Null

Copy-Item $xpl.FullName (Join-Path $targetPlatform "SGS.xpl") -Force
Copy-Item (Join-Path $repo "assets\vehicles\*") (Join-Path $plugin "assets\vehicles") -Force
Copy-Item (Join-Path $repo "configs\dev\wafo\groundservice.ini") `
    (Join-Path $plugin "configs\dev\wafo\groundservice.ini") -Force

Write-Host "Installed SGS to $plugin"
Write-Host "  plugin : $targetPlatform\SGS.xpl"
Write-Host "  config : $plugin\configs\dev\wafo\groundservice.ini"
Write-Host "  log    : $plugin\SGS.log"
Write-Host ""
Write-Host "Start X-Plane at WAFO, then check Log.txt for [SGS] lines."

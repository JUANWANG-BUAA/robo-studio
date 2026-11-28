<#
.SYNOPSIS
  RoboStudio One-Command Launcher for Windows 10/11 (PowerShell)

.EXAMPLE
  .\scripts\start.ps1 -Open
  .\scripts\start.ps1 -Lan -Port 9000
  .\scripts\start.ps1 -Ros2 -DdsDomain 0
#>
param(
  [int]$Port = 9000,
  [switch]$Lan,
  [switch]$Ros2,
  [switch]$Open,
  [switch]$Build,
  [int]$DdsDomain = 0,
  [string]$Source = "slam_demo",
  [string]$FoxgloveUrl = "ws://127.0.0.1:8765",
  [string]$Ros1Master = "http://127.0.0.1:11311"
)

$ErrorActionPreference = "Stop"
$RootDir = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$Bin = Join-Path $RootDir "target\release\robostudio.exe"
$WebDist = Join-Path $RootDir "studio-web\dist\index.html"

$BindHost = if ($Lan -or $Ros2) { "0.0.0.0" } else { "127.0.0.1" }
if ($Ros2 -and $Source -eq "slam_demo") {
  $Source = "foxglove_simplecar"
}

if ($Build -or !(Test-Path $WebDist)) {
  Write-Host "[robostudio] Building embedded WebGL2 frontend..."
  Push-Location (Join-Path $RootDir "studio-web")
  if (!(Test-Path "node_modules")) { npm ci }
  npm run build
  Pop-Location
}

if ($Build -or !(Test-Path $Bin)) {
  Write-Host "[robostudio] Building single-file Rust release binary..."
  Push-Location $RootDir
  cargo build --release --bin robostudio
  Pop-Location
}

New-Item -ItemType Directory -Force -Path (Join-Path $RootDir "datasets") | Out-Null
New-Item -ItemType Directory -Force -Path (Join-Path $RootDir "exports") | Out-Null

$Url = "http://127.0.0.1:$Port"
Write-Host "============================================================"
Write-Host "  RoboStudio  |  Single-Binary Robotics Studio (Windows)"
Write-Host "  Local URL :  $Url"
Write-Host "  Bind      :  ${BindHost}:${Port}  |  Source: $Source"
Write-Host "============================================================"

if ($Open) {
  Start-Job -ScriptBlock {
    param($TargetUrl)
    Start-Sleep -Seconds 2
    Start-Process $TargetUrl
  } -ArgumentList $Url | Out-Null
}

& $Bin serve `
  --bind "${BindHost}:${Port}" `
  --source $Source `
  --dds-domain $DdsDomain `
  --simplecar-foxglove $FoxgloveUrl `
  --ros1-master $Ros1Master `
  --dataset-dir (Join-Path $RootDir "datasets") `
  --mcap-dir (Join-Path $RootDir "datasets") `
  --exports-dir (Join-Path $RootDir "exports")

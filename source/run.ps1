#Requires -Version 7
# run.ps1 — Run an open-radar-sim demo application
#
# Usage:
#   .\run.ps1                                          # pipeline (Debug)
#   .\run.ps1 -App signal                              # signal demo (Debug)
#   .\run.ps1 -App 2dfft   -Config Release             # 2D FFT demo (Release)
#   .\run.ps1 -App angle   -Config Release             # angle estimation demo
#   .\run.ps1 -App raytrace -- --fov 90 --rays 121     # raytrace with args
#   .\run.ps1 -App pipeline -- --frames 40 --seed 2    # pipeline with args
#
# For a full build + run of all demos, use build_and_run.ps1 in the repo root.

param(
    [ValidateSet("signal", "2dfft", "angle", "raytrace", "pipeline")]
    [string]$App = "pipeline",

    [ValidateSet("Debug", "Release", "RelWithDebInfo", "MinSizeRel")]
    [string]$Config = "Debug",

    [Parameter(ValueFromRemainingArguments)]
    [string[]]$AppArgs = @()
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$root   = $PSScriptRoot
$binDir = Join-Path $root "build" "bin" $Config

$exeMap = @{
    signal   = "radar_signal_cli.exe"
    "2dfft"  = "radar_2dfft_cli.exe"
    angle    = "radar_angle_cli.exe"
    raytrace = "radar_raytrace_cli.exe"
    pipeline = "radar_pipeline_cli.exe"
}

$exe = Join-Path $binDir $exeMap[$App]

if (-not (Test-Path $exe)) {
    Write-Error "Executable not found: $exe`nRun .\build.ps1 -Config $Config first."
    exit 1
}

Write-Host "[run] $exe $AppArgs"
& $exe @AppArgs
exit $LASTEXITCODE

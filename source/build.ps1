#Requires -Version 7
# build.ps1 — Configure and build open-radar-sim
#
# Usage:
#   .\build.ps1                        # Debug build + run tests
#   .\build.ps1 -Config Release        # Release build + run tests
#   .\build.ps1 -Config Release -NoTests
#   .\build.ps1 -Clean                 # wipe build dir, then rebuild

param(
    [ValidateSet("Debug", "Release", "RelWithDebInfo", "MinSizeRel")]
    [string]$Config = "Debug",
    [switch]$Clean,
    [switch]$NoTests
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$root     = $PSScriptRoot
$buildDir = Join-Path $root "build"

if ($Clean -and (Test-Path $buildDir)) {
    Write-Host "[build] Cleaning $buildDir ..."
    Remove-Item $buildDir -Recurse -Force
}

if (-not (Test-Path (Join-Path $buildDir "CMakeCache.txt"))) {
    Write-Host "[build] Configuring (generator: Visual Studio 17 2022, config: $Config) ..."
    cmake -B $buildDir -G "Visual Studio 17 2022" `
        -DCMAKE_BUILD_TYPE=$Config `
        -DRADARCORE_BUILD_APPS=ON `
        -DRADARCORE_BUILD_TESTS=ON `
        -DRADARCORE_BUILD_C_API=ON
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

Write-Host "[build] Building ($Config) ..."
cmake --build $buildDir --config $Config -j
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

if (-not $NoTests) {
    Write-Host "[build] Running tests ($Config) ..."
    ctest --test-dir $buildDir -C $Config --output-on-failure
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

Write-Host "[build] Done. Binaries: $buildDir\bin\$Config\"

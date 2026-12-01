[CmdletBinding()]
param(
    [string]$OpenOcdRoot = "D:\CCSproject\tools\openocd-0.12.0-7"
)

$ErrorActionPreference = "Stop"
$openOcd = Join-Path $OpenOcdRoot "bin\openocd.exe"
$scripts = Join-Path $OpenOcdRoot "openocd\scripts"

if (-not (Test-Path -LiteralPath $openOcd)) {
    throw "OpenOCD not found: $openOcd"
}
if (-not (Test-Path -LiteralPath $scripts)) {
    throw "OpenOCD scripts not found: $scripts"
}

Write-Host "Checking ST-LINK connection to MSPM0G3507 (read-only)..."

& $openOcd `
    -s $scripts `
    -f "interface/stlink.cfg" `
    -f "target/ti_mspm0.cfg" `
    -c "adapter speed 100" `
    -c "init" `
    -c "halt" `
    -c "reg pc" `
    -c "resume" `
    -c "shutdown"

if ($LASTEXITCODE -ne 0) {
    throw "ST-LINK connection check failed with exit code $LASTEXITCODE."
}

Write-Host "ST-LINK connection is healthy."

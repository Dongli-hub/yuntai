[CmdletBinding()]
param(
    [string]$OpenOcdRoot = "D:\CCSproject\tools\openocd-0.12.0-7",
    [string]$HexPath = ""
)

$ErrorActionPreference = "Stop"
$projectRoot = Split-Path -Parent $PSScriptRoot

if ([string]::IsNullOrWhiteSpace($HexPath)) {
    $HexPath = Join-Path $projectRoot "Debug\mspm0g3507_chassis.hex"
}

$openOcd = Join-Path $OpenOcdRoot "bin\openocd.exe"
$scripts = Join-Path $OpenOcdRoot "openocd\scripts"

if (-not (Test-Path -LiteralPath $openOcd)) {
    throw "OpenOCD not found: $openOcd"
}
if (-not (Test-Path -LiteralPath $scripts)) {
    throw "OpenOCD scripts not found: $scripts"
}
if (-not (Test-Path -LiteralPath $HexPath)) {
    throw "Firmware HEX not found: $HexPath. Build the CCS Debug configuration first."
}

$resolvedHex = (Resolve-Path -LiteralPath $HexPath).Path.Replace("\", "/")
Write-Host "Flashing with ST-LINK:"
Write-Host "  $resolvedHex"
Write-Host "Make sure the motor-enable switch is OFF."
Write-Host "If target init fails: set PA18/BSL to 3V3, reset the board, and retry."

& $openOcd `
    -s $scripts `
    -f "interface/stlink.cfg" `
    -f "target/ti_mspm0.cfg" `
    -c "adapter speed 100" `
    -c "init" `
    -c "reset halt" `
    -c "flash write_image erase {$resolvedHex}" `
    -c "reset halt" `
    -c "verify_image {$resolvedHex}" `
    -c "reset run" `
    -c "shutdown"

if ($LASTEXITCODE -ne 0) {
    throw "OpenOCD flashing failed with exit code $LASTEXITCODE."
}

Write-Host "Flash and verify completed successfully."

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
Write-Host "Recovery flashing through ST-LINK hardware reset:"
Write-Host "  $resolvedHex"
Write-Host "ST-LINK RST must be connected to board NRST."
Write-Host "Keep the motor-enable switch OFF."

& $openOcd `
    -s $scripts `
    -f "interface/stlink.cfg" `
    -f "target/ti_mspm0.cfg" `
    -c "adapter speed 10" `
    -c "reset_config srst_only srst_nogate connect_assert_srst" `
    -c "init" `
    -c "reset halt" `
    -c "flash write_image erase {$resolvedHex}" `
    -c "reset halt" `
    -c "verify_image {$resolvedHex}" `
    -c "reset run" `
    -c "shutdown"

if ($LASTEXITCODE -ne 0) {
    throw "OpenOCD recovery flashing failed with exit code $LASTEXITCODE."
}

Write-Host "Recovery flash and verify completed successfully."

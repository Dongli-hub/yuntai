[CmdletBinding()]
param(
    [string]$CompilerRoot = "D:\CCS\ccs\tools\compiler\ti-cgt-armllvm_5.1.1.LTS",
    [string]$SdkRoot = "C:\ti\mspm0_sdk_2_11_00_07"
)

$ErrorActionPreference = "Stop"
$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$outputDir = Join-Path $PSScriptRoot "build"
$cc = Join-Path $CompilerRoot "bin\tiarmclang.exe"
$objcopy = Join-Path $CompilerRoot "bin\tiarmobjcopy.exe"

New-Item -ItemType Directory -Path $outputDir -Force | Out-Null

$commonFlags = @(
    "-I$projectRoot",
    "-I$projectRoot\include",
    "-I$projectRoot\generated",
    "-I$SdkRoot\source\third_party\CMSIS\Core\Include",
    "-I$SdkRoot\source",
    "-D__MSPM0G3507__",
    "-mcpu=cortex-m0plus",
    "-march=thumbv6m",
    "-mfloat-abi=soft",
    "-mthumb",
    "-O2",
    "-gdwarf-3",
    "-Wall"
)

$sources = @(
    @{ Source = (Join-Path $PSScriptRoot "oled_test_main.c"); Object = "oled_test_main.obj" },
    @{ Source = (Join-Path $projectRoot "src\oled.c"); Object = "oled.obj" },
    @{ Source = (Join-Path $projectRoot "generated\ti_msp_dl_config.c"); Object = "ti_msp_dl_config.obj" },
    @{ Source = (Join-Path $projectRoot "ticlang\startup_mspm0g350x_ticlang.c"); Object = "startup.obj" }
)

$objects = @()
foreach ($entry in $sources) {
    $object = Join-Path $outputDir $entry.Object
    & $cc @commonFlags -c $entry.Source -o $object
    if ($LASTEXITCODE -ne 0) {
        throw "Compilation failed: $($entry.Source)"
    }
    $objects += $object
}

$elf = Join-Path $outputDir "oled_test.out"
$hex = Join-Path $outputDir "oled_test.hex"
$driverlib = Join-Path $SdkRoot "source\ti\driverlib\lib\ticlang\m0p\mspm0g1x0x_g3x0x\driverlib.a"

& $cc "-Wl,-u,_c_int00" `
    @objects `
    (Join-Path $projectRoot "ticlang\mspm0g3507.cmd") `
    $driverlib `
    "-Wl,-m,$outputDir\oled_test.map" `
    "-Wl,--rom_model" `
    "-Wl,--warn_sections" `
    "-L$($CompilerRoot)\lib" `
    "-llibc.a" `
    -o $elf
if ($LASTEXITCODE -ne 0) {
    throw "OLED test firmware link failed"
}

& $objcopy -O ihex $elf $hex
if ($LASTEXITCODE -ne 0) {
    throw "OLED test HEX conversion failed"
}

Write-Host "Built: $hex"

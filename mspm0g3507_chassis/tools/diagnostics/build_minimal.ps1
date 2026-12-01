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

if (-not (Test-Path -LiteralPath $cc)) {
    throw "TI compiler not found: $cc"
}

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

& $cc @commonFlags -c (Join-Path $PSScriptRoot "minimal_main.c") `
    -o (Join-Path $outputDir "minimal_main.obj")
if ($LASTEXITCODE -ne 0) {
    throw "minimal_main.c compilation failed"
}

& $cc @commonFlags -c `
    (Join-Path $projectRoot "ticlang\startup_mspm0g350x_ticlang.c") `
    -o (Join-Path $outputDir "startup.obj")
if ($LASTEXITCODE -ne 0) {
    throw "startup compilation failed"
}

$elf = Join-Path $outputDir "minimal_swd_test.out"
$hex = Join-Path $outputDir "minimal_swd_test.hex"

& $cc "-Wl,-u,_c_int00" `
    (Join-Path $outputDir "minimal_main.obj") `
    (Join-Path $outputDir "startup.obj") `
    (Join-Path $projectRoot "ticlang\mspm0g3507.cmd") `
    "-Wl,-m,$outputDir\minimal_swd_test.map" `
    "-Wl,--rom_model" `
    "-Wl,--warn_sections" `
    "-L$($CompilerRoot)\lib" `
    "-llibc.a" `
    -o $elf
if ($LASTEXITCODE -ne 0) {
    throw "minimal firmware link failed"
}

& $objcopy -O ihex $elf $hex
if ($LASTEXITCODE -ne 0) {
    throw "minimal firmware HEX conversion failed"
}

Write-Host "Built: $hex"

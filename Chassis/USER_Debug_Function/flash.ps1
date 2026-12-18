#Requires -Version 5.1
<#
.SYNOPSIS
    STM32H723 flash-only script (build + flash + reset run, no debugger)
.DESCRIPTION
    1. Build Debug target (cmake --build)
    2. Flash ELF to STM32H723 via OpenOCD (program verify reset)
    3. MCU auto-resets and runs after flashing; no GDB debug session
.PARAMETER NoBuild
    Skip building, flash the existing ELF directly
.PARAMETER BuildType
    CMake build type, default Debug
.EXAMPLE
    .\flash.ps1                  # build + flash
    .\flash.ps1 -NoBuild         # flash existing ELF only
#>

param(
    [switch]$NoBuild,
    [string]$BuildType = "Debug"
)

$ErrorActionPreference = "Stop"
# Script lives in USER_Debug_Function/ ; cmsis-dap.cfg is a sibling, build/ is in the parent
$ScriptDir   = Split-Path -Parent $MyInvocation.MyCommand.Path
$ProjectRoot = Split-Path -Parent $ScriptDir

# ---- Paths ----
$OpenOCD  = "E:/openOCD/openocd-20260121/OpenOCD-20260121-0.12.0/bin/openocd.exe"
$CfgFile  = Join-Path $ScriptDir   "cmsis-dap.cfg"
$BuildDir = Join-Path $ProjectRoot "build/$BuildType"
$ElfFile  = Join-Path $BuildDir    "Wheeled-Legged-Robot.elf"

# ---- Check OpenOCD ----
if (-not (Test-Path $OpenOCD)) {
    Write-Host "[ERROR] OpenOCD not found: $OpenOCD" -ForegroundColor Red
    exit 1
}

# ---- Build (optional) ----
if (-not $NoBuild) {
    Write-Host "========== Build $BuildType ==========" -ForegroundColor Cyan
    if (-not (Test-Path $BuildDir)) {
        Write-Host "[ERROR] Build dir not found: $BuildDir" -ForegroundColor Red
        Write-Host "Run cmake configure first: cmake -B build/Debug -DCMAKE_BUILD_TYPE=Debug" -ForegroundColor Yellow
        exit 1
    }
    cmake --build $BuildDir -j
    if ($LASTEXITCODE -ne 0) {
        Write-Host "[ERROR] Build failed" -ForegroundColor Red
        exit 1
    }
    Write-Host "[OK] Build done" -ForegroundColor Green
}

# ---- Check ELF ----
if (-not (Test-Path $ElfFile)) {
    Write-Host "[ERROR] ELF not found: $ElfFile" -ForegroundColor Red
    exit 1
}

# ---- Flash ----
Write-Host "========== Flash to STM32H723 ==========" -ForegroundColor Cyan
Write-Host "ELF: $ElfFile" -ForegroundColor Gray

# OpenOCD TCL treats backslash as escape char, convert to forward slash
$ElfForOpenOCD = $ElfFile -replace '\\', '/'

# program <file> verify reset exit : flash + verify + reset + exit OpenOCD
& $OpenOCD -f $CfgFile -c "program `"$ElfForOpenOCD`" verify reset exit"

if ($LASTEXITCODE -ne 0) {
    Write-Host "[ERROR] Flash failed" -ForegroundColor Red
    exit 1
}

Write-Host "[OK] Flash succeeded, MCU reset and running" -ForegroundColor Green

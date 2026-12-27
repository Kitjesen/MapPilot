param(
    [ValidateSet("Release", "Debug")]
    [string]$Configuration = "Release",
    [string]$BuildDirectory = "",
    [string]$CargoExecutable = "",
    [switch]$SkipTests
)

$ErrorActionPreference = "Stop"

if (-not [Environment]::Is64BitProcess) {
    throw "The Windows surfaced build requires 64-bit PowerShell."
}

$Root = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
if ([string]::IsNullOrWhiteSpace($BuildDirectory)) {
    $BuildDirectory = Join-Path $Root "build\surface-windows"
}
if (-not [System.IO.Path]::IsPathRooted($BuildDirectory)) {
    $BuildDirectory = Join-Path $Root $BuildDirectory
}
$StageDir = Join-Path $BuildDirectory $Configuration

$CargoLookup = if ([string]::IsNullOrWhiteSpace($CargoExecutable)) { "cargo" } else { $CargoExecutable }
$CargoCommand = Get-Command $CargoLookup -ErrorAction SilentlyContinue
if (-not $CargoCommand) {
    $FallbackCargo = Join-Path $env:USERPROFILE ".cargo\bin\cargo.exe"
    if ([string]::IsNullOrWhiteSpace($CargoExecutable) -and (Test-Path -LiteralPath $FallbackCargo -PathType Leaf)) {
        $CargoCommand = Get-Command $FallbackCargo -ErrorAction Stop
    }
    else {
        throw "Rust cargo is required to build surfaced. Install Rust/Cargo or pass -CargoExecutable."
    }
}

$IsDebug = $Configuration -ieq "Debug"
$CargoProfileArgs = if ($IsDebug) { @() } else { @("--release") }
$CargoOutSubdir = if ($IsDebug) { "debug" } else { "release" }

$PreviousCargoTargetDir = $env:CARGO_TARGET_DIR
if ([string]::IsNullOrWhiteSpace($PreviousCargoTargetDir)) {
    $CargoTargetDir = Join-Path $Root "build\cargo-target"
}
elseif ([System.IO.Path]::IsPathRooted($PreviousCargoTargetDir)) {
    $CargoTargetDir = $PreviousCargoTargetDir
}
else {
    $CargoTargetDir = Join-Path $Root $PreviousCargoTargetDir
}

Push-Location $Root
try {
    $env:CARGO_TARGET_DIR = $CargoTargetDir

    $RustEnvScript = Join-Path $PSScriptRoot "rust_env.ps1"
    if (Test-Path -LiteralPath $RustEnvScript -PathType Leaf) {
        . $RustEnvScript
    }

    $BuildArgs = @("build", "-p", "lingtu_surface_rt", "--bin", "surfaced") + $CargoProfileArgs
    & $CargoCommand.Source @BuildArgs
    if ($LASTEXITCODE -ne 0) {
        throw "cargo build (lingtu_surface_rt) failed with exit code $LASTEXITCODE"
    }

    $OutDir = Join-Path $CargoTargetDir $CargoOutSubdir
    New-Item -ItemType Directory -Force -Path $StageDir | Out-Null
    $Src = Join-Path $OutDir "surfaced.exe"
    if (-not (Test-Path -LiteralPath $Src -PathType Leaf)) {
        throw "surfaced binary missing after build: $Src"
    }
    Copy-Item -LiteralPath $Src -Destination (Join-Path $StageDir "surfaced.exe") -Force

    if (-not $SkipTests) {
        $TestArgs = @("test", "-p", "lingtu_surface_rt") + $CargoProfileArgs
        & $CargoCommand.Source @TestArgs
        if ($LASTEXITCODE -ne 0) {
            throw "cargo test (lingtu_surface_rt) failed with exit code $LASTEXITCODE"
        }
    }
}
finally {
    if ($null -ne $PreviousCargoTargetDir) {
        $env:CARGO_TARGET_DIR = $PreviousCargoTargetDir
    }
    else {
        Remove-Item Env:CARGO_TARGET_DIR -ErrorAction SilentlyContinue
    }
    Pop-Location
}

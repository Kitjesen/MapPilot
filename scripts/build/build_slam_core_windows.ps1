[CmdletBinding()]
param(
    [ValidateSet("Release", "Debug")]
    [string]$Configuration = "Release",
    [string]$BuildDir = "",
    [string]$CargoExecutable = "",
    [switch]$SkipTests,
    [switch]$PreflightOnly
)

$ErrorActionPreference = "Stop"

if (-not [Environment]::Is64BitProcess) {
    throw "The Windows native SLAM runtime build requires 64-bit PowerShell."
}

$Root = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$SlamRtManifest = Join-Path $Root "src\kernels\slam\slam_rt\Cargo.toml"

if (-not (Test-Path -LiteralPath $SlamRtManifest -PathType Leaf)) {
    throw "Pure-Rust SLAM runtime manifest is missing: $SlamRtManifest"
}

function Assert-StagedExecutableLoads {
    param([string]$Path, [string]$ExpectedUsage)

    $OriginalPath = $env:PATH
    $OriginalErrorAction = $ErrorActionPreference
    try {
        $env:PATH = [System.Environment]::SystemDirectory
        $ErrorActionPreference = "Continue"
        $HelpOutput = ((& $Path --help 2>&1) | ForEach-Object { "$_" } | Out-String)
        $ExitCode = $LASTEXITCODE
    }
    finally {
        $ErrorActionPreference = $OriginalErrorAction
        $env:PATH = $OriginalPath
    }
    if ($ExitCode -lt 0) {
        throw "Windows loader failed for staged executable '$Path' with exit code $ExitCode"
    }
    if ($ExitCode -ne 2 -or -not $HelpOutput.Contains($ExpectedUsage)) {
        throw "Staged executable smoke failed for '$Path': expected --help exit 2 and '$ExpectedUsage', got exit $ExitCode and output '$($HelpOutput.Trim())'"
    }
}

if ([string]::IsNullOrWhiteSpace($BuildDir)) {
    $BuildDir = Join-Path $Root "build\slam-core-windows-x64"
}
elseif (-not [System.IO.Path]::IsPathFullyQualified($BuildDir)) {
    throw "-BuildDir must be an absolute path: $BuildDir"
}

$CargoLookup = if ([string]::IsNullOrWhiteSpace($CargoExecutable)) { "cargo" } else { $CargoExecutable }
$CargoCommand = Get-Command $CargoLookup -ErrorAction SilentlyContinue
if (-not $CargoCommand) {
    $FallbackCargo = Join-Path $env:USERPROFILE ".cargo\bin\cargo.exe"
    if ([string]::IsNullOrWhiteSpace($CargoExecutable) -and (Test-Path -LiteralPath $FallbackCargo -PathType Leaf)) {
        $CargoCommand = Get-Command $FallbackCargo -ErrorAction Stop
    }
    else {
        throw "Cargo executable was not found: $CargoLookup"
    }
}
$CargoPath = $CargoCommand.Source

Write-Output "Preflight passed: pure-Rust Cargo ($CargoPath)."
if ($PreflightOnly) {
    return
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

$StageRoot = Join-Path $BuildDir "stage"
$StageBin = Join-Path $StageRoot "bin"

Push-Location $Root
try {
    $env:CARGO_TARGET_DIR = $CargoTargetDir

    $RustEnvScript = Join-Path $PSScriptRoot "rust_env.ps1"
    if (Test-Path -LiteralPath $RustEnvScript -PathType Leaf) {
        . $RustEnvScript
    }

    $BuildArgs = @(
        "build",
        "-p", "lingtu_slam_rt",
        "--bin", "slamd",
        "--bin", "slamctl"
    ) + $CargoProfileArgs
    & $CargoPath @BuildArgs
    if ($LASTEXITCODE -ne 0) {
        throw "cargo build (lingtu_slam_rt) failed with exit code $LASTEXITCODE"
    }

    $OutDir = Join-Path $CargoTargetDir $CargoOutSubdir
    New-Item -ItemType Directory -Force -Path $StageBin | Out-Null

    foreach ($BinName in @("slamd.exe", "slamctl.exe")) {
        $Src = Join-Path $OutDir $BinName
        if (-not (Test-Path -LiteralPath $Src -PathType Leaf)) {
            throw "Pure-Rust SLAM binary missing after build: $Src"
        }
        Copy-Item -LiteralPath $Src -Destination (Join-Path $StageBin $BinName) -Force
    }

    Assert-StagedExecutableLoads (Join-Path $StageBin "slamd.exe") "usage: slamd "
    Assert-StagedExecutableLoads (Join-Path $StageBin "slamctl.exe") "usage: slamctl "

    $RunTests = (-not $SkipTests) -and ($env:LINGTU_SKIP_TESTS -ne "1")
    if ($RunTests) {
        $TestArgs = @(
            "test",
            "-p", "lingtu_slam_rt"
        ) + $CargoProfileArgs
        & $CargoPath @TestArgs
        if ($LASTEXITCODE -ne 0) {
            throw "cargo test (lingtu_slam_rt) failed with exit code $LASTEXITCODE"
        }
    }

    Write-Output (Join-Path $StageBin "slamd.exe")
    Write-Output (Join-Path $StageBin "slamctl.exe")
    Write-Output "Built, tested, and staged pure-Rust Windows x64 SLAM core in $StageRoot"
}
finally {
    Pop-Location
    if ($null -eq $PreviousCargoTargetDir) {
        Remove-Item Env:CARGO_TARGET_DIR -ErrorAction SilentlyContinue
    }
    else {
        $env:CARGO_TARGET_DIR = $PreviousCargoTargetDir
    }
}

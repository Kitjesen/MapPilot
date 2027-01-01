param(
    [ValidateSet("Release", "Debug")]
    [string]$Configuration = "Release",
    [string]$BuildDirectory = "",
    [string]$CargoExecutable = "",
    [switch]$SkipTests
)

$ErrorActionPreference = "Stop"

$Root = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
if ([string]::IsNullOrWhiteSpace($BuildDirectory)) {
    $BuildDirectory = Join-Path $Root "build\nav-cpp\windows-x64-nav-endpoint"
}
if (-not [System.IO.Path]::IsPathRooted($BuildDirectory)) {
    $BuildDirectory = Join-Path $Root $BuildDirectory
}

$CargoLookup = if ([string]::IsNullOrWhiteSpace($CargoExecutable)) { "cargo" } else { $CargoExecutable }
$CargoCommand = Get-Command $CargoLookup -ErrorAction SilentlyContinue
if (-not $CargoCommand) {
    $FallbackCargo = Join-Path $env:USERPROFILE ".cargo\bin\cargo.exe"
    if ([string]::IsNullOrWhiteSpace($CargoExecutable) -and (Test-Path -LiteralPath $FallbackCargo -PathType Leaf)) {
        $CargoCommand = Get-Command $FallbackCargo -ErrorAction Stop
    }
    else {
        throw "Rust cargo is required to build the pure-Rust navigation endpoint. Install Rust/Cargo or pass -CargoExecutable."
    }
}

$IsDebug = $Configuration -ieq "Debug"
$CargoProfileArgs = if ($IsDebug) { @() } else { @("--release") }
$CargoOutSubdir = if ($IsDebug) { "debug" } else { "release" }

$CargoTargetDir = if ([string]::IsNullOrWhiteSpace($env:CARGO_TARGET_DIR)) {
    Join-Path $Root "build\cargo-target"
}
else {
    $env:CARGO_TARGET_DIR
}

$PreviousCargoTargetDir = $env:CARGO_TARGET_DIR
Push-Location $Root
try {
    $env:CARGO_TARGET_DIR = $CargoTargetDir

    $RustEnvScript = Join-Path $PSScriptRoot "rust_env.ps1"
    if (Test-Path -LiteralPath $RustEnvScript -PathType Leaf) {
        . $RustEnvScript
    }

    $BuildArgs = @(
        "build",
        "-p", "lingtu_nav_rt",
        "-p", "lingtu_nav_client",
        "-p", "lingtu_inspection_core_rs",
        "-p", "lingtu_traversability_rt",
        "-p", "lingtu_explore_rt",
        "-p", "lingtu_sim_adapters",
        "--bin", "navd",
        "--bin", "lingtu_traversability_dds",
        "--bin", "lingtu_explore_dds",
        "--bin", "lingtu_nav_control",
        "--bin", "lingtu_motion_mock_dds",
        "--lib"
    ) + $CargoProfileArgs
    & $CargoCommand.Source @BuildArgs
    if ($LASTEXITCODE -ne 0) {
        throw "cargo build (nav_rt bins + cdylibs) failed with exit code $LASTEXITCODE"
    }

    $OutDir = Join-Path $CargoTargetDir $CargoOutSubdir
    $StageDir = Join-Path $BuildDirectory $Configuration
    $InspectionStageDir = Join-Path (Join-Path $BuildDirectory "inspection") $Configuration
    New-Item -ItemType Directory -Force -Path $StageDir | Out-Null
    New-Item -ItemType Directory -Force -Path $InspectionStageDir | Out-Null

    $Binaries = @(
        "navd.exe",
        "lingtu_traversability_dds.exe",
        "lingtu_explore_dds.exe",
        "lingtu_nav_control.exe",
        "lingtu_motion_mock_dds.exe"
    )
    foreach ($BinName in $Binaries) {
        $Src = Join-Path $OutDir $BinName
        if (-not (Test-Path -LiteralPath $Src -PathType Leaf)) {
            throw "Pure-Rust navigation binary missing: $Src"
        }
        Copy-Item -LiteralPath $Src -Destination (Join-Path $StageDir $BinName) -Force
    }

    $NavClientDll = Join-Path $OutDir "lingtu_nav_client.dll"
    if (-not (Test-Path -LiteralPath $NavClientDll -PathType Leaf)) {
        throw "Pure-Rust navigation cdylib missing: $NavClientDll"
    }
    Copy-Item -LiteralPath $NavClientDll -Destination (Join-Path $StageDir "lingtu_nav_client.dll") -Force
    Copy-Item -LiteralPath $NavClientDll -Destination (Join-Path $StageDir "lingtu_inspection_evidence_bridge.dll") -Force

    $InspectionDll = Join-Path $OutDir "lingtu_inspection_core_rs.dll"
    if (-not (Test-Path -LiteralPath $InspectionDll -PathType Leaf)) {
        throw "Pure-Rust inspection cdylib missing: $InspectionDll"
    }
    Copy-Item -LiteralPath $InspectionDll -Destination (Join-Path $InspectionStageDir "lingtu_inspection.dll") -Force

    $RunTests = (-not $SkipTests) -and ($env:LINGTU_SKIP_TESTS -ne "1")
    if ($RunTests) {
        $TestArgs = @(
            "test",
            "-p", "lingtu_nav_client",
            "-p", "lingtu_nav_rt",
            "-p", "lingtu_inspection_core_rs",
            "-p", "lingtu_traversability_rt",
            "-p", "lingtu_explore_rt",
            "-p", "lingtu_nav_sensors",
            "-p", "lingtu_nav_mission"
        ) + $CargoProfileArgs
        & $CargoCommand.Source @TestArgs
        if ($LASTEXITCODE -ne 0) {
            throw "cargo test failed with exit code $LASTEXITCODE"
        }
    }

    Write-Output (Join-Path $StageDir "navd.exe")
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

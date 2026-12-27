param(
    [string]$CargoExecutable = "",
    [ValidateSet("Release", "Debug")]
    [string]$Configuration = "Release",
    [string]$BuildDirectory = "",
    [switch]$SkipTests
)

$ErrorActionPreference = "Stop"

if (-not [Environment]::Is64BitProcess) {
    throw "The Windows native MuJoCo adapter build requires 64-bit PowerShell."
}

$Root = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$ManifestPath = Join-Path $Root "src\kernels\sim\sim_adapters\Cargo.toml"
if (-not (Test-Path -LiteralPath $ManifestPath -PathType Leaf)) {
    throw "Pure-Rust MuJoCo adapter manifest is missing: $ManifestPath"
}

if ([string]::IsNullOrWhiteSpace($BuildDirectory)) {
    $BuildDirectory = Join-Path $Root "build\windows-native-dds-adapter"
}
$OutputDirectory = Join-Path $BuildDirectory $Configuration

$CargoLookup = if ([string]::IsNullOrWhiteSpace($CargoExecutable)) { "cargo" } else { $CargoExecutable }
$CargoCommand = Get-Command $CargoLookup -ErrorAction SilentlyContinue
if (-not $CargoCommand) {
    throw "Rust cargo is required to build lingtu_sim_adapters. Install Rust/Cargo or pass -CargoExecutable."
}

$ProfileArgs = @()
$ProfileSubdir = "debug"
if ($Configuration -eq "Release") {
    $ProfileArgs = @("--release")
    $ProfileSubdir = "release"
}

$OriginalTargetDir = $env:CARGO_TARGET_DIR
if ([string]::IsNullOrWhiteSpace($OriginalTargetDir)) {
    $TargetDir = Join-Path $Root "build\cargo-target"
}
elseif ([System.IO.Path]::IsPathRooted($OriginalTargetDir)) {
    $TargetDir = $OriginalTargetDir
}
else {
    $TargetDir = Join-Path $Root $OriginalTargetDir
}

$Binaries = @(
    "lingtu_mujoco_driver_bridge",
    "lingtu_mujoco_sensor_publisher",
    "lingtu_truth_odom_publisher",
    "lingtu_imu_publisher",
    "lingtu_gnss_publisher",
    "lingtu_mujoco_cmd_vel_tap",
    "sensor_topic_rate_probe"
)

Push-Location $Root
try {
    $env:CARGO_TARGET_DIR = $TargetDir

    $RustEnvScript = Join-Path $PSScriptRoot "rust_env.ps1"
    if (Test-Path -LiteralPath $RustEnvScript -PathType Leaf) {
        . $RustEnvScript
    }

    $BuildArgs = @("build") + $ProfileArgs + @(
        "--locked",
        "--manifest-path", $ManifestPath,
        "--bins"
    )
    & $CargoCommand.Source @BuildArgs
    if ($LASTEXITCODE -ne 0) {
        throw "Cargo build failed with exit code $LASTEXITCODE"
    }

    New-Item -ItemType Directory -Force -Path $OutputDirectory | Out-Null
    $CargoOutputDir = Join-Path $TargetDir $ProfileSubdir
    foreach ($Binary in $Binaries) {
        $SourcePath = Join-Path $CargoOutputDir "$Binary.exe"
        if (-not (Test-Path -LiteralPath $SourcePath -PathType Leaf)) {
            throw "Pure-Rust MuJoCo adapter binary is missing after build: $SourcePath"
        }
        $DestinationPath = Join-Path $OutputDirectory "$Binary.exe"
        Copy-Item -LiteralPath $SourcePath -Destination $DestinationPath -Force
    }

    if (-not $SkipTests) {
        $TestArgs = @("test") + $ProfileArgs + @(
            "-p", "lingtu_sim_adapters",
            "--locked"
        )
        & $CargoCommand.Source @TestArgs
        if ($LASTEXITCODE -ne 0) {
            throw "Cargo tests failed with exit code $LASTEXITCODE"
        }
    }
}
finally {
    if ($null -eq $OriginalTargetDir) {
        Remove-Item Env:CARGO_TARGET_DIR -ErrorAction SilentlyContinue
    }
    else {
        $env:CARGO_TARGET_DIR = $OriginalTargetDir
    }
    Pop-Location
}

Write-Output "Built Windows native MuJoCo DDS adapter in $OutputDirectory"
Write-Output "Built 7 pure-Rust lingtu_sim_adapters executables with static lingtu_zenoh_bus."

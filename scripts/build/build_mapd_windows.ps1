param(
    [ValidateSet("Release", "Debug")]
    [string]$Configuration = "Release",
    [string]$BuildDirectory = "",
    [string]$CargoExecutable = "",
    [switch]$SkipTests
)

$ErrorActionPreference = "Stop"

if (-not [Environment]::Is64BitProcess) {
    throw "The Windows native maps runtime build requires 64-bit PowerShell."
}

$Root = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$MapsRtManifest = Join-Path $Root "src\kernels\maps\maps_rt\Cargo.toml"
$MapCoreManifest = Join-Path $Root "src\kernels\maps\map_core\Cargo.toml"
$MapOptManifest = Join-Path $Root "src\kernels\slam\map_opt_core\Cargo.toml"

if (-not (Test-Path -LiteralPath $MapsRtManifest -PathType Leaf)) {
    throw "Pure-Rust maps runtime manifest is missing: $MapsRtManifest"
}

if ([string]::IsNullOrWhiteSpace($BuildDirectory)) {
    $BuildDirectory = Join-Path $Root "build\maps-windows"
}
if (-not [System.IO.Path]::IsPathRooted($BuildDirectory)) {
    $BuildDirectory = Join-Path $Root $BuildDirectory
}
$StageDir = Join-Path $BuildDirectory $Configuration
$PruneStageDir = Join-Path (Join-Path $Root "build\prune") $Configuration
$PgoStageDir = Join-Path (Join-Path $Root "build\map_optimization") $Configuration
$PgoTarget = Join-Path $PgoStageDir "lt_pgo.exe"

$CargoLookup = if ([string]::IsNullOrWhiteSpace($CargoExecutable)) { "cargo" } else { $CargoExecutable }
$CargoCommand = Get-Command $CargoLookup -ErrorAction SilentlyContinue
if (-not $CargoCommand) {
    $FallbackCargo = Join-Path $env:USERPROFILE ".cargo\bin\cargo.exe"
    if ([string]::IsNullOrWhiteSpace($CargoExecutable) -and (Test-Path -LiteralPath $FallbackCargo -PathType Leaf)) {
        $CargoCommand = Get-Command $FallbackCargo -ErrorAction Stop
    }
    else {
        throw "Rust cargo is required to build the pure-Rust maps runtime. Install Rust/Cargo or pass -CargoExecutable."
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

    $BuildArgs = @(
        "build",
        "-p", "lingtu_maps_rt",
        "--bins"
    ) + $CargoProfileArgs
    & $CargoCommand.Source @BuildArgs
    if ($LASTEXITCODE -ne 0) {
        throw "cargo build (lingtu_maps_rt) failed with exit code $LASTEXITCODE"
    }

    $PruneBuildArgs = @(
        "build",
        "-p", "lingtu_map_core_rs",
        "--bin", "prune"
    ) + $CargoProfileArgs
    & $CargoCommand.Source @PruneBuildArgs
    if ($LASTEXITCODE -ne 0) {
        throw "cargo build (prune) failed with exit code $LASTEXITCODE"
    }

    $OutDir = Join-Path $CargoTargetDir $CargoOutSubdir
    New-Item -ItemType Directory -Force -Path $StageDir | Out-Null
    New-Item -ItemType Directory -Force -Path $PruneStageDir | Out-Null

    foreach ($BinName in @("mapd.exe", "lingtu-mapctl.exe")) {
        $Src = Join-Path $OutDir $BinName
        if (-not (Test-Path -LiteralPath $Src -PathType Leaf)) {
            throw "Pure-Rust maps binary missing after build: $Src"
        }
        Copy-Item -LiteralPath $Src -Destination (Join-Path $StageDir $BinName) -Force
    }

    $PruneSrc = Join-Path $OutDir "prune.exe"
    if (-not (Test-Path -LiteralPath $PruneSrc -PathType Leaf)) {
        throw "Pure-Rust prune binary missing after build: $PruneSrc"
    }
    Copy-Item -LiteralPath $PruneSrc -Destination (Join-Path $PruneStageDir "prune.exe") -Force
    Copy-Item -LiteralPath $PruneSrc -Destination (Join-Path $StageDir "prune.exe") -Force

    if ((-not (Test-Path -LiteralPath $PgoTarget -PathType Leaf)) -and (Test-Path -LiteralPath $MapOptManifest -PathType Leaf)) {
        $PgoBuildArgs = @(
            "build",
            "-p", "lingtu_map_opt_core",
            "--bin", "lt_pgo"
        ) + $CargoProfileArgs
        & $CargoCommand.Source @PgoBuildArgs
        if ($LASTEXITCODE -ne 0) {
            throw "cargo build (lt_pgo) failed with exit code $LASTEXITCODE"
        }
        $PgoSrc = Join-Path $OutDir "lt_pgo.exe"
        if (-not (Test-Path -LiteralPath $PgoSrc -PathType Leaf)) {
            throw "Pure-Rust lt_pgo binary missing after build: $PgoSrc"
        }
        New-Item -ItemType Directory -Force -Path $PgoStageDir | Out-Null
        Copy-Item -LiteralPath $PgoSrc -Destination $PgoTarget -Force
    }

    $RunTests = (-not $SkipTests) -and ($env:LINGTU_SKIP_TESTS -ne "1")
    if ($RunTests) {
        $TestArgs = @(
            "test",
            "-p", "lingtu_maps_rt"
        ) + $CargoProfileArgs
        & $CargoCommand.Source @TestArgs
        if ($LASTEXITCODE -ne 0) {
            throw "cargo test (lingtu_maps_rt) failed with exit code $LASTEXITCODE"
        }
    }

    Write-Output (Join-Path $StageDir "mapd.exe")
    Write-Output (Join-Path $StageDir "lingtu-mapctl.exe")
    Write-Output (Join-Path $PruneStageDir "prune.exe")
    if (Test-Path -LiteralPath $PgoTarget -PathType Leaf) {
        Write-Output $PgoTarget
    }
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

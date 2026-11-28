# Pure-Cargo Windows MSVC builder for the drop-in Rust slamctl binary.
[CmdletBinding()]
param(
    [string]$BuildDir = "",
    [ValidateSet("Release", "Debug")]
    [string]$Configuration = "Release",
    [switch]$SkipTests
)

$ErrorActionPreference = "Stop"
$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
if ([string]::IsNullOrWhiteSpace($BuildDir)) {
    $BuildDir = Join-Path $RepoRoot "build\slam-core-windows-x64\stage\bin"
}
$TargetDir = if ($env:CARGO_TARGET_DIR) { $env:CARGO_TARGET_DIR } else { Join-Path $RepoRoot "build\cargo-target" }

$Cargo = Get-Command cargo -ErrorAction SilentlyContinue
if (-not $Cargo) {
    throw "cargo is required to build slamctl.exe"
}

$BuildArgs = @("build")
$TestArgs = @("test")
if ($Configuration -eq "Release") {
    $BuildArgs += "--release"
    $TestArgs += "--release"
}
$ManifestPath = Join-Path $RepoRoot "Cargo.toml"
$BuildArgs += @("--manifest-path", $ManifestPath, "-p", "lingtu_slam_rt", "--bin", "slamctl")
$TestArgs += @("--manifest-path", $ManifestPath, "-p", "lingtu_slam_rt")
$ProfileDir = if ($Configuration -eq "Release") { "release" } else { "debug" }

$PreviousTargetDir = $env:CARGO_TARGET_DIR
try {
    $env:CARGO_TARGET_DIR = $TargetDir
    & $Cargo.Source @BuildArgs
    if ($LASTEXITCODE -ne 0) {
        throw "cargo build slamctl failed with exit code $LASTEXITCODE"
    }

    if (-not $SkipTests) {
        & $Cargo.Source @TestArgs
        if ($LASTEXITCODE -ne 0) {
            throw "cargo test lingtu_slam_rt failed with exit code $LASTEXITCODE"
        }
    }
}
finally {
    $env:CARGO_TARGET_DIR = $PreviousTargetDir
}

$SourceBin = Join-Path $TargetDir "$ProfileDir\slamctl.exe"
if (-not (Test-Path -LiteralPath $SourceBin -PathType Leaf)) {
    throw "build finished but slamctl.exe is missing: $SourceBin"
}

New-Item -ItemType Directory -Force -Path $BuildDir | Out-Null
$DestBin = Join-Path $BuildDir "slamctl.exe"
Copy-Item -LiteralPath $SourceBin -Destination $DestBin -Force

$PreviousErrorAction = $ErrorActionPreference
try {
    $ErrorActionPreference = "Continue"
    $HelpText = ((& $DestBin --help 2>&1) | Out-String)
    $HelpExit = $LASTEXITCODE
}
finally {
    $ErrorActionPreference = $PreviousErrorAction
}
if ($HelpExit -ne 2 -or -not $HelpText.Contains("usage: slamctl ")) {
    throw "staged slamctl.exe smoke check failed (exit=$HelpExit): $($HelpText.Trim())"
}

Write-Output $DestBin

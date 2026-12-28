# Build and test the pure-Rust saved-map optimization library (lingtu_map_opt_core) on Windows.
param(
    [ValidateRange(0, 32)][int]$Jobs = 0,
    [switch]$SkipTests
)

$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$targetDir = if ($env:CARGO_TARGET_DIR) { $env:CARGO_TARGET_DIR } else { Join-Path $repo 'build/cargo-target' }

$cargoCmd = Get-Command cargo -ErrorAction SilentlyContinue
if (-not $cargoCmd) {
    $defaultCargo = Join-Path $HOME '.cargo\bin\cargo.exe'
    if (Test-Path $defaultCargo) {
        $env:PATH = "$(Split-Path $defaultCargo);$env:PATH"
    } else {
        throw 'cargo is required to build lingtu_map_opt_core.'
    }
}

$env:CARGO_TARGET_DIR = $targetDir
if ($Jobs -gt 0) {
    $env:CARGO_BUILD_JOBS = "$Jobs"
}

$RustEnvScript = Join-Path $PSScriptRoot 'rust_env.ps1'
if (Test-Path -LiteralPath $RustEnvScript -PathType Leaf) {
    . $RustEnvScript
}

Push-Location $repo
try {
    & cargo build --release -p lingtu_map_opt_core --lib
    if ($LASTEXITCODE -ne 0) {
        throw "cargo build (lingtu_map_opt_core) failed with exit code $LASTEXITCODE"
    }

    if (-not $SkipTests) {
        & cargo test --release -p lingtu_map_opt_core
        if ($LASTEXITCODE -ne 0) {
            throw "cargo test (lingtu_map_opt_core) failed with exit code $LASTEXITCODE"
        }
    }

    Write-Output "Pure-Rust map optimization library ready: lingtu_map_opt_core"
} finally {
    Pop-Location
}

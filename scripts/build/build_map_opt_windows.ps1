# Build and test the pure-Rust saved-map optimizer tools (lt_pgo, lt_loop_verify) on Windows.
param(
    [ValidateRange(1, 16)][int]$Jobs = 4,
    [switch]$SkipTests
)

$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$outDir = Join-Path $repo 'build/map_optimization/Release'
$targetDir = if ($env:CARGO_TARGET_DIR) { $env:CARGO_TARGET_DIR } else { Join-Path $repo 'build/cargo-target' }

$cargoCmd = Get-Command cargo -ErrorAction SilentlyContinue
if (-not $cargoCmd) {
    $defaultCargo = Join-Path $HOME '.cargo\bin\cargo.exe'
    if (Test-Path $defaultCargo) {
        $env:PATH = "$(Split-Path $defaultCargo);$env:PATH"
    } else {
        throw 'cargo is required to build lt_pgo and lt_loop_verify.'
    }
}

$env:CARGO_TARGET_DIR = $targetDir
$env:CARGO_BUILD_JOBS = "$Jobs"

Push-Location $repo
try {
    & cargo build --release -p lingtu_map_opt_core --bin lt_pgo --bin lt_loop_verify
    if ($LASTEXITCODE -ne 0) {
        throw "cargo build (lingtu_map_opt_core) failed with exit code $LASTEXITCODE"
    }

    if (-not $SkipTests) {
        & cargo test --release -p lingtu_map_opt_core
        if ($LASTEXITCODE -ne 0) {
            throw "cargo test (lingtu_map_opt_core) failed with exit code $LASTEXITCODE"
        }
    }

    New-Item -ItemType Directory -Force -Path $outDir | Out-Null
    foreach ($name in @('lt_pgo.exe', 'lt_loop_verify.exe')) {
        $src = Join-Path $targetDir "release/$name"
        if (-not (Test-Path $src)) {
            throw "Expected binary missing after build: $src"
        }
        Copy-Item -Force $src (Join-Path $outDir $name)
    }
    Write-Output "Pure-Rust saved-map tools ready: $outDir"
} finally {
    Pop-Location
}

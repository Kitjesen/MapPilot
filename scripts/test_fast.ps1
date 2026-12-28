# Fast local test runner for LingTu (Python parallel pytest + Rust cargo-nextest + sccache/lld).
# Examples:
#   .\scripts\test_fast.ps1                             # Fast non-sim Python unit suite (auto physical-core workers, cap 8)
#   .\scripts\test_fast.ps1 tests/nav/ tests/memory/    # Specific Python paths
#   .\scripts\test_fast.ps1 -RustCrate lingtu_mls_core -FastCompile # Fast O0 Rust lib tests (sccache + nextest)
[CmdletBinding(PositionalBinding = $false)]
param(
    [string]$RustCrate = "",
    [switch]$RustAllTargets,
    [switch]$NavOpt,
    [switch]$FastCompile,
    [switch]$IncludeSim,
    [string]$Workers = "",
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$ExtraArgs
)

$ErrorActionPreference = "Stop"
if ([string]::IsNullOrWhiteSpace($Workers)) {
    # Match physical core count (capped at 8 on Windows) so xdist workers avoid
    # 16x Python import thrashing and socket/subprocess test timeout starvation.
    $HalfLogical = [Math]::Max(4, [int][Math]::Floor([Environment]::ProcessorCount / 2))
    $Workers = [string][Math]::Min(8, $HalfLogical)
}
$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path

if (-not [string]::IsNullOrWhiteSpace($RustCrate)) {
    . (Join-Path $PSScriptRoot "build\rust_env.ps1")
    Push-Location $RepoRoot
    try {
        $HasNextest = $null -ne (Get-Command "cargo-nextest" -ErrorAction SilentlyContinue)
        $Cmd = if ($HasNextest) { @("nextest", "run") } else { @("test") }
        $Cmd += @("-p", $RustCrate)
        if (-not $RustAllTargets) {
            $Cmd += "--lib"
        }
        if ($NavOpt) {
            $Cmd += if ($HasNextest) { @("--cargo-profile", "nav-opt") } else { @("--profile", "nav-opt") }
        }
        elseif ($FastCompile) {
            # Override per-crate test opt-level=1 back to 0 for rapid edit-compile-test loops
            # (e.g. lingtu_mls_core drops from ~316s clean compile to ~38s with +0.35s test run).
            $Cmd += @("--config", "profile.test.package.$RustCrate.opt-level=0")
        }
        if ($ExtraArgs) {
            $Cmd += $ExtraArgs
        }
        Write-Host "Running: cargo $($Cmd -join ' ')"
        & cargo @Cmd
        exit $LASTEXITCODE
    }
    finally {
        Pop-Location
    }
}

$Python = Join-Path $RepoRoot ".venv\Scripts\python.exe"
if (-not (Test-Path -LiteralPath $Python -PathType Leaf)) {
    $FallbackPython = "D:\inovxio\brain\lingtu\.venv\Scripts\python.exe"
    if (Test-Path -LiteralPath $FallbackPython -PathType Leaf) {
        $Python = $FallbackPython
    }
    else {
        $Python = (Get-Command "python" -ErrorAction Stop).Source
    }
}

$env:PYTHONPATH = Join-Path $RepoRoot "src"

$Targets = @()
if ($ExtraArgs -and $ExtraArgs.Count -gt 0) {
    $Targets = $ExtraArgs
}
elseif ($IncludeSim) {
    $Targets = @("tests/")
}
else {
    $Targets = @(
        "tests/contracts/",
        "tests/docs/",
        "tests/drivers/",
        "tests/localization/",
        "tests/memory/",
        "tests/nav/",
        "tests/perception/",
        "tests/runtime/",
        "tests/lingtu/"
    )
}

$HasXdist = (& $Python -c "import importlib.util; print(1 if importlib.util.find_spec('xdist') else 0)").Trim() -eq "1"
$PytestArgs = @("-m", "pytest", "-q", "--tb=short")
if ($HasXdist -and $Workers -ne "0" -and $Workers -ne "1") {
    $PytestArgs += @("-n", $Workers, "--dist=load")
}
$PytestArgs += $Targets

Push-Location $RepoRoot
try {
    Write-Host "Running: $Python $($PytestArgs -join ' ')"
    & $Python @PytestArgs
    exit $LASTEXITCODE
}
finally {
    Pop-Location
}

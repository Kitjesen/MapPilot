# Fast local test runner for LingTu (Python parallel pytest + Rust cargo-nextest + sccache/lld).
# Examples:
#   .\scripts\test_fast.ps1                             # Fast non-sim Python unit suite (-n auto)
#   .\scripts\test_fast.ps1 tests/nav/ tests/memory/    # Specific Python paths (-n auto)
#   .\scripts\test_fast.ps1 -RustCrate lingtu_nav_local # Fast Rust lib tests (sccache + nextest)
[CmdletBinding(PositionalBinding = $false)]
param(
    [string]$RustCrate = "",
    [switch]$RustAllTargets,
    [switch]$NavOpt,
    [switch]$IncludeSim,
    [string]$Workers = "4",
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$ExtraArgs
)

$ErrorActionPreference = "Stop"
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

$env:PYTHONDONTWRITEBYTECODE = "1"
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
    $PytestArgs += @("-n", $Workers, "--dist=loadfile")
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

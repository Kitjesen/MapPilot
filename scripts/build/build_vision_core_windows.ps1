param([string[]]$Python)

$ErrorActionPreference = 'Stop'
$previousPython = $env:PYO3_PYTHON
Push-Location -LiteralPath (Join-Path $PSScriptRoot '..\..')
try {
    if (-not $Python) {
        $Python = @('.venv\Scripts\python.exe', '.venv-mujoco4\Scripts\python.exe') |
            Where-Object { Test-Path -LiteralPath $_ }
    }
    if (-not $Python) { throw 'Specify a Python executable with -Python.' }
    $RustEnvScript = Join-Path $PSScriptRoot 'rust_env.ps1'
    if (Test-Path -LiteralPath $RustEnvScript -PathType Leaf) {
        . $RustEnvScript
    }
    New-Item -ItemType Directory -Force -Path build/kernels | Out-Null
    foreach ($exe in $Python) {
        $env:PYO3_PYTHON = (Resolve-Path -LiteralPath $exe).Path
        $suffix = & $env:PYO3_PYTHON -c "import sysconfig; print(sysconfig.get_config_var('EXT_SUFFIX'))"
        if ($LASTEXITCODE -ne 0) { throw "Cannot get extension suffix from $exe" }
        cargo build --locked --release -p lingtu_vision_core --target-dir build/cargo-target
        if ($LASTEXITCODE -ne 0) { throw "Vision core build failed for $exe" }
        $out = "build/kernels/lingtu_vision_core$suffix"
        Copy-Item -LiteralPath build/cargo-target/release/lingtu_vision_core.dll -Destination $out
        Write-Output "$exe -> $out"
    }
}
finally {
    $env:PYO3_PYTHON = $previousPython
    Pop-Location
}

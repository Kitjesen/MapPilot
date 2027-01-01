<#
.SYNOPSIS
Open a dedicated Windows conhost WASD control window using native Rust Zenoh teleop.
.DESCRIPTION
Connects directly to the robot's native Zenoh bus (UDP by default, no SSH pipe)
with focus-gated classic conhost input, release-first arming, fixed assisted
mode (manual_mode=false), 350 ms freshness watchdog, 1 s downlink watchdog,
runtime speed gears (1/2/3 + Shift slow), live 1-line HUD, and confirmed
HOLD/RELEASE stop on exit.
.EXAMPLE
.\scripts\operator-wasd.ps1 -Robot 192.168.66.13 -Speed 0.5 -TurnRate 0.6
.EXAMPLE
.\scripts\operator-wasd.ps1 -Hotspot -Speed 0.5 -TurnRate 0.6
.EXAMPLE
.\scripts\operator-wasd.ps1
Connects to the local Zenoh bus on domain 0 (e.g. local simulation).
#>
[CmdletBinding()]
param(
    [string]$Robot = '',
    [switch]$Hotspot,
    [string]$Connect = '',
    [ValidateSet('udp', 'tcp')]
    [string]$Transport = 'udp',
    [ValidateRange(1, 65535)]
    [int]$Port = 17447,
    [ValidateRange(0, 232)]
    [int]$DomainId = 0,
    [ValidateScript({ $_ -gt 0 -and -not [double]::IsInfinity($_) })]
    [double]$Speed = 0.2,
    [ValidateScript({ $_ -gt 0 -and -not [double]::IsInfinity($_) })]
    [double]$TurnRate = 0.35,
    [string]$SourceId = 'operator-keyboard',
    [string]$Binary = '',
    [switch]$Build
)

$ErrorActionPreference = 'Stop'
if ($env:OS -ne 'Windows_NT') {
    throw 'The Windows WASD launcher requires Windows and classic conhost.'
}

if ($Hotspot -and -not $Robot.Trim() -and -not $Connect.Trim()) {
    $Robot = '192.168.50.1'
}

$repositoryPath = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$targetRoot = if ($env:CARGO_TARGET_DIR) {
    [System.IO.Path]::GetFullPath($env:CARGO_TARGET_DIR)
} else {
    Join-Path $repositoryPath 'build\cargo-target'
}
$releaseBin = Join-Path $targetRoot 'release\lingtu_operator_keyboard.exe'
$debugBin = Join-Path $targetRoot 'debug\lingtu_operator_keyboard.exe'

if ($Binary) {
    $binPath = [System.IO.Path]::GetFullPath($Binary)
    if (-not (Test-Path -LiteralPath $binPath -PathType Leaf)) {
        throw "Keyboard binary not found: $binPath"
    }
} elseif ($Build -or (-not (Test-Path -LiteralPath $releaseBin -PathType Leaf) -and -not (Test-Path -LiteralPath $debugBin -PathType Leaf))) {
    Write-Host 'Building lingtu_operator_keyboard (release)...'
    & cargo build --manifest-path (Join-Path $repositoryPath 'Cargo.toml') --release -p lingtu_operator_keyboard --bin lingtu_operator_keyboard
    if ($LASTEXITCODE -ne 0 -or -not (Test-Path -LiteralPath $releaseBin -PathType Leaf)) {
        throw 'Failed to build lingtu_operator_keyboard.exe'
    }
    $binPath = $releaseBin
} elseif (Test-Path -LiteralPath $releaseBin -PathType Leaf) {
    $binPath = $releaseBin
} else {
    $binPath = $debugBin
}

$culture = [System.Globalization.CultureInfo]::InvariantCulture
$cliArgs = @(
    '--domain-id', $DomainId.ToString($culture),
    '--speed', $Speed.ToString($culture),
    '--turn-rate', $TurnRate.ToString($culture),
    '--source-id', $SourceId
)
if ($Robot.Trim()) {
    $cliArgs += @('--robot', $Robot.Trim(), '--transport', $Transport, '--port', $Port.ToString($culture))
}
if ($Connect.Trim()) {
    $cliArgs += @('--connect', $Connect.Trim())
}

$quote = { param([string]$s) "'" + $s.Replace("'", "''") + "'" }
$quotedRepo = & $quote $repositoryPath
$quotedBin = & $quote $binPath
$quotedArgArray = ($cliArgs | ForEach-Object { & $quote $_ }) -join ', '

$childScript = @"
`$ErrorActionPreference = 'Stop'
`$keyboardExitCode = 1
try {
    Set-Location -LiteralPath $quotedRepo
    `$kbArgs = @($quotedArgArray)
    & $quotedBin @kbArgs
    `$keyboardExitCode = `$LASTEXITCODE
} catch {
    Write-Host ('Keyboard launcher failed: ' + `$_.Exception.Message) -ForegroundColor Red
} finally {
    Write-Host ('Keyboard client exited with code ' + `$keyboardExitCode)
    Read-Host 'Press Enter to close this window' | Out-Null
}
exit `$keyboardExitCode
"@

$encodedScript = [Convert]::ToBase64String([Text.Encoding]::Unicode.GetBytes($childScript))
$consoleHostPath = Join-Path $env:SystemRoot 'System32\conhost.exe'
$shellPath = Join-Path $env:SystemRoot 'System32\WindowsPowerShell\v1.0\powershell.exe'
$consoleArguments = '"' + $shellPath + '" -NoLogo -NoProfile -ExecutionPolicy Bypass -EncodedCommand ' + $encodedScript
Start-Process -FilePath $consoleHostPath -ArgumentList $consoleArguments `
    -WorkingDirectory $repositoryPath -WindowStyle Normal -PassThru

# Deployment helper: pull the current branch or push SHA1 delta changes to a robot checkout.

param(
    [string]$TargetHost = $env:LINGTU_TARGET_HOST,
    [string]$TargetUser = $env:LINGTU_TARGET_USER,
    [string]$RemotePath = "~/data/inovxio/lingtu",
    [ValidateSet("Pull", "Delta")]
    [string]$Mode = "Pull",
    [string]$Robot = "",
    [string]$WebDist = "",
    [string]$RemoteWebDir = "",
    [string]$RemoteWebTar = "",
    [string]$IdentityFile = "",
    [string]$HostKeyAlias = "",
    [int]$ProxyPort = 0
)

$ErrorActionPreference = "Stop"

if ([string]::IsNullOrWhiteSpace($TargetHost)) {
    throw "Set -TargetHost or LINGTU_TARGET_HOST."
}
if ([string]::IsNullOrWhiteSpace($TargetUser)) {
    throw "Set -TargetUser or LINGTU_TARGET_USER."
}
if ($TargetHost -notmatch '^[A-Za-z0-9.-]+$') {
    throw "TargetHost contains unsupported characters."
}
if ($TargetUser -notmatch '^[A-Za-z_][A-Za-z0-9_-]*$') {
    throw "TargetUser contains unsupported characters."
}

$target = "${TargetUser}@${TargetHost}"
if ($Mode -eq "Delta") {
    $repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
    $deltaScript = Join-Path $PSScriptRoot "delta_sync.py"
    $pyArgs = @($deltaScript, "--host", $target, "--source", $repoRoot, "--remote-dir", $RemotePath)
    if ($IdentityFile) { $pyArgs += @("--identity", $IdentityFile) }
    if ($HostKeyAlias) { $pyArgs += @("--host-key-alias", $HostKeyAlias) }
    if ($Robot) { $pyArgs += @("--robot", $Robot) }
    if ($WebDist) {
        $pyArgs += @("--web-dist", $WebDist)
        if ($RemoteWebDir) { $pyArgs += @("--remote-web-dir", $RemoteWebDir) }
        if ($RemoteWebTar) { $pyArgs += @("--remote-web-tar", $RemoteWebTar) }
    }
    Write-Host "=== LingTu delta sync ===" -ForegroundColor Cyan
    Write-Host "Target: ${target}:$RemotePath"
    & python @pyArgs
    if ($LASTEXITCODE -ne 0) {
        throw "delta_sync.py failed"
    }
    return
}

$remotePathExpr = if ($RemotePath -eq "~") {
    '"$HOME"'
} elseif ($RemotePath.StartsWith("~/")) {
    '"$HOME/"' + "'" + ($RemotePath.Substring(2) -replace "'", "'\\''") + "'"
} else {
    "'" + ($RemotePath -replace "'", "'\\''") + "'"
}
$remoteCommand = "export GIT_DISCOVERY_ACROSS_FILESYSTEM=1; cd $remotePathExpr && git pull --ff-only && echo 'REMOTE_HEAD='`$(git log --oneline -1)"

Write-Host "=== LingTu robot sync ===" -ForegroundColor Cyan
Write-Host "Target: ${target}:$RemotePath"

if ($ProxyPort -gt 0) {
    $output = ssh -R "${ProxyPort}:127.0.0.1:${ProxyPort}" $target "https_proxy=http://localhost:$ProxyPort http_proxy=http://localhost:$ProxyPort $remoteCommand"
} else {
    $output = ssh $target $remoteCommand
}
if ($LASTEXITCODE -ne 0) {
    throw "git pull failed"
}
$headLine = ($output | Where-Object { $_ -like 'REMOTE_HEAD=*' } | Select-Object -Last 1)
if ($headLine) {
    Write-Host ("Remote HEAD: " + $headLine.Substring("REMOTE_HEAD=".Length))
} else {
    $output | ForEach-Object { Write-Host $_ }
}

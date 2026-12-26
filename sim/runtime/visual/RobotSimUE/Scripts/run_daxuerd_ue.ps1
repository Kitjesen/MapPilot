param(
    [string]$UnrealRoot = $(if ($env:UE_5_8_ROOT) { $env:UE_5_8_ROOT } else { 'D:\Program Files\Epic Games\UE_5.8' }),
    [string]$EnvGlb,
    [string]$EvidenceRoot,
    [switch]$Unattended
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

$projectRoot = Split-Path -Parent $PSScriptRoot
$repoRoot = (Resolve-Path (Join-Path $projectRoot '..\..\..\..')).Path
$uproject = Join-Path $projectRoot 'RobotSimUE.uproject'
$scriptPath = Join-Path $PSScriptRoot 'build_daxuerd_ue.py'
$editorExe = Join-Path $UnrealRoot 'Engine\Binaries\Win64\UnrealEditor.exe'

if (-not (Test-Path -LiteralPath $editorExe -PathType Leaf)) {
    throw "UE 5.8 UnrealEditor.exe not found at: $editorExe. Restore UE 5.8 or pass -UnrealRoot / set UE_5_8_ROOT."
}

$resolvedGlb = if ($EnvGlb) { (Resolve-Path -LiteralPath $EnvGlb).Path } else { Join-Path $repoRoot 'build\daxuerd-urban-ue\daxuerd_urban_env.glb' }
if (-not (Test-Path -LiteralPath $resolvedGlb -PathType Leaf)) {
    throw "Environment GLB not found: $resolvedGlb. Run build_urban_city.py first."
}

$resolvedEvidence = if ($EvidenceRoot) { [System.IO.Path]::GetFullPath($EvidenceRoot) } else { Join-Path $repoRoot 'build\daxuerd-urban-ue\unreal' }
$ddcDir = Join-Path $resolvedEvidence 'ddc'
New-Item -ItemType Directory -Path $resolvedEvidence -Force | Out-Null
New-Item -ItemType Directory -Path $ddcDir -Force | Out-Null

${env:UE-LocalDataCachePath} = $ddcDir
${env:UE-SharedDataCachePath} = 'None'
$env:LINGTU_DAXUERD_ENV_GLB = $resolvedGlb
$env:LINGTU_DAXUERD_EVIDENCE_ROOT = $resolvedEvidence
$env:LINGTU_DAXUERD_UNATTENDED = if ($Unattended) { '1' } else { '0' }

$unrealLog = Join-Path $resolvedEvidence 'UnrealEditor.log'
$argsList = @(
    "`"$uproject`"",
    "-ExecCmds=`"py $scriptPath`"",
    '-NoCompile',
    '-NoSplash',
    '-nop4',
    '-DDC-ForceMemoryCache',
    '-log',
    "-abslog=`"$unrealLog`""
)
if ($Unattended) {
    $argsList += '-unattended'
}

& $editorExe @argsList
if ($LASTEXITCODE -ne 0) {
    throw "UnrealEditor exited with code $LASTEXITCODE (see $unrealLog)"
}

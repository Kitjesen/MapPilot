param(
    [string]$UnrealRoot = $(if ($env:UE_5_8_ROOT) { $env:UE_5_8_ROOT } else { 'D:\Program Files\Epic Games\UE_5.8' }),
    [string]$Map = '/Game/RobotSim/Maps/DaxueRd_Forma',
    [string]$RunId = 'daxuerd-ue-live-01',
    [int]$Frames = 300,
    [int]$SnapshotPort = 25123,
    [ValidateSet('visual-applied', 'session-ready')]
    [string]$Gate = 'visual-applied'
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')).Path
$python = Join-Path $repoRoot '.venv\Scripts\python.exe'
$sessionYaml = Join-Path $repoRoot 'sim\sessions\examples\thunderv4_daxuerd_unreal\session.yaml'
$artifactRoot = Join-Path $repoRoot 'build\daxuerd-urban-ue'
$bundleDir = Join-Path $artifactRoot 'live_bundle'
$runRoot = Join-Path $artifactRoot 'runs'
$mujocoHost = Join-Path $repoRoot 'build\mujoco-runtime-physics-win\Release\lingtu_mujoco_headless.exe'
$editorExe = Join-Path $UnrealRoot 'Engine\Binaries\Win64\UnrealEditor.exe'
$uproject = Join-Path $repoRoot 'sim\runtime\visual\RobotSimUE\RobotSimUE.uproject'

if (-not (Test-Path -LiteralPath $python -PathType Leaf)) {
    throw "Python venv not found: $python"
}
if (-not (Test-Path -LiteralPath $mujocoHost -PathType Leaf)) {
    throw "MuJoCo C++ host not found: $mujocoHost"
}
if (-not (Test-Path -LiteralPath $editorExe -PathType Leaf)) {
    throw "UE 5.8 UnrealEditor.exe not found: $editorExe. Restore UE 5.8 or pass -UnrealRoot / set UE_5_8_ROOT."
}

New-Item -ItemType Directory -Path $runRoot -Force | Out-Null

# Resolve deterministic 6-plan bundle using the official CatalogResolver CLI.
& $python -m sim.catalog resolve --repo-root $repoRoot --artifact-root $artifactRoot $sessionYaml --output-dir live_bundle
if ($LASTEXITCODE -ne 0) {
    throw "CatalogResolver failed for $sessionYaml (exit $LASTEXITCODE)"
}

& $python -m sim.runtime.coordinator.live_visual `
    $bundleDir `
    --repo-root $repoRoot `
    --run-root $runRoot `
    --mujoco-host $mujocoHost `
    --unreal-editor $editorExe `
    --uproject $uproject `
    --map $Map `
    --run-id $RunId `
    --snapshot-port $SnapshotPort `
    --gate $Gate `
    --frames $Frames
if ($LASTEXITCODE -ne 0) {
    throw "live_visual exited with $LASTEXITCODE"
}

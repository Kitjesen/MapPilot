from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest

pytestmark = pytest.mark.skipif(os.name != "nt", reason="Windows-only build script")

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "build" / "build_slam_core_windows.ps1"
POWERSHELL = shutil.which("pwsh") or shutil.which("powershell")


def _run_script(*arguments: str, env: dict[str, str] | None = None) -> subprocess.CompletedProcess[str]:
    assert POWERSHELL is not None
    return subprocess.run(
        [POWERSHELL, "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", str(SCRIPT), *arguments],
        cwd=ROOT,
        check=False,
        capture_output=True,
        text=True,
        env=env,
    )


def _run_staged_loader_helper(executable: Path, expected_usage: str) -> subprocess.CompletedProcess[str]:
    assert POWERSHELL is not None
    command = r"""
$ErrorActionPreference = 'Stop'
$tokens = $null
$errors = $null
$ast = [System.Management.Automation.Language.Parser]::ParseFile($env:LINGTU_TEST_SCRIPT, [ref]$tokens, [ref]$errors)
$function = $ast.Find({
    param($node)
    $node -is [System.Management.Automation.Language.FunctionDefinitionAst] -and
        $node.Name -eq 'Assert-StagedExecutableLoads'
}, $true)
if (-not $function) { throw 'Assert-StagedExecutableLoads was not found' }
Invoke-Expression $function.Extent.Text
Assert-StagedExecutableLoads $env:LINGTU_TEST_EXECUTABLE $env:LINGTU_TEST_USAGE
"""
    environment = os.environ.copy()
    environment["PATH"] = rf"C:\lingtu-forbidden-path;{environment.get('PATH', '')}"
    environment["LINGTU_TEST_SCRIPT"] = str(SCRIPT)
    environment["LINGTU_TEST_EXECUTABLE"] = str(executable)
    environment["LINGTU_TEST_USAGE"] = expected_usage
    return subprocess.run(
        [POWERSHELL, "-NoProfile", "-Command", command],
        cwd=ROOT,
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )


def test_staged_loader_smoke_uses_only_system_path_and_accepts_help_exit_two(tmp_path: Path) -> None:
    executable = tmp_path / "help-ok.cmd"
    executable.write_text(
        '@echo %PATH% | findstr /I /C:"lingtu-forbidden-path" >nul && exit /b 9\n'
        "@echo usage: staged-test 1>&2\n"
        "@exit /b 2\n",
        encoding="utf-8",
    )

    completed = _run_staged_loader_helper(executable, "usage: staged-test")

    assert completed.returncode == 0, completed.stdout + completed.stderr


def test_staged_loader_smoke_reports_windows_loader_failure(tmp_path: Path) -> None:
    executable = tmp_path / "loader-failure.cmd"
    executable.write_text("@exit /b -1073741515\n", encoding="utf-8")

    completed = _run_staged_loader_helper(executable, "usage: unreachable")

    assert completed.returncode != 0
    assert "Windows loader failed" in completed.stdout + completed.stderr


def test_windows_slam_build_preflight_is_read_only_without_vcpkg(tmp_path: Path) -> None:
    cargo_shim = tmp_path / "cargo-shim.cmd"
    cargo_shim.write_text("@echo off\r\nexit /b 0\r\n", encoding="utf-8")
    build_dir = tmp_path / "unused-build"

    completed = _run_script(
        "-BuildDir",
        str(build_dir),
        "-CargoExecutable",
        str(cargo_shim),
        "-PreflightOnly",
    )

    assert completed.returncode == 0, completed.stdout + completed.stderr
    assert "Preflight passed" in completed.stdout
    assert not build_dir.exists()


def test_windows_slam_build_preflight_requires_cargo(tmp_path: Path) -> None:
    completed = _run_script(
        "-BuildDir",
        str(tmp_path / "build"),
        "-CargoExecutable",
        str(tmp_path / "missing-cargo.exe"),
        "-PreflightOnly",
    )

    assert completed.returncode != 0
    assert "Cargo executable was not found" in (completed.stdout + completed.stderr)


def test_windows_slam_build_rejects_relative_build_dir(tmp_path: Path) -> None:
    cargo_shim = tmp_path / "cargo-shim.cmd"
    cargo_shim.write_text("@echo off\r\nexit /b 0\r\n", encoding="utf-8")

    completed = _run_script(
        "-BuildDir",
        "relative-build",
        "-CargoExecutable",
        str(cargo_shim),
        "-PreflightOnly",
    )

    assert completed.returncode != 0
    assert "must be an absolute path" in (completed.stdout + completed.stderr)


def test_windows_slam_build_uses_pure_cargo_and_preserves_stage_layout() -> None:
    script = SCRIPT.read_text(encoding="utf-8")

    for expected in (
        'src\\kernels\\slam\\slam_rt\\Cargo.toml',
        '"-p", "lingtu_slam_rt"',
        '"--bin", "slamd"',
        '"--bin", "slamctl"',
        'build\\slam-core-windows-x64',
        'slamd.exe',
        'slamctl.exe',
        'Assert-StagedExecutableLoads',
    ):
        assert expected in script

    for forbidden in ("CycloneDDS", "vcpkg", "PCLConfig", "Eigen3Config", "yaml-cpp"):
        assert forbidden not in script

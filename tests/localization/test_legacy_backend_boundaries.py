from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SLAM_RT = ROOT / "src" / "kernels" / "slam" / "slam_rt"


def test_removed_backend_has_no_native_build_surface() -> None:
    """A removed backend name must not regain a native build surface."""

    assert not (ROOT / "src" / "localization" / "slam").exists()
    cargo = (SLAM_RT / "Cargo.toml").read_text(encoding="utf-8")
    assert "pointlio" not in cargo.lower()
    rust_sources = [*(SLAM_RT / "src").rglob("*.rs")]
    assert [
        str(path.relative_to(ROOT))
        for path in rust_sources
        if "pointlio" in path.read_text(encoding="utf-8").lower()
    ] == []
    slamd_runtime = (SLAM_RT / "src" / "slamd_runtime.rs").read_text(encoding="utf-8")
    assert 'if backend == "ltlio"' in slamd_runtime
    assert "PointLio" not in slamd_runtime


def test_native_slam_has_no_python_binding_build_surface() -> None:
    """Native SLAM is a pure-Rust Zenoh process, not an in-process Python extension."""

    assert not (ROOT / "src" / "localization" / "slam").exists()
    cargo = (SLAM_RT / "Cargo.toml").read_text(encoding="utf-8")

    for obsolete in ("pyo3", "maturin", "nanobind", "pybind11", "cdylib"):
        assert obsolete not in cargo.lower()

    build_surfaces = (
        ROOT / "Makefile",
        ROOT / "docker" / "Dockerfile",
        ROOT / ".github" / "workflows" / "slam-aarch64-build.yml",
        ROOT / "scripts" / "build" / "build_slam_core.sh",
        ROOT / "scripts" / "build" / "build_slam_core_windows.ps1",
        ROOT / "scripts" / "deploy" / "thunder" / "run_slam_dds.sh",
    )
    assert [
        str(path.relative_to(ROOT))
        for path in build_surfaces
        if "LINGTU_SLAM_BUILD_PYTHON_BINDINGS"
        in path.read_text(encoding="utf-8")
    ] == []


def test_python_host_has_no_managed_slam_executor() -> None:
    assert not (ROOT / "src" / "localization" / "slam" / "module.py").exists()

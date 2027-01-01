from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PRESETS = ROOT / "src" / "nav" / "cpp" / "CMakePresets.json"


def test_nav_portable_presets_cover_supported_build_hosts() -> None:
    assert not (ROOT / "src" / "nav" / "cpp").exists()
    assert not PRESETS.exists()
    cargo = (ROOT / "Cargo.toml").read_text(encoding="utf-8")
    for member in (
        "src/kernels/nav/nav_core",
        "src/kernels/nav/mls_core",
        "src/kernels/nav/nav_rt",
        "src/kernels/nav/nav_client",
        "src/kernels/nav/inspection_core",
    ):
        assert member in cargo


def test_nav_portable_presets_keep_endpoint_out_of_baseline() -> None:
    cargo = (ROOT / "Cargo.toml").read_text(encoding="utf-8")
    assert "src/kernels/nav/nav_core_ffi" not in cargo
    assert not (ROOT / "src" / "kernels" / "nav" / "nav_core_ffi").exists()


def test_nav_portable_presets_have_matching_build_and_test_entries() -> None:
    sh_builder = (ROOT / "scripts" / "build" / "build_nav_endpoint.sh").read_text(encoding="utf-8")
    ps_builder = (ROOT / "scripts" / "build" / "build_nav_endpoint_windows.ps1").read_text(encoding="utf-8")
    assert "cargo build -p lingtu_nav_rt" in sh_builder
    assert "-p lingtu_traversability_rt -p lingtu_explore_rt -p lingtu_sim_adapters" in sh_builder
    assert "cargo test -p lingtu_nav_client -p lingtu_nav_rt -p lingtu_inspection_core_rs" in sh_builder
    assert "-p lingtu_traversability_rt -p lingtu_explore_rt -p lingtu_nav_sensors" in sh_builder
    assert "lingtu_nav_rt" in ps_builder
    assert "lingtu_inspection_core_rs" in ps_builder
    assert "lingtu_traversability_rt" in ps_builder
    assert "lingtu_explore_rt" in ps_builder
    assert "lingtu_sim_adapters" in ps_builder

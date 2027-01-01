from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
MAP_CORE_RS = ROOT / "src" / "kernels" / "maps" / "map_core"


def test_production_prune_has_no_research_backend() -> None:
    assert not (ROOT / "src" / "maps" / "prune" / "cpp").exists()
    cargo = (MAP_CORE_RS / "Cargo.toml").read_text(encoding="utf-8")
    prune_rs = (MAP_CORE_RS / "src" / "bin" / "prune.rs").read_text(encoding="utf-8")
    assert 'name = "prune"' in cargo
    assert 'path = "src/bin/prune.rs"' in cargo
    for license_file in ("NOTICE", "DUFOMap-BSD-3-Clause.txt", "UFOMap-BSD-3-Clause.txt"):
        assert (MAP_CORE_RS / "licenses" / license_file).is_file()
    combined = (cargo + "\n" + prune_rs).lower()
    for reference in ("erasor2", "lingtu_maps_ground", "incremental", "core/score.cpp", "core/flow.cpp"):
        assert reference not in combined


def test_prune_build_only_builds_production_cleaner() -> None:
    script = (ROOT / "scripts/build/build_prune.sh").read_text(encoding="utf-8")
    assert "src/kernels/maps/map_core/Cargo.toml" in script
    assert "--bin prune" in script
    assert "cargo build" in script
    assert "src/maps/prune/cpp" not in script
    assert "cmake -S" not in script and "cmake --build" not in script
    assert "ERASOR2" not in script


def test_save_pipeline_uses_prune() -> None:
    assert not (ROOT / "src/maps/cpp/build/pipeline.cpp").exists()
    save_coord = (ROOT / "src/kernels/maps/maps_rt/src/save_coord.rs").read_text(encoding="utf-8")
    assert "use lingtu_map_core_rs::dufo::{" in save_coord
    assert "clean_static_map" in save_coord and "CleanStaticOptions" in save_coord
    assert "opts.apply_to_map = true;" in save_coord
    assert "opts.overwrite = true;" in save_coord
    assert "clean_static_map(&opts)" in save_coord
    assert "erasor2_clean" not in save_coord


def test_operational_check_does_not_require_research_dependencies() -> None:
    check = (ROOT / "tools/maps/prune_check.sh").read_text(encoding="utf-8")
    assert "for cmd in cargo;" in check
    assert "build_default_prune" in check
    assert "prune_smoke" in check
    for reference in ("ERASOR2", "pkg_or_config", "opencv4", "pcl_common", "cmake"):
        assert reference not in check

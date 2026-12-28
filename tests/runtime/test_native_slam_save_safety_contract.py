from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
LTLIO_BACKEND = ROOT / "src" / "kernels" / "slam" / "slam_rt" / "src" / "ltlio_backend.rs"
ONLINE_LOOP = ROOT / "src" / "kernels" / "slam" / "slam_rt" / "src" / "online_loop.rs"
DRIVER_UNIT = ROOT / "scripts" / "deploy" / "thunder" / "lt-driver.service"


def test_ltlio_save_preserves_correction_and_raw_patch_evidence() -> None:
    assert not (ROOT / "src" / "localization" / "slam" / "cpp" / "ltlio.cpp").exists()
    backend = LTLIO_BACKEND.read_text(encoding="utf-8")
    loop = ONLINE_LOOP.read_text(encoding="utf-8")

    assert "fn prepare_save_inputs(" in backend
    assert "self.online_loop.snapshot_for_save()" in backend
    assert "fn execute_staged_save(" in backend
    assert "commit_staged_directory(&stage_dir, map_dir)" in backend
    assert "write_transformed_clouds_pcd(&map_pcd_path, &in_mem_clouds)" in loop
    assert 'map_dir.join("poses.txt")' in loop
    assert 'map_dir.join("poses.raw.txt")' in loop
    assert 'map_dir.join("trajectory.txt")' in loop
    assert 'map_dir.join("trajectory.raw.txt")' in loop
    assert 'map_dir.join("patch_bundle.manifest")' in loop
    assert "LINGTU_PATCH_BUNDLE_V1" in loop
    assert 'map_dir.join("scan_origin.txt")' in loop
    assert "map.raw.pcd" not in backend and "map.raw.pcd" not in loop
    assert "hba_refine" not in backend and "hba_refine" not in loop


def test_save_waits_for_the_first_loop_too() -> None:
    backend = LTLIO_BACKEND.read_text(encoding="utf-8")
    assert "fn start_save_map_async(" in backend
    assert '"map_snapshot_in_progress"' in backend
    assert "fn save_map_async_in_flight(" in backend
    assert "fn poll_save_map_async(" in backend


def test_native_driver_consumes_backend_configuration_from_product_session() -> None:
    unit = DRIVER_UNIT.read_text(encoding="utf-8")
    tokens = set(unit.replace("=", " ").split())

    # Exact token check forbids retired legacy brainstem units without matching doso-brainstem.service.
    assert "brainstem.service" not in tokens
    assert "robot-brainstem.service" not in tokens
    assert "EnvironmentFile=-/run/lingtu/session.env" in unit
    assert "brainstem.env" not in unit
    assert "run_status_file_watchdog.sh" in unit
    assert "WatchdogSec=" in unit

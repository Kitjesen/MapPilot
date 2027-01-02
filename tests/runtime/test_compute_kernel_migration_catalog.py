from __future__ import annotations

from pathlib import Path

from kernels.catalog import KERNEL_TARGETS, first_wave_targets, target_by_key

ROOT = Path(__file__).resolve().parents[2]


def test_first_wave_targets_cover_deployment_blockers():
    first_wave = {target.key for target in first_wave_targets()}

    assert first_wave == {"gateway_pointcloud_codec", "vision_core"}


def test_every_kernel_has_stable_boundary_and_target_path():
    keys = set()
    for target in KERNEL_TARGETS:
        assert target.key not in keys
        keys.add(target.key)
        assert target.boundary in {"c_abi", "process_abi"}
        assert target.target_path.startswith("src/kernels/")
        assert (ROOT / target.target_path).exists()
        assert target.current_paths
        for rel_path in target.current_paths:
            assert (ROOT / rel_path).exists(), f"missing catalog current_path: {rel_path}"
        assert target.responsibility


def test_rust_candidates_are_portable_dependency_reduction_targets():
    rust_targets = {target.key for target in KERNEL_TARGETS if target.lane == "rust_candidate"}

    assert rust_targets == {
        "camera_lidar_calibration_optimizer",
        "gateway_pointcloud_codec",
        "vision_core",
    }


def test_vision_core_target_tracks_all_consumers():
    vision = target_by_key("vision_core")

    assert vision.boundary == "c_abi"
    assert vision.lane == "rust_candidate"
    assert vision.status == "first_wave"
    assert vision.first_wave is True
    assert vision.target_path == "src/kernels/perception/vision_core"
    assert vision.current_paths == (
        "src/perception/tracking/projection.py",
        "src/perception/reconstruction/splat_io.py",
        "src/perception/reconstruction/structural_mesh.py",
        "src/perception/tracking/native_byte_tracker.py",
        "src/perception/detection/bpu_detector.py",
        "src/perception/detection/yolo_trt.py",
        "src/perception/detection/laplacian_filter.py",
        "src/perception/tracking/instance_tracker.py",
        "src/perception/tracking/scene_graph_builder.py",
        "src/decision/frontiers/scorer.py",
        "src/decision/goals/resolver.py",
    )
    for rel_path in vision.current_paths:
        assert (ROOT / rel_path).is_file()
    assert "lingtu_vision_core" in vision.notes
    assert "LINGTU_VISION_CORE_DISABLE=1" in vision.notes


def test_camera_lidar_migration_surface_has_a_kernel_target():
    calibration = target_by_key("camera_lidar_calibration_optimizer")

    assert calibration.boundary == "c_abi"
    assert calibration.lane == "rust_candidate"
    assert calibration.status == "contract_first"
    assert calibration.first_wave is False
    assert calibration.current_paths == (
        "tools/calibration/camera_lidar/direct_visual_lidar_calibration",
    )
    assert "Offline calibration path" in calibration.notes
    assert "require Rust success" in calibration.notes
    assert "calls the Rust optimizer ABI directly" in calibration.notes
    assert "Visual calibration" in calibration.notes
    assert "Pose3::Expmap" in calibration.notes
    assert "dynamic integrator header" in calibration.notes
    assert "Eigen poses" in calibration.notes
    assert "GTSAM-free" in calibration.notes
    assert "Rust-owned correspondence search" in calibration.notes


def test_camera_lidar_source_is_backed_by_kernel_catalog_target():
    catalog_paths = {
        path
        for target in KERNEL_TARGETS
        for path in target.current_paths
    }

    assert "tools/calibration/camera_lidar/direct_visual_lidar_calibration" in catalog_paths

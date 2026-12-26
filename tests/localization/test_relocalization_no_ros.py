from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SLAM_KERNELS_DIR = ROOT / "src" / "kernels" / "slam"


def test_pure_rust_slam_kernels_stay_ros_free():
    forbidden = (
        "ament_cmake",
        "ament_package",
        "rclcpp",
        "sensor_msgs",
        "nav_msgs",
        "tf2_ros",
        "std_srvs",
        "livox_ros_driver2",
        "pcl_conversions",
    )
    source_text = "\n".join(
        path.read_text(encoding="utf-8", errors="replace")
        for path in SLAM_KERNELS_DIR.rglob("*.rs")
        if path.is_file()
    )
    assert [token for token in forbidden if token in source_text] == []


def test_retired_cpp_slam_and_relocalization_trees_stay_removed():
    for path in (
        ROOT / "src" / "localization" / "slam",
        ROOT / "src" / "localization" / "ltlio",
        ROOT / "src" / "localization" / "relocalization",
        ROOT / "src" / "localization" / "online_mapping",
        ROOT / "src" / "localization" / "map_optimization",
        ROOT / "src" / "localization" / "native_localizer",
        ROOT / "src" / "kernels" / "slam" / "leg_odometry_core",
    ):
        assert not path.exists(), path


def test_native_slam_ci_tracks_and_uploads_pure_rust_targets():
    workflow = (ROOT / ".github" / "workflows" / "slam-aarch64-build.yml").read_text(
        encoding="utf-8"
    )
    release_workflow = (ROOT / ".github" / "workflows" / "release-navigation.yml").read_text(
        encoding="utf-8"
    )
    dockerfile = (ROOT / "docker" / "Dockerfile").read_text(encoding="utf-8")

    assert workflow.count("src/kernels/slam/**") == 2
    assert "build/slam_core/slamd" in workflow
    assert "build/slam_core/slamctl" in workflow
    assert "scripts/build/build_map_opt.sh" in workflow
    assert "build/map_optimization/lt_pgo" not in workflow
    assert "build/map_optimization/lt_loop_verify" not in workflow
    for text in (workflow, release_workflow, dockerfile):
        assert "libpcl-dev" not in text
        assert "prepare_gtsam.sh" not in text
    assert "messages_cyclone_runtime" not in workflow
    assert "messages_control" not in workflow

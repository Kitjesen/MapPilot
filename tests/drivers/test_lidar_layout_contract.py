from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_livox_vendor_dependencies_are_below_deps() -> None:
    real = ROOT / "src" / "drivers" / "real" / "lidar"
    ros2_adapter = ROOT / "src" / "drivers" / "adapters" / "ros2" / "lidar"

    assert not (real / "Livox-SDK2").exists()
    assert not (real / "livox_ros_driver2").exists()
    assert not (real / "deps" / "livox" / "Livox-SDK2").exists()
    assert not (real / "deps" / "livox" / "livox_ros_driver2").exists()
    assert not (real / "sdk2_stream").exists()
    assert not (real / "module.py").exists()
    assert not (ROOT / "src" / "drivers" / "sim" / "lidar").exists()
    assert not ros2_adapter.exists()


def test_livox_sdk2_build_points_to_deps() -> None:
    cargo = (ROOT / "src" / "kernels" / "drivers" / "livox_lidar" / "Cargo.toml").read_text(encoding="utf-8")
    builder = (ROOT / "scripts" / "build" / "build_livox_sdk2_stream.sh").read_text(encoding="utf-8")

    assert 'name = "lingtu_livox_lidar"' in cargo
    assert 'name = "livox_sdk2_stream"' in cargo
    assert "cargo build" in builder
    assert "-p lingtu_livox_lidar --bin livox_sdk2_stream" in builder


def test_livox_product_stream_is_cpp_and_ros_free() -> None:
    crate = ROOT / "src" / "kernels" / "drivers" / "livox_lidar"
    stream = (crate / "src" / "bin" / "livox_sdk2_stream.rs").read_text(encoding="utf-8-sig")
    dds_module = (crate / "src" / "dds.rs").read_text(encoding="utf-8")

    assert "fn main()" in stream
    assert "LivoxUdpDriver" in stream
    assert "LidarDdsModule" in stream
    assert "dds_create_participant" not in stream
    assert "dds_create_participant" not in dds_module
    assert "use lingtu_zenoh_bus::" in dds_module
    assert "TypedPublisher<msg::LivoxFrame>" in dds_module
    assert "rclcpp" not in stream
    assert "rclcpp" not in dds_module
    assert "ros2 run" not in stream
    assert "livox_ros_driver2_node" not in stream

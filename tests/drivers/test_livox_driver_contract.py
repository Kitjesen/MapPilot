from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2] / "src" / "drivers"
CRATE_ROOT = Path(__file__).resolve().parents[2] / "src" / "kernels" / "drivers" / "livox_lidar" / "src"


def test_custom_sdk2_tcp_endpoint_is_removed() -> None:
    assert not (ROOT / "real" / "lidar" / "deps" / "livox" / "Livox-SDK2").exists()
    assert not (ROOT / "real" / "lidar" / "sdk2_source.py").exists()
    assert not (ROOT / "real" / "lidar" / "wire.py").exists()


def test_lingtu_lidar_uses_native_typed_dds_contract() -> None:
    real_lidar = ROOT / "real" / "lidar"
    dds = (CRATE_ROOT / "dds.rs").read_text(encoding="utf-8-sig")

    assert not (real_lidar / "compat").exists()
    assert not (real_lidar / "_dds.py").exists()
    assert not (real_lidar / "source.py").exists()
    assert not (real_lidar / "native" / "dds_module.cpp").exists()
    assert not (real_lidar / "native" / "sdk.py").exists()
    assert "msg::LivoxFrame" in dds
    assert "livox_ros_driver2" not in dds


def test_sdk2_stream_enables_livox_imu_without_ros() -> None:
    stream = (CRATE_ROOT / "bin" / "livox_sdk2_stream.rs").read_text(encoding="utf-8-sig")
    driver = (CRATE_ROOT / "driver.rs").read_text(encoding="utf-8-sig")

    assert "rclcpp" not in stream
    assert "build_imu_enable_payload" in driver
    assert "ImuRateLimiter" in driver
    assert "--imu-publish-freq" in stream
    assert '"lidar_link".to_owned()' in stream


def test_sdk2_stream_has_bounded_timestamp_paced_replay() -> None:
    stream = (CRATE_ROOT / "bin" / "livox_sdk2_stream.rs").read_text(encoding="utf-8-sig")
    replay = (CRATE_ROOT / "replay.rs").read_text(encoding="utf-8-sig")
    wire = (CRATE_ROOT / "wire.rs").read_text(encoding="utf-8-sig")

    assert "--validate-records" in stream
    assert "--replay-rate" in stream
    assert "MAX_REPLAY_PAYLOAD_BYTES" in wire
    assert "MAX_REPLAY_PAYLOAD_BYTES" in replay
    assert "sleep_until_or_quit" in replay
    assert "stdin cloud payload truncated" in replay
    assert "validate_records" in stream
    assert "replay_rate" in replay


def test_livox_sdk2_supports_mid360s() -> None:
    # Mid-360S reports dev_type=35 (0x23) over SDK2 discovery and uses Mid-360 ports/4-line frames.
    protocol = (CRATE_ROOT / "protocol.rs").read_text(encoding="utf-8-sig")
    config = (CRATE_ROOT / "config.rs").read_text(encoding="utf-8-sig")
    driver = (CRATE_ROOT / "driver.rs").read_text(encoding="utf-8-sig")

    assert "DEV_TYPE_MID360S: u8 = 35" in protocol
    assert "DEV_TYPE_MID360 | DEV_TYPE_MID360S" in protocol
    assert "LINE_COUNT_MID360: u8 = 4" in protocol
    assert '"Mid360s"' in config
    assert "DEV_TYPE_MID360S" in config
    assert "is_mid360_family" in driver

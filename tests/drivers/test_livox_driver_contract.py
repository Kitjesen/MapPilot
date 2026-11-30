from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2] / "src" / "drivers"
SDK_ROOT = ROOT / "real" / "lidar" / "deps" / "livox" / "Livox-SDK2"


def test_custom_sdk2_tcp_endpoint_is_removed() -> None:
    assert not (SDK_ROOT / "lingtu_tcp").exists()
    assert not (ROOT / "real" / "lidar" / "sdk2_source.py").exists()
    assert not (ROOT / "real" / "lidar" / "wire.py").exists()


def test_lingtu_lidar_uses_native_typed_dds_contract() -> None:
    real_lidar = ROOT / "real" / "lidar"
    dds = (real_lidar / "native" / "dds_module.cpp").read_text(encoding="utf-8-sig")
    source = (real_lidar / "native" / "sdk.py").read_text(encoding="utf-8-sig")

    assert not (real_lidar / "compat").exists()
    assert not (real_lidar / "_dds.py").exists()
    assert not (real_lidar / "source.py").exists()
    assert "lingtu::msg::LivoxFrame" in dds
    assert "livox_ros_driver2" not in dds
    assert "sdk2_tcp" not in source
    assert "Sdk2TcpSource" not in source


def test_sdk2_stream_enables_livox_imu_without_ros() -> None:
    stream = (ROOT / "real" / "lidar" / "sdk2_stream" / "main.cpp").read_text(encoding="utf-8-sig")
    module = (ROOT / "real" / "lidar" / "native" / "module.hpp").read_text(encoding="utf-8-sig")

    assert "#include <rclcpp" not in stream
    assert "SetLivoxLidarImuDataCallback(imu_callback" in stream
    assert "EnableLivoxLidarImuData(handle" in stream
    assert "--imu-publish-freq" in stream
    assert "g_imu_min_interval_ns" in stream
    assert 'std::string lidar_frame{"lidar_link"}' in module


def test_sdk2_stream_has_bounded_timestamp_paced_replay() -> None:
    stream = (ROOT / "real" / "lidar" / "sdk2_stream" / "main.cpp").read_text(encoding="utf-8-sig")
    module = (ROOT / "real" / "lidar" / "native" / "module.hpp").read_text(encoding="utf-8-sig")

    assert "--validate-records" in stream
    assert "--replay-rate" in stream
    assert "kMaxReplayPayloadBytes" in stream
    assert "std::this_thread::sleep_until" in stream
    assert "stdin cloud payload truncated" in stream
    assert "validate_records" in module
    assert "replay_rate" in module


def test_livox_sdk2_supports_mid360s() -> None:
    # Mid-360S reports dev_type=35 (0x23) over SDK2 discovery and uses Mid-360 ports/4-line frames.
    sdk_def = (SDK_ROOT / "include" / "livox_lidar_def.h").read_text(encoding="utf-8-sig")
    parse_cfg = (SDK_ROOT / "sdk_core" / "parse_cfg_file.cpp").read_text(encoding="utf-8-sig")
    params_check = (SDK_ROOT / "sdk_core" / "params_check.cpp").read_text(encoding="utf-8-sig")
    dev_mgr = (SDK_ROOT / "sdk_core" / "device_manager.cpp").read_text(encoding="utf-8-sig")
    gen_cmd = (SDK_ROOT / "sdk_core" / "command_handler" / "general_command_handler.cpp").read_text(encoding="utf-8-sig")
    mid_cmd = (SDK_ROOT / "sdk_core" / "command_handler" / "mid360_command_handler.cpp").read_text(encoding="utf-8-sig")
    build_req = (SDK_ROOT / "sdk_core" / "command_handler" / "build_request.cpp").read_text(encoding="utf-8-sig")
    stream = (ROOT / "real" / "lidar" / "sdk2_stream" / "main.cpp").read_text(encoding="utf-8-sig")

    assert "kLivoxLidarTypeMid360s = 35" in sdk_def
    assert '"Mid360s"' in parse_cfg
    assert "kLivoxLidarTypeMid360s" in params_check
    assert "kLivoxLidarTypeMid360s" in dev_mgr
    assert "kLivoxLidarTypeMid360s" in gen_cmd
    assert "kLivoxLidarTypeMid360s" in mid_cmd
    assert "kLivoxLidarTypeMid360s" in build_req
    assert "kLivoxLidarTypeMid360s" in stream

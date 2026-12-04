from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CRATE = ROOT / "src" / "kernels" / "drivers" / "livox_lidar"


def test_python_lidar_shells_and_cpp_sdk2_stream_are_retired() -> None:
    for retired in (
        "src/drivers/real/lidar/module.py",
        "src/drivers/real/lidar/impl/livox/sdk2_stream_source.py",
        "src/drivers/real/lidar/native/sdk.py",
        "src/drivers/real/lidar/sdk2_stream",
        "src/drivers/real/lidar/deps",
        "src/drivers/real/lidar/native/dds_module.cpp",
        "src/drivers/sim/lidar",
    ):
        assert not (ROOT / retired).exists(), retired


def test_sdk2_stream_declares_optional_native_dds_publisher() -> None:
    cargo = (CRATE / "Cargo.toml").read_text(encoding="utf-8")
    main = (CRATE / "src" / "bin" / "livox_sdk2_stream.rs").read_text(encoding="utf-8")
    dds_module = (CRATE / "src" / "dds.rs").read_text(encoding="utf-8")
    driver = (CRATE / "src" / "driver.rs").read_text(encoding="utf-8")
    replay = (CRATE / "src" / "replay.rs").read_text(encoding="utf-8")
    build_script = (ROOT / "scripts" / "build" / "build_livox_sdk2_stream.sh").read_text(
        encoding="utf-8"
    )

    assert 'name = "lingtu_livox_lidar"' in cargo
    assert 'name = "livox_sdk2_stream"' in cargo
    assert "lingtu_zenoh_bus" in cargo
    assert "CycloneDDS" not in cargo
    assert "use lingtu_zenoh_bus::" in dds_module
    assert "TypedPublisher<msg::LivoxFrame>" in dds_module
    assert "TypedPublisher<msg::Imu>" in dds_module
    assert "topics::LIDAR_SCAN.wire_key" in dds_module
    assert "topics::RAW_LIDAR_PACKET.wire_key" in dds_module
    assert "QosProfile::SensorStream" in dds_module
    assert "ScanAccumulator" in driver
    assert "--publish-freq" in main
    assert "--stdin-records" in main
    assert "run_stdin_records" in main
    assert "run_stdin_records" in replay
    assert "--stdin-records requires --dds" in main
    assert "--dds" in main
    assert "cargo build" in build_script
    assert "-p lingtu_livox_lidar --bin livox_sdk2_stream" in build_script


def test_native_lidar_dds_write_diagnostics_are_explicit_and_opt_in() -> None:
    dds_module = (CRATE / "src" / "dds.rs").read_text(encoding="utf-8")

    assert "LINGTU_LIVOX_DDS_WRITE_DIAGNOSTICS" in dds_module
    assert '.map(|v| v == "1")' in dds_module
    assert '\\"profile\\":\\"RawLidarStream\\"' in dds_module
    assert '\\"transport\\":\\"zenoh\\"' in dds_module
    assert "Instant::now()" in dds_module
    assert "writer.matched_subscribers()" in dds_module
    assert "(point_count as u64) * 24" in dds_module
    assert "zenoh_publish(livox)" in dds_module

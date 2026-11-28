from __future__ import annotations

from pathlib import Path

from lingtu.real.service_catalog import service_spec

GNSS_CRATE_ROOT = Path("src/kernels/drivers/gnss")
GNSS_LEGACY_ROOT = Path("src/drivers/real/gnss")


def _read(path: str) -> str:
    return Path(path).read_text(encoding="utf-8")


def test_gnss_real_tree_uses_native_impl_deps_layout() -> None:
    assert (GNSS_CRATE_ROOT / "Cargo.toml").is_file()
    assert (GNSS_CRATE_ROOT / "src" / "lib.rs").is_file()
    assert (GNSS_CRATE_ROOT / "src" / "main.rs").is_file()
    assert (GNSS_CRATE_ROOT / "src" / "nmea.rs").is_file()
    assert (GNSS_CRATE_ROOT / "src" / "serial.rs").is_file()
    assert (GNSS_CRATE_ROOT / "src" / "state.rs").is_file()
    assert (GNSS_CRATE_ROOT / "src" / "config.rs").is_file()
    assert (GNSS_CRATE_ROOT / "src" / "bus.rs").is_file()
    assert not (GNSS_LEGACY_ROOT / "CMakeLists.txt").exists()
    assert not (GNSS_LEGACY_ROOT / "native").exists()
    assert not (GNSS_LEGACY_ROOT / "impl").exists()
    assert not (GNSS_LEGACY_ROOT / "deps").exists()
    assert not Path("src/drivers/adapters/ros2/gnss").exists()


def test_gnss_native_cpp_path_is_ros_free() -> None:
    blocked = (
        "rclcpp",
        "sensor_msgs",
        "nav_msgs",
        "geometry_msgs",
        "ament_",
        "package.xml",
        "ros2_node",
        "ros::",
        "cyclonedds",
        "libddsc",
    )
    checked = [
        GNSS_CRATE_ROOT / "Cargo.toml",
        GNSS_CRATE_ROOT / "src" / "lib.rs",
        GNSS_CRATE_ROOT / "src" / "main.rs",
        GNSS_CRATE_ROOT / "src" / "nmea.rs",
        GNSS_CRATE_ROOT / "src" / "serial.rs",
        GNSS_CRATE_ROOT / "src" / "state.rs",
        GNSS_CRATE_ROOT / "src" / "config.rs",
        GNSS_CRATE_ROOT / "src" / "bus.rs",
    ]

    offenders: list[str] = []
    for path in checked:
        text = path.read_text(encoding="utf-8")
        for token in blocked:
            if token in text:
                offenders.append(f"{path}:{token}")

    assert offenders == []


def test_gnss_native_dds_entrypoint_is_product_service() -> None:
    manifest = _read("src/kernels/drivers/gnss/Cargo.toml")
    entry = _read("src/kernels/drivers/gnss/src/main.rs")
    bus = _read("src/kernels/drivers/gnss/src/bus.rs")
    build = _read("scripts/build/build_gnss_dds.sh")
    run = _read("scripts/deploy/thunder/run_gnss_dds.sh")
    service = _read("scripts/deploy/thunder/lt-gnss.service")
    installer = _read("scripts/deploy/thunder/install_catalog_service.sh")
    catalog_entry = service_spec("gnss")

    assert 'name = "lingtu_gnss_dds"' in manifest
    assert 'lingtu_zenoh_bus = { path = "../../transport/zenoh_bus" }' in manifest
    assert "GnssBus" in entry
    assert "SerialReader" in entry
    assert "NmeaParser" in entry
    assert "lingtu_zenoh_bus" in bus
    assert "GnssFix" in bus
    assert "GnssStatus" in bus
    assert "Odometry" in bus
    assert "src/kernels/drivers/gnss/Cargo.toml" in build
    assert "cargo build" in build
    assert "cmake " not in build
    assert "build/gnss_dds" in build
    assert "lingtu_gnss_dds" in build
    assert "LINGTU_GNSS_DDS_BIN" in run
    assert "LINGTU_GNSS_DEVICE" in service
    assert "LINGTU_GNSS_PUBLISH_ODOM=0" in service
    assert catalog_entry is not None
    assert catalog_entry.start_units == ("lt-gnss.service",)
    assert catalog_entry.retired_units == ("lingtu-gnss-dds.service",)
    assert 'catalog install-unit "${SERVICE}"' in installer
    assert 'catalog retired-units "${SERVICE}"' in installer


def test_native_service_is_the_only_gnss_runtime_implementation() -> None:
    retired_python_paths = (
        "src/localization/gnss_module.py",
        "src/localization/gnss_bridge.py",
        "src/localization/gnss_serial_driver.py",
        "src/localization/ntrip_client_module.py",
    )

    assert [path for path in retired_python_paths if Path(path).exists()] == []

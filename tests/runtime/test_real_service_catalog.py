from __future__ import annotations


def test_catalog_units_follow_the_real_environment(monkeypatch):
    import importlib
    from pathlib import Path

    from lingtu.real import service_catalog
    from runtime import yaml_helpers

    path = Path(__file__).resolve().parents[2] / "config/system/envs/real.yaml"
    environment = yaml_helpers.load_yaml(path)
    environment["processes"]["nav"]["target"] = "custom-nav.service"
    environment["processes"]["host"]["target"] = "custom-host.service"

    def load_environment(requested):
        assert requested == path
        return environment

    try:
        with monkeypatch.context() as patch:
            patch.setattr(yaml_helpers, "load_yaml", load_environment)
            importlib.reload(service_catalog)
            assert service_catalog.service_install_unit("nav") == "custom-nav.service"
            assert service_catalog.service_spec("nav").start_units == ("custom-nav.service",)
            assert service_catalog.service_install_unit("host") == "custom-host.service"
            assert service_catalog.service_spec("gateway").start_units == ("custom-host.service",)
            assert service_catalog.service_install_unit("lingtu") == "custom-host.service"
    finally:
        importlib.reload(service_catalog)


def test_real_catalog_exposes_only_the_native_slam_runtime():
    from lingtu.real.service_catalog import (
        service_groups,
        service_metadata,
        slam_status_services,
    )

    retired_slam_services = {
        "slam_pgo",
        "localizer",
        "legacy_slam",
        "legacy_localizer",
        "genz_icp",
        "hba",
    }
    assert retired_slam_services.isdisjoint(service_metadata())
    assert retired_slam_services.isdisjoint(slam_status_services())

    groups = service_groups()
    assert groups["native_dds"] == [
        "lidar",
        "slam",
        "maps",
        "traversability",
        "nav",
        "driver",
        "explore",
    ]
    assert groups["host"] == ["gateway", "lingtu"]
    assert groups["hardware"] == ["camera", "video", "surface", "gnss", "brainstem"]
    assert "nav_dds" not in groups["native_dds"]

    metadata = service_metadata()
    assert metadata["nav"]["role"] == "navigation_runtime"
    assert metadata["nav"]["product_default"] is True
    assert metadata["nav"]["experimental"] is False
    for retired_field in ("install_enable_default", "ros2_compat", "catalog_alias"):
        assert retired_field not in metadata["nav"]
    assert "nav_dds" not in metadata
    assert "host" not in metadata
    assert "legacy_lidar" not in metadata
    assert metadata["driver"]["role"] == "motion_output"
    assert metadata["driver"]["product_default"] is True
    assert metadata["driver"]["checks"] == [
        "systemd",
        "native_binary",
        "status_file",
    ]
    assert metadata["driver"]["status_max_age_s"] == 3.0
    assert metadata["camera"]["optional"] is True
    assert metadata["surface"]["optional"] is True
    assert metadata["surface"]["role"] == "surface_semantics"
    assert metadata["gnss"]["optional"] is True
    assert metadata["gnss"]["role"] == "sensor_input"
    assert metadata["brainstem"]["role"] == "hardware_bridge"
    assert retired_slam_services.isdisjoint(metadata)


def test_optional_super_lio_integration_is_not_in_the_active_service_catalog():
    from lingtu.real.service_catalog import (
        service_groups,
        service_metadata,
        service_spec,
        slam_status_services,
    )

    integration_names = {"super_lio", "super_lio_relocation"}
    metadata = service_metadata()

    assert integration_names.isdisjoint(metadata)
    assert "experimental" not in service_groups()
    assert integration_names.isdisjoint(slam_status_services())
    for name in metadata:
        spec = service_spec(name)
        assert spec is not None
        assert all("super_lio" not in unit and "super-lio" not in unit for unit in spec.units)


def test_real_catalog_declares_product_readiness_contracts():
    import pytest

    from lingtu.real.service_catalog import service_metadata, service_spec
    from message.topics import TOPICS

    metadata = service_metadata()

    assert metadata["nav"]["retired_units"] == [
        "lingtu-nav-dds.service",
        "nav-dds.service",
        "nav.service",
    ]
    assert metadata["driver"]["retired_units"] == ["lingtu-driver.service"]
    assert metadata["camera"]["checks"] == ["systemd", "native_binary", "dds", "status_file"]
    assert metadata["camera"]["topics"] == [TOPICS.camera_info]
    assert metadata["camera"]["dds_topics"] == ["rt/camera/info"]
    assert metadata["camera"]["shm_topics"] == [
        TOPICS.camera_color,
        TOPICS.camera_depth,
        TOPICS.camera_info,
    ]
    assert metadata["camera"]["shm_channels"] == []
    assert metadata["camera"]["files"] == ["/dev/shm/lingtu/camera_status.json"]
    assert metadata["camera"]["binaries"] == [
        {
            "name": "camera_dds",
            "env": "LINGTU_CAMERA_DDS_BIN",
            "path": "/opt/lingtu/current/bin/lingtu_camera_dds",
        },
        {
            "name": "orbbec_capture",
            "env": "LINGTU_ORBBEC_CAPTURE_BIN",
            "path": "/opt/lingtu/current/bin/orbbec_capture",
        },
    ]

    realsense_camera = service_spec("camera", camera_driver="realsense_native")
    assert realsense_camera is not None
    assert realsense_camera.binaries[1][0] == "realsense_capture"
    with pytest.raises(ValueError, match="unsupported camera driver"):
        service_spec("camera", camera_driver="unknown_driver")

    assert metadata["lidar"]["checks"] == ["systemd", "native_binary", "dds"]
    assert metadata["lidar"]["topics"] == [TOPICS.lidar_scan, TOPICS.imu]
    assert metadata["lidar"]["dds_topics"] == ["rt/lidar/raw_frame", "rt/imu/raw"]
    assert metadata["lidar"]["binaries"] == [
        {
            "name": "livox_dds",
            "env": "LINGTU_LIVOX_BIN",
            "path": "/opt/lingtu/current/bin/livox_sdk2_stream",
        }
    ]

    assert metadata["slam"]["checks"] == ["systemd", "native_binary", "dds", "status_file"]
    assert metadata["slam"]["files"] == ["/tmp/lingtu_slam_status.json"]
    assert metadata["slam"]["binaries"] == [
        {
            "name": "slam_dds",
            "env": "LINGTU_SLAM_BIN",
            "path": "/opt/lingtu/current/bin/slamd",
        }
    ]

    assert metadata["maps"]["checks"] == [
        "systemd",
        "native_binary",
        "dds",
        "status_file",
    ]
    assert metadata["maps"]["topics"] == [
        TOPICS.maps_state,
        TOPICS.maps_live_cloud,
        TOPICS.maps_voxel_cloud,
        TOPICS.maps_local_collision,
        TOPICS.maps_accumulated_cloud,
        TOPICS.maps_occupancy,
        TOPICS.maps_elevation,
        TOPICS.maps_esdf,
        TOPICS.maps_scene,
    ]
    assert metadata["maps"]["dds_topics"] == [
        "rt/maps/state",
        "rt/maps/live_cloud",
        "rt/maps/voxel_cloud",
        "rt/maps/local_collision",
        "rt/maps/accumulated_cloud",
        "rt/maps/occupancy",
        "rt/maps/elevation",
        "rt/maps/esdf",
        "rt/maps/scene",
    ]
    assert metadata["maps"]["files"] == ["/dev/shm/lingtu/mapd_status.json"]
    assert metadata["maps"]["binaries"] == [
        {
            "name": "mapd",
            "env": "LINGTU_MAPD_BIN",
            "path": "/opt/lingtu/current/bin/mapd",
        }
    ]

    assert metadata["traversability"]["checks"] == [
        "systemd",
        "native_binary",
        "dds",
        "status_file",
    ]
    assert metadata["traversability"]["topics"] == [TOPICS.traversability]
    assert metadata["traversability"]["dds_topics"] == ["rt/nav/traversability"]
    assert metadata["traversability"]["binaries"] == [
        {
            "name": "traversability_dds",
            "env": "LINGTU_TRAVERSABILITY_DDS_BIN",
            "path": "/opt/lingtu/current/bin/lingtu_traversability_dds",
        }
    ]

    assert metadata["nav"]["checks"] == ["systemd", "native_binary", "status_file"]
    assert metadata["nav"]["topics"] == []
    assert metadata["nav"]["dds_topics"] == []
    assert metadata["nav"]["files"] == ["/dev/shm/lingtu/nav_endpoint_status.json"]
    assert metadata["nav"]["binaries"] == [
        {
            "name": "nav_dds",
            "env": "LINGTU_NAV_DDS_BIN",
            "path": "/opt/lingtu/current/bin/navd",
        }
    ]
    assert metadata["explore"]["checks"] == [
        "systemd",
        "native_binary",
        "dds",
        "status_file",
    ]
    assert metadata["explore"]["topics"] == [
        TOPICS.odometry,
        TOPICS.exploration_snapshot,
        TOPICS.exploration_command,
        TOPICS.exploration_ack,
        TOPICS.nav_command_request,
        TOPICS.nav_command_ack,
        TOPICS.nav_goal_status,
        TOPICS.exploration_segment_request,
        TOPICS.exploration_segment_ack,
        TOPICS.exploration_segment_status,
    ]
    assert metadata["explore"]["dds_topics"] == [
        "rt/slam/odometry",
        "rt/nav/exploration_snapshot",
    ]
    assert metadata["gateway"]["checks"] == ["systemd", "http"]


def test_install_services_and_runtime_order():
    from lingtu.real.service_catalog import (
        install_services,
        runtime_dds_topics,
        runtime_native_binaries,
        runtime_services,
        runtime_status_files,
        service_install_unit,
        service_metadata,
    )

    assert install_services("field-cpp") == (
        "lidar",
        "camera",
        "video",
        "surface",
        "slam",
        "maps",
        "traversability",
        "nav",
        "driver",
        "explore",
        "lingtu",
    )
    assert runtime_services() == (
        "lidar",
        "camera",
        "video",
        "surface",
        "slam",
        "maps",
        "traversability",
        "nav",
        "driver",
        "explore",
        "lingtu",
    )
    assert tuple(service_install_unit(name) for name in runtime_services()) == (
        "lt-lidar.service",
        "lt-camera.service",
        "lt-video.service",
        "lt-surface.service",
        "lt-slam.service",
        "lt-maps.service",
        "lt-terrain.service",
        "lt-nav.service",
        "lt-driver.service",
        "lt-explore.service",
        "lt-host.service",
    )
    assert runtime_status_files() == {
        "camera": "/dev/shm/lingtu/camera_status.json",
        "video": "/dev/shm/lingtu/video_status.json",
        "surface": "/dev/shm/lingtu/surface_status.json",
        "slam": "/tmp/lingtu_slam_status.json",
        "maps": "/dev/shm/lingtu/mapd_status.json",
        "traversability": "/dev/shm/lingtu/traversability_status.json",
        "nav": "/dev/shm/lingtu/nav_endpoint_status.json",
        "driver": "/dev/shm/lingtu/driver_status.json",
        "explore": "/dev/shm/lingtu/explore_status.json",
    }
    assert runtime_native_binaries() == {
        "livox_dds": {
            "service": "lidar",
            "env": "LINGTU_LIVOX_BIN",
            "path": "/opt/lingtu/current/bin/livox_sdk2_stream",
        },
        "camera_dds": {
            "service": "camera",
            "env": "LINGTU_CAMERA_DDS_BIN",
            "path": "/opt/lingtu/current/bin/lingtu_camera_dds",
        },
        "orbbec_capture": {
            "service": "camera",
            "env": "LINGTU_ORBBEC_CAPTURE_BIN",
            "path": "/opt/lingtu/current/bin/orbbec_capture",
        },
        "camera_webrtc": {
            "service": "video",
            "env": "LINGTU_VIDEO_BIN",
            "path": "/opt/lingtu/current/bin/lingtu_camera_webrtc",
        },
        "surfaced": {
            "service": "surface",
            "env": "LINGTU_SURFACE_BIN",
            "path": "/opt/lingtu/current/bin/surfaced",
        },
        "slam_dds": {
            "service": "slam",
            "env": "LINGTU_SLAM_BIN",
            "path": "/opt/lingtu/current/bin/slamd",
        },
        "mapd": {
            "service": "maps",
            "env": "LINGTU_MAPD_BIN",
            "path": "/opt/lingtu/current/bin/mapd",
        },
        "traversability_dds": {
            "service": "traversability",
            "env": "LINGTU_TRAVERSABILITY_DDS_BIN",
            "path": "/opt/lingtu/current/bin/lingtu_traversability_dds",
        },
        "nav_dds": {
            "service": "nav",
            "env": "LINGTU_NAV_DDS_BIN",
            "path": "/opt/lingtu/current/bin/navd",
        },
        "driver": {
            "service": "driver",
            "env": "LINGTU_DRIVER_BIN",
            "path": "/opt/lingtu/current/bin/lingtu_driver",
        },
        "explore_dds": {
            "service": "explore",
            "env": "LINGTU_EXPLORE_DDS_BIN",
            "path": "/opt/lingtu/current/bin/lingtu_explore_dds",
        },
    }
    assert runtime_dds_topics()["lidar"]["dds_topics"] == (
        "rt/lidar/raw_frame",
        "rt/imu/raw",
    )
    assert runtime_dds_topics()["camera"]["dds_topics"] == ("rt/camera/info",)
    camera = service_metadata()["camera"]
    assert camera["shm_topics"] == [
        "/camera/color/image_raw",
        "/camera/depth/image_raw",
        "/camera/color/camera_info",
    ]
    assert camera["shm_channels"] == []
    assert runtime_dds_topics()["slam"]["dds_topics"] == (
        "rt/slam/odometry",
        "rt/slam/map_cloud",
        "rt/slam/localization_health",
    )
    assert runtime_dds_topics()["maps"]["dds_topics"] == (
        "rt/maps/state",
        "rt/maps/live_cloud",
        "rt/maps/voxel_cloud",
        "rt/maps/local_collision",
        "rt/maps/accumulated_cloud",
        "rt/maps/occupancy",
        "rt/maps/elevation",
        "rt/maps/esdf",
        "rt/maps/scene",
    )
    assert runtime_dds_topics()["traversability"]["dds_topics"] == (
        "rt/nav/traversability",
    )
    assert "nav" not in runtime_dds_topics()
    assert runtime_dds_topics()["driver"]["dds_topics"] == (
        "rt/nav/cmd_vel",
        "rt/driver/control_state",
    )

    for retired_mode in (
        "dds",
        "dds-endpoint",
        "endpoint-only",
        "endpoint",
        "lidar-dds",
        "camera-dds",
        "nav-dds",
        "thunder-nav",
        "brainstem",
        "unknown",
    ):
        assert install_services(retired_mode) == ()
        assert service_install_unit(retired_mode) == ""

    assert install_services("lidar") == ("lidar",)
    assert install_services("driver") == ("driver",)
    assert install_services("camera") == ("camera",)
    assert install_services("video") == ("video",)
    assert install_services("gnss") == ("gnss",)
    assert install_services("slam") == ("slam",)
    assert install_services("maps") == ("maps",)
    assert install_services("traversability") == ("traversability",)
    assert install_services("nav") == ("nav",)
    assert install_services("explore") == ("explore",)
    assert install_services("lingtu") == ("lingtu",)
    assert install_services("host") == ("lingtu",)

    assert service_install_unit("lidar") == "lt-lidar.service"
    assert service_install_unit("camera") == "lt-camera.service"
    assert service_install_unit("video") == "lt-video.service"
    assert service_install_unit("gnss") == "lt-gnss.service"
    assert service_install_unit("slam") == "lt-slam.service"
    assert service_install_unit("maps") == "lt-maps.service"
    assert service_install_unit("traversability") == "lt-terrain.service"
    assert service_install_unit("nav") == "lt-nav.service"
    assert service_install_unit("driver") == "lt-driver.service"
    assert service_install_unit("explore") == "lt-explore.service"
    assert service_install_unit("lingtu") == "lt-host.service"
    assert service_install_unit("host") == "lt-host.service"
    assert service_install_unit("unknown") == ""


def test_real_catalog_cli_exports_installer_commands(capsys):
    from lingtu.real.service_catalog import _main

    assert _main(["service_catalog", "install-services", "field-cpp"]) == 0
    assert capsys.readouterr().out.splitlines() == [
        "lidar",
        "camera",
        "video",
        "surface",
        "slam",
        "maps",
        "traversability",
        "nav",
        "driver",
        "explore",
        "lingtu",
    ]

    assert _main(["service_catalog", "install-services", "camera"]) == 0
    assert capsys.readouterr().out.splitlines() == ["camera"]

    assert _main(["service_catalog", "install-services", "host"]) == 0
    assert capsys.readouterr().out.splitlines() == ["lingtu"]

    assert _main(["service_catalog", "install-services", "unknown"]) == 2
    assert capsys.readouterr().out == ""

    assert _main(["service_catalog", "install-modes"]) == 0
    install_modes = capsys.readouterr().out.splitlines()
    for mode in (
        "camera",
        "driver",
        "explore",
        "field-cpp",
        "gnss",
        "host",
        "lidar",
        "lingtu",
        "maps",
        "nav",
        "slam",
        "surface",
        "traversability",
        "video",
    ):
        assert mode in install_modes
    assert "brainstem" not in install_modes
    assert "lidar-dds" not in install_modes

    assert _main(["service_catalog", "install-unit", "nav"]) == 0
    assert capsys.readouterr().out.splitlines() == ["lt-nav.service"]

    assert _main(["service_catalog", "install-unit", "unknown"]) == 2
    assert capsys.readouterr().out == ""

    assert _main(["service_catalog", "retired-units", "nav"]) == 0
    assert capsys.readouterr().out.splitlines() == [
        "lingtu-nav-dds.service",
        "nav-dds.service",
        "nav.service",
    ]

    assert _main(["service_catalog", "retired-units", "unknown"]) == 2
    assert _main(["service_catalog", "unknown-command"]) == 2

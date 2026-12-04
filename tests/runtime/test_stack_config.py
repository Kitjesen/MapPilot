from __future__ import annotations

from lingtu.assembly.host.stacks.settings import (
    driver_stack_config,
    perception_stack_config,
)


def test_driver_stack_config_adds_map_odom_for_in_process_drivers() -> None:
    config = driver_stack_config(
        {},
        slam_profile="none",
        driver_module="StubDogModule",
        enable_semantic=False,
    )

    assert config["odom_frame_id"] == "map"


def test_driver_stack_config_aligns_mujoco_no_slam_cloud_frame() -> None:
    config = driver_stack_config(
        {},
        slam_profile="none",
        driver_module="MujocoDriverModule",
        enable_semantic=False,
    )

    assert config["odom_frame_id"] == "map"
    assert config["map_cloud_frame_id"] == "map"


def test_driver_stack_config_disables_mujoco_legacy_sensors_by_default() -> None:
    config = driver_stack_config(
        {},
        slam_profile="none",
        driver_module="MujocoDriverModule",
        enable_semantic=False,
    )

    assert config["publish_lidar"] is False


def test_driver_stack_config_enables_mujoco_camera_for_semantic_mode() -> None:
    config = driver_stack_config(
        {},
        slam_profile="none",
        driver_module="MujocoDriverModule",
        enable_semantic=True,
    )

    assert config["enable_camera"] is True
    assert config["publish_camera"] is False


def test_driver_stack_config_can_keep_legacy_mujoco_driver_camera() -> None:
    config = driver_stack_config(
        {"use_driver_camera": True},
        slam_profile="none",
        driver_module="MujocoDriverModule",
        enable_semantic=True,
    )

    assert config["publish_camera"] is True


def test_driver_stack_config_disables_mujoco_driver_lidar_when_role_exists() -> None:
    config = driver_stack_config(
        {"enable_lidar": True},
        slam_profile="none",
        driver_module="MujocoDriverModule",
        enable_semantic=False,
    )

    assert config["publish_lidar"] is False


def test_driver_stack_config_disables_mujoco_driver_lidar_for_managed_slam() -> None:
    config = driver_stack_config(
        {},
        slam_profile="native_dds",
        driver_module="MujocoDriverModule",
        enable_semantic=False,
    )

    assert config["publish_lidar"] is False


def test_driver_stack_config_can_keep_legacy_mujoco_driver_lidar() -> None:
    config = driver_stack_config(
        {"enable_lidar": True, "use_driver_lidar": True},
        slam_profile="none",
        driver_module="MujocoDriverModule",
        enable_semantic=False,
    )

    assert config["publish_lidar"] is True


def test_perception_stack_config_records_driver_module() -> None:
    config = perception_stack_config({"detector_debug": True}, driver_module="ThunderDriver")

    assert config["detector_debug"] is True
    assert config["_driver_cls_name"] == "ThunderDriver"


def test_perception_stack_config_uses_independent_mujoco_camera_role() -> None:
    config = perception_stack_config({}, driver_module="MujocoDriverModule")

    assert config["_driver_cls_name"] == "MujocoDriverModule"
    assert config["enable_camera"] is True
    assert config["camera_backend"] == "sim"
    assert config["use_driver_camera"] is False


def test_perception_stack_config_keeps_external_driver_config_minimal() -> None:
    config = perception_stack_config({}, driver_module="ExternalDriverModule")

    assert config == {"_driver_cls_name": "ExternalDriverModule"}

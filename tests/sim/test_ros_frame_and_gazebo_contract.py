"""Static runtime frame and topic contracts; no ROS runtime required."""

from __future__ import annotations

from pathlib import Path

import pytest

pytestmark = [pytest.mark.sim]


from diagnostics.runtime_contract import (
    ALGORITHM_INTERFACES,
    ARTIFACT_FORMATS,
    CORE_ALGORITHM_ENTRY_TOPICS,
    CORE_REQUIRED_TOPICS,
    DATA_SOURCE_CONTRACTS,
    FIELD_DATA_SOURCE,
    REAL_RUNTIME_CONTRACT,
    RUNTIME_DATA_FLOW,
    RUNTIME_DATA_FLOW_STAGE_ALGORITHM_INTERFACES,
    product_data_source,
    resolved_runtime_data_flow,
    runtime_contract_manifest,
    runtime_data_flow_topics,
    topic_formats,
)
from message.topics import TOPICS
from runtime.adapters.topics import ADAPTER_TOPIC_ALIASES, adapter_remappings
from runtime.tf.frames import (
    FRAMES,
    REAL_RUNTIME_REQUIRED_TOPIC_FRAME_IDS,
    REAL_RUNTIME_TOPIC_ALLOWED_FRAME_IDS,
    TOPIC_ALLOWED_FRAME_IDS,
    expand_frame_id_aliases,
    frame_id_aliases,
    topic_default_frame_id,
    transform_xyz,
)
from runtime.tf.mounts import lidar_extrinsic

REPO_ROOT = Path(__file__).resolve().parents[2]


def _read(path: str) -> str:
    return (REPO_ROOT / path).read_text(encoding="utf-8", errors="ignore")


def test_architecture_documents_the_frame_boundary_without_copying_the_catalog():
    architecture = " ".join(_read("docs/architecture.md").split())
    runtime = " ".join(_read("docs/runtime.md").split())

    assert "Saved maps and global paths use the `map` frame" in architecture
    assert "`base_link == body` is a compatibility alias" in architecture
    assert "ROS TF is not the Product data plane" in architecture
    assert "Saved-map navigation requires a valid `map -> odom` relationship" in runtime
    assert "Local sensor and control payloads use the declared" in runtime


def test_docs_delegate_topic_and_frame_values_to_machine_sources():
    architecture = " ".join(_read("docs/architecture.md").split())
    runtime = " ".join(_read("docs/runtime.md").split())

    assert "src/runtime/tf/frames.py" in architecture
    assert "owning IDL/schema and runtime graph" in architecture
    assert "Do not duplicate them in business logic" in architecture
    assert "message.topics.TOPICS" in runtime
    assert "`src/message/idl/` and `src/message/topics/`" in runtime


def test_simulation_contract_documents_switch_dataflow_and_frame_boundary():
    doc = " ".join(_read("docs/simulation.md").split())

    assert "lingtu.control switch" in doc
    assert "synthetic IMU and LiDAR" in doc
    assert "`env=sim`" in doc
    assert "ProductControl" in doc
    assert "`control_plan`" in doc
    assert "native LTLIO" in doc
    assert "Truth odometry remains evaluation evidence" in doc
    assert "does not prove" in doc


def test_runtime_interface_is_single_source_for_frames_topics_formats_and_algorithms():
    from runtime.config import load_config

    assert (
        runtime_data_flow_topics.__doc__ == "Return unique canonical runtime stream tokens in one resolved data-flow."
    )
    assert FRAMES.body_alias_note == "base_link == body"
    assert FRAMES.axis_convention == "x_forward_y_left_z_up"
    assert FRAMES.lidar_frame == "lidar_link"
    assert FRAMES.real_lidar == "livox_frame"
    assert TOPICS.lidar_scan == "/lidar/raw_frame"
    assert TOPICS.imu == "/imu/raw"
    assert TOPICS.registered_cloud == "/slam/registered_cloud"
    assert TOPICS.map_cloud == "/slam/map_cloud"
    assert topic_formats(TOPICS.registered_cloud) == ("lingtu.dds.PointCloud2",)
    assert topic_formats(TOPICS.map_cloud) == ("lingtu.dds.PointCloud2",)
    assert TOPIC_ALLOWED_FRAME_IDS[TOPICS.registered_cloud] == (FRAMES.body,)
    assert TOPIC_ALLOWED_FRAME_IDS[TOPICS.odometry] == (FRAMES.odom, FRAMES.map)
    assert TOPIC_ALLOWED_FRAME_IDS[TOPICS.map_cloud] == (FRAMES.map, FRAMES.odom)
    assert frame_id_aliases(FRAMES.body) == (FRAMES.body, FRAMES.model_base)
    assert frame_id_aliases(FRAMES.lidar) == (FRAMES.lidar, FRAMES.real_lidar)
    assert expand_frame_id_aliases((FRAMES.body, FRAMES.map)) == (
        FRAMES.body,
        FRAMES.model_base,
        FRAMES.map,
    )
    assert REAL_RUNTIME_TOPIC_ALLOWED_FRAME_IDS[TOPICS.odometry] == (
        FRAMES.odom,
        FRAMES.map,
    )
    assert REAL_RUNTIME_TOPIC_ALLOWED_FRAME_IDS[TOPICS.map_cloud] == (FRAMES.map,)
    assert REAL_RUNTIME_TOPIC_ALLOWED_FRAME_IDS[TOPICS.global_path] == (FRAMES.map,)
    assert topic_formats(TOPICS.lidar_scan) == ("lingtu.dds.LivoxFrame",)
    assert topic_formats(TOPICS.cmd_vel) == ("lingtu.dds.FinalVelocityCommand",)
    assert TOPICS.lidar_scan in ALGORITHM_INTERFACES["ltlio_mapping"].inputs
    assert TOPICS.lidar_scan in ALGORITHM_INTERFACES["ltlio_raw_validation"].inputs
    assert TOPICS.lidar_scan in DATA_SOURCE_CONTRACTS["field"].normalized_outputs
    assert TOPICS.exploration_way_point in ALGORITHM_INTERFACES["exploration_strategy"].outputs
    assert DATA_SOURCE_CONTRACTS["field"].lidar_extrinsic_profile is None
    assert "gazebo_industrial" not in DATA_SOURCE_CONTRACTS
    assert RUNTIME_DATA_FLOW_STAGE_ALGORITHM_INTERFACES["map_layers_and_exploration"] == (
        "exploration_strategy",
    )
    global_stage = next(stage for stage in RUNTIME_DATA_FLOW if stage.name == "global_planning")
    assert "octoplanner3d_uses_headless_octomap_or_point_cloud" in global_stage.map_dependency
    assert ARTIFACT_FORMATS["map_pcd"].path == "map.pcd"
    assert product_data_source("map").data_source == "field"
    real_lidar = lidar_extrinsic("go2_mid360")
    cfg_lidar = load_config(str(REPO_ROOT / "config/robots/unitree/go2/robot.yaml")).lidar
    assert (cfg_lidar.frame_id or FRAMES.lidar) in frame_id_aliases(FRAMES.lidar)
    assert real_lidar.child == FRAMES.real_lidar
    assert cfg_lidar.offset_x == pytest.approx(real_lidar.x)
    assert cfg_lidar.offset_y == pytest.approx(real_lidar.y)
    assert cfg_lidar.offset_z == pytest.approx(real_lidar.z)


def test_runtime_contract_manifest_exports_topics_formats_algorithms_sources_and_aliases():
    manifest = runtime_contract_manifest()

    assert manifest["schema_version"] == "lingtu.runtime_interface.v1"
    assert manifest["frames"]["body"] == FRAMES.body
    assert manifest["topics"]["registered_cloud"] == TOPICS.registered_cloud
    assert tuple(manifest["core_required_topics"]) == CORE_REQUIRED_TOPICS
    assert manifest["frame_links"]["map_to_odom"] == {
        "parent": FRAMES.map,
        "child": FRAMES.odom,
        "required": True,
    }
    assert manifest["frame_links"]["odom_to_body"]["child"] == FRAMES.body
    assert manifest["frame_links"]["body_to_lidar"]["child"] == FRAMES.lidar
    assert manifest["frame_links"]["body_to_camera"] == {
        "parent": FRAMES.body,
        "child": FRAMES.camera,
        "required": True,
    }
    flow = manifest["runtime_data_flow"]
    assert [stage["name"] for stage in flow] == [
        "endpoint_adapter",
        "slam_or_relayed_localization_map",
        "map_layers_and_exploration",
        "tare_exploration",
        "rolling_map_segment_execution",
        "global_planning",
        "local_planning_and_following",
        "dynamic_obstacle_gate",
        "command_boundary",
    ]
    assert flow[0]["outputs"] == ("source:data_source.normalized_outputs",)
    assert flow[-1]["inputs"] == (TOPICS.cmd_vel,)
    assert flow[-1]["outputs"] == ("sink:data_source.command_sink",)
    resolved_flow = manifest["resolved_runtime_data_flow"]["mujoco_ltlio_live"]
    assert resolved_flow[0]["inputs"] == (TOPICS.lidar_scan, TOPICS.imu)
    assert resolved_flow[0]["outputs"] == (TOPICS.lidar_scan, TOPICS.imu)
    assert resolved_flow[1]["inputs"] == (TOPICS.lidar_scan, TOPICS.imu)
    assert resolved_flow[-1]["outputs"] == ("mujoco_velocity_adapter",)
    assert manifest["topic_allowed_frame_ids"][TOPICS.registered_cloud] == [FRAMES.body]
    assert manifest["topic_formats"][TOPICS.registered_cloud] == ("lingtu.dds.PointCloud2",)
    assert manifest["topic_allowed_frame_ids"][TOPICS.map_cloud] == [
        FRAMES.map,
        FRAMES.odom,
    ]
    assert manifest["real_runtime_topic_allowed_frame_ids"][TOPICS.map_cloud] == [
        FRAMES.map,
    ]
    assert tuple(manifest["real_runtime_required_topic_frame_ids"]) == (REAL_RUNTIME_REQUIRED_TOPIC_FRAME_IDS)
    assert tuple(manifest["runtime_data_flow_topics"][FIELD_DATA_SOURCE]) == (runtime_data_flow_topics(REAL_RUNTIME_CONTRACT))
    assert TOPICS.map_cloud in manifest["algorithm_interfaces"]["exploration_strategy"]["inputs"]
    assert TOPICS.lidar_scan in manifest["data_sources"][FIELD_DATA_SOURCE]["normalized_outputs"]
    ltlio_aliases = {item["source"]: item["target"] for item in manifest["adapter_aliases"]["ltlio"]}
    assert ltlio_aliases["/cloud_registered"] == TOPICS.registered_cloud
    assert ltlio_aliases["/cloud_map"] == TOPICS.map_cloud
    assert ltlio_aliases["/Odometry"] == TOPICS.odometry
    assert "cmu_unity" not in manifest["adapter_relays"]
    assert "cmu_unity_external" not in manifest["data_sources"]


def test_runtime_stream_contract_language_is_not_ros2_topic_only():
    sim_contract = _read("docs/simulation.md")
    architecture = _read("docs/architecture.md")

    assert "DDS / SHM adapters" in sim_contract
    assert "Typed DDS, camera SHM, and explicit compatibility seams" in sim_contract
    assert "native runtime" in sim_contract
    assert "ROS TF is not the Product data plane" in architecture
    assert runtime_data_flow_topics.__doc__ == "Return unique canonical runtime stream tokens in one resolved data-flow."


def test_runtime_contract_references_declared_topics_formats_and_artifacts():
    manifest = runtime_contract_manifest()
    declared_topics = {
        value for value in manifest["topics"].values() if isinstance(value, str) and value.startswith("/")
    }
    declared_artifacts = set(manifest["artifact_formats"])
    declared_formats = set(manifest["message_formats"])
    topic_format_map = {topic: tuple(formats) for topic, formats in manifest["topic_formats"].items()}

    def _format_is_declared(format_name: str) -> bool:
        return format_name in declared_formats or format_name == "service" or "/msg/" in format_name

    for name, interface in manifest["algorithm_interfaces"].items():
        for topic in tuple(interface["inputs"]) + tuple(interface["outputs"]):
            if topic.startswith("artifact:"):
                artifact_name = topic.split(":", 1)[1]
                assert artifact_name in declared_artifacts, name
            elif topic.startswith("module:"):
                module_name, _, port_name = topic.split(":", 1)[1].partition(".")
                assert module_name and port_name, name
            else:
                assert topic in declared_topics, name
                assert topic in topic_format_map, name
                assert all(_format_is_declared(fmt) for fmt in topic_format_map[topic]), name

    for name, source in manifest["data_sources"].items():
        for topic in (
            tuple(source["normalized_outputs"])
            + tuple(source["algorithm_entry_outputs"])
            + tuple(source["algorithm_context_outputs"])
        ):
            if topic.startswith("/nav/") or topic.startswith("/exploration/"):
                assert topic in declared_topics, name
            assert topic in topic_format_map, name
        for topic in tuple(source["source_outputs"]):
            assert topic in topic_format_map, name
        assert source["command_sink"], name
        if str(source["command_sink"]).startswith("/"):
            assert source["command_sink"] in topic_format_map, name
        assert source["algorithm_entry_outputs"], name
        profile = source["lidar_extrinsic_profile"]
        if profile is not None:
            assert profile in manifest["lidar_extrinsics"], name

    for name, aliases in manifest["adapter_aliases"].items():
        for alias in aliases:
            assert alias["target"] in declared_topics, name
            msg_format = alias["msg_format"]
            assert _format_is_declared(msg_format), name
            if str(alias["source"]).startswith("/"):
                assert alias["source"] in topic_format_map, name

    for name, aliases in manifest["adapter_relays"].items():
        for alias in aliases:
            for endpoint in (alias["source"], alias["target"]):
                if endpoint.startswith("/nav/"):
                    assert endpoint in declared_topics, name
                if endpoint.startswith("/"):
                    assert endpoint in topic_format_map, name


def test_all_product_data_sources_reach_same_navigation_algorithm_entry_topics():
    real_runtime_entry_topics = (
        *CORE_ALGORITHM_ENTRY_TOPICS,
        TOPICS.localization_health,
        TOPICS.localization_quality,
    )

    for name, source in DATA_SOURCE_CONTRACTS.items():
        if name == FIELD_DATA_SOURCE:
            assert source.algorithm_entry_outputs == real_runtime_entry_topics, name
        else:
            assert source.algorithm_entry_outputs == CORE_ALGORITHM_ENTRY_TOPICS, name

    real = DATA_SOURCE_CONTRACTS[FIELD_DATA_SOURCE]
    mujoco_ltlio = DATA_SOURCE_CONTRACTS["mujoco_ltlio_live"]

    assert set(real.source_outputs) == {TOPICS.lidar_scan, TOPICS.imu}
    assert set(mujoco_ltlio.source_outputs) == {TOPICS.lidar_scan, TOPICS.imu}
    assert "gazebo_industrial" not in DATA_SOURCE_CONTRACTS
    assert "cmu_unity_external" not in DATA_SOURCE_CONTRACTS


def test_resolved_runtime_data_flow_expands_endpoint_boundaries_without_placeholders():
    for name in DATA_SOURCE_CONTRACTS:
        stages = resolved_runtime_data_flow(name)
        assert [stage.name for stage in stages] == [
            stage["name"] for stage in manifest_stages()
            if stage["name"] not in {"tare_exploration", "rolling_map_segment_execution"}
        ]
        tokens = [token for stage in stages for token in (*stage.inputs, *stage.outputs)]
        assert not any(token.startswith("source:data_source.") for token in tokens), name
        assert not any(token.startswith("sink:data_source.") for token in tokens), name

    real = {stage.name: stage for stage in resolved_runtime_data_flow(REAL_RUNTIME_CONTRACT)}
    assert real["endpoint_adapter"].inputs == (TOPICS.lidar_scan, TOPICS.imu)
    assert real["endpoint_adapter"].outputs == (TOPICS.lidar_scan, TOPICS.imu)
    assert real["slam_or_relayed_localization_map"].inputs == (
        TOPICS.lidar_scan,
        TOPICS.imu,
    )
    assert real["command_boundary"].outputs == ("driver",)

    mujoco_live = {stage.name: stage for stage in resolved_runtime_data_flow("mujoco_ltlio_live")}
    assert mujoco_live["endpoint_adapter"].inputs == (
        TOPICS.lidar_scan,
        TOPICS.imu,
    )
    assert mujoco_live["slam_or_relayed_localization_map"].outputs == (
        TOPICS.odometry,
        TOPICS.registered_cloud,
        TOPICS.map_cloud,
    )
    assert mujoco_live["command_boundary"].outputs == ("mujoco_velocity_adapter",)



def manifest_stages():
    return runtime_contract_manifest()["runtime_data_flow"]


def test_lidar_extrinsic_preserves_body_axis_direction_contract():
    extrinsic = lidar_extrinsic("gazebo_proxy")

    origin = transform_xyz((0.0, 0.0, 0.0), extrinsic)
    forward = transform_xyz((1.0, 0.0, 0.0), extrinsic)
    left = transform_xyz((0.0, 1.0, 0.0), extrinsic)
    up = transform_xyz((0.0, 0.0, 1.0), extrinsic)

    assert forward[0] > origin[0]
    assert left[1] > origin[1]
    assert up[2] > origin[2]


def test_lidar_module_uses_runtime_frame_contract():
    from runtime.tf.frames import real_lidar_frame_id

    livox_bin = _read("src/kernels/drivers/livox_lidar/src/bin/livox_sdk2_stream.rs")
    assert not (REPO_ROOT / "src/drivers/real/lidar/module.py").exists()
    assert not (REPO_ROOT / "src/drivers/real/lidar/sdk2_stream").exists()
    assert not (REPO_ROOT / "src/drivers/sim/lidar").exists()
    assert real_lidar_frame_id() == "livox_frame"
    assert f'lidar_frame: "{topic_default_frame_id(TOPICS.lidar_scan)}".to_owned()' in livox_bin



def test_native_motion_driver_uses_the_body_frame_contract():
    core_rs = _read("src/kernels/drivers/motion_core/src/core.rs")

    assert not (REPO_ROOT / "src/drivers/real/motion").exists()
    assert not (REPO_ROOT / "src/drivers/real/thunder/han_dog_module.py").exists()
    assert not (REPO_ROOT / "src/drivers/real/thunder/connection.py").exists()
    assert 'frame == "body" || frame == "base_link"' in core_rs
    assert "ActionReason::InvalidFrame" in core_rs


def test_adapter_aliases_use_runtime_contract_topics():
    assert not (REPO_ROOT / "src/localization/native_factories.py").exists()
    assert adapter_remappings("ltlio")["/cloud_registered"] == TOPICS.registered_cloud
    assert adapter_remappings("ltlio")["/cloud_map"] == TOPICS.map_cloud
    assert adapter_remappings("ltlio")["/Odometry"] == TOPICS.odometry
    assert "localizer" not in ADAPTER_TOPIC_ALIASES
    assert ADAPTER_TOPIC_ALIASES["tare"][0].target == TOPICS.map_cloud


def test_slam_runtime_defaults_keep_genz_frame_contract_available():
    assert topic_default_frame_id(TOPICS.odometry) == "odom"
    assert topic_default_frame_id(TOPICS.cmd_vel) == "body"


def test_src_mujoco_bridges_use_runtime_contract_frames():
    from drivers.sim.mujoco import driver, sensors

    assert sensors.MUJOCO_ODOM_FRAME_ID == topic_default_frame_id(TOPICS.odometry)
    assert sensors.MUJOCO_BODY_FRAME_ID == FRAMES.body
    assert driver.MUJOCO_MODULE_ODOM_FRAME_ID == sensors.MUJOCO_ODOM_FRAME_ID
    assert driver.MUJOCO_MODULE_BODY_FRAME_ID == sensors.MUJOCO_BODY_FRAME_ID
    assert driver.MUJOCO_MODULE_LIDAR_FRAME_ID == topic_default_frame_id(TOPICS.lidar_scan)
    assert driver.MUJOCO_MODULE_MAP_CLOUD_FRAME_ID == driver.MUJOCO_MODULE_ODOM_FRAME_ID
    assert driver.MUJOCO_MODULE_CAMERA_FRAME_ID == FRAMES.camera

    sensor_bridge = _read("src/drivers/sim/mujoco/sensors.py")
    assert "msg.header.frame_id = MUJOCO_ODOM_FRAME_ID" in sensor_bridge
    assert "msg.child_frame_id = MUJOCO_BODY_FRAME_ID" in sensor_bridge
    assert 'parent=FRAME_LINKS["odom_to_body"].parent' in sensor_bridge
    assert 'child=FRAME_LINKS["odom_to_body"].child' in sensor_bridge

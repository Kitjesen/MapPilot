from diagnostics.runtime_contract import (
    DATA_SOURCE_CONTRACTS,
    REAL_RUNTIME_CONTRACT,
    runtime_contract_manifest,
    topic_formats,
)
from message.topics import TOPICS
from runtime.adapters.topics import adapter_aliases
from runtime.contracts import (
    CAMERA_ALIAS,
    CAMERA_BACKEND_DDS,
    CAMERA_BACKEND_ORBBEC,
    CAMERA_BACKEND_SIM,
    CAMERA_BACKENDS,
    CAMERA_CONFIG_FORCE,
    CAMERA_PORTS,
    CAMERA_ROLE,
    LIDAR_ROLE,
)
from runtime.tf.frames import runtime_topic_allowed_frame_ids


def test_camera_contract_defines_generic_stream_boundary():
    assert CAMERA_ROLE == "camera"
    assert CAMERA_ALIAS == "camera"
    assert CAMERA_CONFIG_FORCE == "force_camera"
    assert CAMERA_BACKENDS == (
        CAMERA_BACKEND_ORBBEC,
        CAMERA_BACKEND_SIM,
        CAMERA_BACKEND_DDS,
    )
    assert CAMERA_PORTS == ("color_image", "depth_image", "camera_info", "alive")
    assert LIDAR_ROLE == "lidar"


def test_runtime_interface_resolves_topics_and_data_sources_directly():
    manifest = runtime_contract_manifest()
    assert manifest["schema_version"] == "lingtu.runtime_interface.v1"
    assert topic_formats(TOPICS.cmd_vel) == ("lingtu.dds.FinalVelocityCommand",)
    assert runtime_topic_allowed_frame_ids(None)[TOPICS.cmd_vel] == ("body",)
    assert topic_formats(TOPICS.imu) == ("lingtu.dds.Imu",)
    assert topic_formats(TOPICS.camera_color) == ("lingtu.dds.Image",)
    assert topic_formats(TOPICS.camera_depth) == ("lingtu.dds.Image",)
    assert topic_formats(TOPICS.camera_info) == ("lingtu.dds.CameraInfo",)
    from message.generated.schema import MESSAGE_FIELDS

    assert "depth_scale" in MESSAGE_FIELDS["lingtu.dds.CameraInfo"]
    assert "topic_ros_types" not in manifest
    assert topic_formats(TOPICS.maps_scene) == ("lingtu.dds.MapScene",)
    assert runtime_topic_allowed_frame_ids(None)[TOPICS.maps_scene] == ("map", "odom")
    assert runtime_topic_allowed_frame_ids(REAL_RUNTIME_CONTRACT)[TOPICS.maps_scene] == ("map",)
    assert topic_formats(TOPICS.height_rays) == ("python.object",)
    assert runtime_topic_allowed_frame_ids(None)[TOPICS.height_rays] == ("body",)

    mujoco = DATA_SOURCE_CONTRACTS["mujoco_module_graph"]
    assert TOPICS.height_rays in mujoco.normalized_outputs
    assert mujoco.algorithm_context_outputs == (TOPICS.height_rays,)
    assert DATA_SOURCE_CONTRACTS["field"].name == "field"

def test_clearing_topics_keep_explicit_legacy_adapter_aliases():
    assert topic_formats(TOPICS.map_clearing) == ("lingtu.dds.Bool",)
    assert topic_formats(TOPICS.cloud_clearing) == ("lingtu.dds.Bool",)

    assert topic_formats("/map_clearing") == ("std_msgs/msg/Bool",)
    assert topic_formats("/cloud_clearing") == ("std_msgs/msg/Bool",)

    terrain_aliases = adapter_aliases("terrain_analysis")
    map_alias = next(alias for alias in terrain_aliases if alias.target == TOPICS.map_clearing)
    assert map_alias.source == "/map_clearing"
    assert map_alias.msg_format == "std_msgs/msg/Bool"

    terrain_ext_aliases = adapter_aliases("terrain_analysis_ext")
    cloud_alias = next(alias for alias in terrain_ext_aliases if alias.target == TOPICS.cloud_clearing)
    assert cloud_alias.source == "/cloud_clearing"
    assert cloud_alias.msg_format == "std_msgs/msg/Bool"

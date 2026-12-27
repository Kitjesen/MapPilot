from __future__ import annotations

import importlib
import re
from pathlib import Path

import pytest

from runtime.msgs.map import MapCloudFrame
from runtime.msgs.numpy_compat import np
from runtime.msgs.sensor import PointCloud2

ROOT = Path(__file__).resolve().parents[2]
SLAM_RT_ROOT = ROOT / "src" / "kernels" / "slam" / "slam_rt"


def _slamd_runtime_source() -> str:
    return (SLAM_RT_ROOT / "src" / "slamd_runtime.rs").read_text(encoding="utf-8")


def _slamctl_source() -> str:
    return (SLAM_RT_ROOT / "src" / "slamctl_cli.rs").read_text(encoding="utf-8")


def _ltlio_backend_source() -> str:
    return (SLAM_RT_ROOT / "src" / "ltlio_backend.rs").read_text(encoding="utf-8")


def _imu_frame_contract_source() -> str:
    return (SLAM_RT_ROOT / "src" / "imu_frame_contract.rs").read_text(encoding="utf-8")


def test_slam_control_dds_topics_have_runtime_contracts_and_command_qos() -> None:
    from lingtu.assembly.graph import load_runtime_graph

    graph = load_runtime_graph()
    expected_qos = {
        "/slam/map_command": "CommandRequest",
        "/slam/map_event": "CommandAck",
        "/slam/relocalization/request": "CommandRequest",
        "/slam/relocalization/response": "CommandAck",
        "/slam/state_at_scan": "HighFreqState",
        "/slam/localization_quality": "HighFreqState",
        "/slam/localization_health": "LocalizationHealth",
    }
    for topic, qos in expected_qos.items():
        assert graph.topic_contracts[topic]["qos_profile"] == qos

    native_topics = Path("src/kernels/transport/zenoh_bus/src/generated/topics.rs").read_text(encoding="utf-8")
    for topic in ("rt/slam/map_command", "rt/slam/relocalization/request"):
        assert topic in native_topics
    for topic in ("rt/slam/map_event", "rt/slam/relocalization/response"):
        assert topic in native_topics

    input_topics = {"/slam/map_command", "/slam/relocalization/request"}
    output_topics = {
        "/slam/map_event",
        "/slam/relocalization/response",
        "/slam/state_at_scan",
    }
    real_endpoint = graph.envs["real"]["endpoints"]["contract"]
    sim_endpoint = graph.envs["sim"]["backends"]["mujoco"]["endpoints"]["contract"]
    for endpoint in (real_endpoint, sim_endpoint):
        assert input_topics <= set(endpoint["source_topics"])
        assert output_topics <= set(endpoint["exposed_topics"])

    runtime_source = _slamd_runtime_source()
    for topic_const in (
        "SLAM_MAP_SNAPSHOT_REQUEST",
        "SLAM_RELOCALIZATION_REQUEST",
        "SLAM_MAP_SNAPSHOT_ACK",
        "SLAM_RELOCALIZATION_RESPONSE",
    ):
        assert f"topics::{topic_const}" in runtime_source

    control_source = _slamctl_source()
    for fragment in (
        "topics::SLAM_RELOCALIZATION_REQUEST",
        "topics::SLAM_RELOCALIZATION_RESPONSE",
        "msg::RelocalizationRequest",
        "msg::RelocalizationResponse",
    ):
        assert fragment in control_source


def test_slam_map_snapshot_uses_typed_request_and_ack() -> None:
    idl = Path("src/message/idl/localization.idl").read_text(encoding="utf-8")
    topics = Path("src/kernels/transport/zenoh_bus/src/generated/topics.rs").read_text(encoding="utf-8")
    runtime = _slamd_runtime_source()
    control = _slamctl_source()

    assert "struct SlamMapSnapshotRequest" in idl
    assert "struct SlamMapSnapshotAck" in idl
    request_struct = idl.split("struct SlamMapSnapshotRequest {", 1)[1].split("};", 1)[0]
    ack_struct = idl.split("struct SlamMapSnapshotAck {", 1)[1].split("};", 1)[0]
    for declaration in (
        "string request_id;",
        "string map_id;",
        "string product_session_id;",
        "string output_path;",
        "boolean save_patches;",
    ):
        assert declaration in request_struct
    for declaration in (
        "string request_id;",
        "string map_id;",
        "boolean success;",
        "string message;",
        "string output_path;",
        "string runtime_instance_id;",
        "string product_session_id;",
        "unsigned long long reset_epoch;",
        "unsigned long long observation_sequence;",
        "unsigned long long captured_at_ns;",
        "string frame_id;",
        "unsigned long long point_count;",
        "string state;",
        "boolean healthy;",
        "string health_message;",
    ):
        assert declaration in ack_struct
    assert '"lingtu.dds.SlamMapSnapshotRequest"' in topics
    assert '"lingtu.dds.SlamMapSnapshotAck"' in topics
    assert "msg::SlamMapSnapshotRequest" in runtime
    assert "msg::SlamMapSnapshotAck" in runtime
    assert "drain_map_snapshot_requests" in runtime
    assert "write_map_snapshot_ack" in runtime
    assert "SlamMapSnapshotRequest" not in control
    assert "SlamMapSnapshotAck" not in control
    assert "save-map" not in control
    assert "runtime_mode != SlamMode::Mapping || odometry_only" in runtime
    assert '"mapping_mode_required"' in runtime
    assert '"product_session_mismatch"' in runtime


def test_native_backend_factories_reject_unavailable_profiles() -> None:
    source = _slamd_runtime_source()
    assert "unsupported SLAM backend" in source
    assert "fn create_backend" in source


def test_native_runtime_binds_sim_identity_and_env_defaults() -> None:
    source = _slamd_runtime_source()
    for token in (
        'env_or_empty("LINGTU_SLAM_MODE")',
        'env_or_empty("LINGTU_SLAM_MAP")',
        'env_or_empty("LINGTU_SLAM_CONFIG")',
        'env_or_empty("LINGTU_SESSION_ROOT")',
        '"slam.status.json"',
        'env_or_empty("LINGTU_ENV") == "sim"',
        'env_or_empty("LINGTU_PRODUCT_SESSION_ID")',
    ):
        assert token in source


def test_native_runtime_rejects_wrong_imu_frames_before_acceptance() -> None:
    source = _slamd_runtime_source()
    frame_contract = _imu_frame_contract_source()
    assert "validate_imu_frame(" in source
    assert "imu_frame_missing" in frame_contract
    assert "imu_frame_mismatch" in frame_contract


def test_native_runtime_dedupes_odom_and_scan_state_by_output_stamp() -> None:
    source = _slamd_runtime_source()
    assert "let mut last_odometry_stamp_s = -1.0_f64;" in source
    assert "let mut last_state_estimation_stamp_s = -1.0_f64;" in source
    assert "bus.write_odom(&odom_msg);" in source
    assert "bus.write_state(&state_msg);" in source


def test_native_runtime_requires_synchronized_body_twist_for_odom() -> None:
    source = _slamd_runtime_source()
    assert "pub fn to_dds_odom(" in source
    assert "let twist = twist_body?;" in source
    assert "out.odometry_twist_body" in source


def test_native_slam_forwards_structured_ltlio_lidar_update_diagnostics() -> None:
    source = _slamd_runtime_source()
    assert "ltlio_lidar_update" in source
    for field in (
        "attempt_sequence",
        "rejection_reason",
        "previous_rejection_reason",
        "consecutive_rejections",
        "downsampled_points",
        "effective_points",
        "candidate",
        "thresholds",
        "information_ldlt",
        "candidate_covariance",
        "posterior_covariance",
    ):
        assert f'\\"{field}\\"' in source or f'"{field}"' in source


@pytest.mark.parametrize("attempted,accepted", [(False, False), (True, False), (True, True)])
def test_native_lidar_diagnostics_survive_host_boundary_without_invented_results(
    attempted: bool, accepted: bool,
) -> None:
    from localization.adapters.status import CppSlamStatusAdapterModule

    diagnostics = {
        "attempted": attempted,
        "accepted": accepted,
        "attempt_sequence": 5 if attempted else 0,
        "rejection_reason": "no_effective_points" if attempted and not accepted else "none",
        "previous_rejection_reason": "no_effective_points" if accepted else "none",
        "consecutive_rejections": 1 if attempted and not accepted else 0,
        "downsampled_points": 123 if attempted else 0,
        "effective_points": 100 if accepted else 0,
        "candidate": {"translation_m": 0.01, "rotation_rad": 0.002},
        "thresholds": {"translation_m": 0.35, "rotation_rad": 0.35},
        "information_ldlt": {"evaluated": False, "decomposition_success": False, "positive": False},
        "candidate_covariance": {"evaluated": False, "finite": False, "positive_diagonal": False},
        "posterior_covariance": {"evaluated": False, "finite": False, "positive_diagonal": False},
    }
    adapter = CppSlamStatusAdapterModule()
    statuses = []
    adapter.localization_status._add_callback(statuses.append)
    adapter._publish_status_snapshot({
        "runtime_instance_id": "ltlio-diagnostics-contract",
        "source_epoch": 1,
        "observation_sequence": 1,
        "stamp_s": 1.0,
        "state": "TRACKING" if accepted else "INITIALIZING",
        "alive": True,
        "has_odom": False,
        "ltlio_lidar_update": diagnostics,
    })
    assert len(statuses) == 1
    assert statuses[0]["ltlio_lidar_update"] == diagnostics


def test_cpp_slam_adapter_converts_native_map_cloud_at_host_boundary(tmp_path) -> None:
    from localization.adapters.status import CppSlamStatusAdapterModule

    cloud = PointCloud2(
        points=np.array([[1.0, 2.0, 3.0]], dtype=np.float32),
        frame_id="map",
        ts=12.5,
    )
    (tmp_path / "map_cloud.bin").write_bytes(cloud.encode())
    adapter = CppSlamStatusAdapterModule(cloud_snapshot_dir=str(tmp_path))
    frames = []
    adapter.map_cloud_frame._add_callback(frames.append)

    adapter._poll_cloud_snapshots()

    assert "map_cloud" not in adapter.ports_out
    assert len(frames) == 1
    assert isinstance(frames[0], MapCloudFrame)
    assert frames[0].mode == "FULL"
    assert frames[0].source == "cpp_slam_status:map_cloud"
    assert frames[0].frame_id == "map"
    assert frames[0].points.tolist() == [[1.0, 2.0, 3.0]]


def test_cpp_slam_adapter_reads_the_direct_child_session_status(
    tmp_path,
    monkeypatch,
) -> None:
    from localization.adapters.status import CppSlamStatusAdapterModule

    monkeypatch.delenv("LINGTU_SLAM_STATUS_JSON", raising=False)
    monkeypatch.setenv("LINGTU_ENV", "sim")
    monkeypatch.setenv("LINGTU_SESSION_ROOT", str(tmp_path))

    adapter = CppSlamStatusAdapterModule()

    assert adapter.health()["status_snapshot_path"] == str(
        tmp_path / "slam.status.json"
    )


@pytest.mark.parametrize("environment", ("real", None))
def test_cpp_slam_adapter_keeps_field_status_path_with_session_root(
    tmp_path,
    monkeypatch,
    environment,
) -> None:
    from localization.adapters.status import CppSlamStatusAdapterModule

    monkeypatch.delenv("LINGTU_SLAM_STATUS_JSON", raising=False)
    monkeypatch.setenv("LINGTU_SESSION_ROOT", str(tmp_path))
    if environment is None:
        monkeypatch.delenv("LINGTU_ENV", raising=False)
    else:
        monkeypatch.setenv("LINGTU_ENV", environment)

    adapter = CppSlamStatusAdapterModule()

    assert adapter.health()["status_snapshot_path"] == "/tmp/lingtu_slam_status.json"


@pytest.mark.parametrize("environment", ("real", "sim"))
def test_cpp_slam_adapter_explicit_status_paths_override_env_defaults(
    tmp_path,
    monkeypatch,
    environment,
) -> None:
    from localization.adapters.status import CppSlamStatusAdapterModule

    configured_path = str(tmp_path / "configured.status.json")
    argument_path = str(tmp_path / "argument.status.json")
    monkeypatch.setenv("LINGTU_ENV", environment)
    monkeypatch.setenv("LINGTU_SESSION_ROOT", str(tmp_path / "session"))
    monkeypatch.setenv("LINGTU_SLAM_STATUS_JSON", configured_path)

    configured_adapter = CppSlamStatusAdapterModule()
    argument_adapter = CppSlamStatusAdapterModule(status_snapshot_path=argument_path)

    assert configured_adapter.health()["status_snapshot_path"] == configured_path
    assert argument_adapter.health()["status_snapshot_path"] == argument_path


def test_slam_stack_requires_external_native_adapter() -> None:
    from lingtu.assembly.host.stacks.localization import slam

    with pytest.raises(ValueError, match="localization_adapter"):
        slam("native_dds")

    bp = slam("native_dds", localization_adapter="cpp_slam_status")
    assert [entry.name for entry in bp._entries] == ["SlamAdapterModule"]


@pytest.mark.parametrize("profile", ("pointlio", "genz"))
def test_slam_stack_rejects_placeholder_profiles(profile: str) -> None:
    from lingtu.assembly.host.stacks.localization import slam

    with pytest.raises(ValueError, match="unsupported native SLAM profile"):
        slam(profile, localization_adapter="cpp_slam_status")


def test_ros2_bridge_compatibility_is_removed(monkeypatch) -> None:
    from localization.adapters.resolver import localization_adapter_module

    monkeypatch.delenv("LINGTU_ENABLE_ROS2_COMPAT", raising=False)
    monkeypatch.delenv("LINGTU_ENABLE_LEGACY_ROS2_SERVICES", raising=False)

    with pytest.raises(ImportError, match="Unsupported localization adapter"):
        localization_adapter_module("ros2_slam_bridge")


def test_slam_stack_does_not_restore_removed_ros2_bridge(monkeypatch) -> None:
    import lingtu.assembly.host.plugin_catalog as plugin_seed
    from lingtu.assembly.host.stacks.localization import slam

    monkeypatch.setenv("LINGTU_ENABLE_ROS2_COMPAT", "1")
    plugin_seed = importlib.reload(plugin_seed)
    try:
        with pytest.raises(ImportError, match="Unsupported localization adapter"):
            slam(
                "native_dds",
                localization_adapter="ros2_slam_bridge",
            )
    finally:
        monkeypatch.delenv("LINGTU_ENABLE_ROS2_COMPAT", raising=False)
        importlib.reload(plugin_seed)


def test_native_slam_adapter_wiring_covers_host_consumers() -> None:
    from lingtu.assembly.host.wiring.connect import full_stack_wire_specs

    modules = {
        "SlamAdapterModule",
        "GatewayModule",
        "maps.service",
        "ThunderDriver",
        "lidar",
    }
    specs = full_stack_wire_specs(
        modules,
        driver_module="ThunderDriver",
        slam_profile="native_dds",
        enable_semantic=False,
    )
    wires = {f"{spec.out_module}.{spec.out_port}->{spec.in_module}.{spec.in_port}" for spec in specs}

    assert not any("saved_map" in wire for wire in wires)
    assert not any("maps.service" in wire for wire in wires)
    assert "SlamAdapterModule.localization_status->GatewayModule.localization_status" in wires
    assert not any(wire.endswith("->SlamAdapterModule.lidar_raw_scan") for wire in wires)
    assert not any(wire.endswith("->SlamAdapterModule.lidar_imu") for wire in wires)


def test_native_mapping_save_path_writes_only_real_map_artifacts() -> None:
    ltlio = _ltlio_backend_source()
    runtime = _slamd_runtime_source()

    assert "fn save_map(&mut self, pcd_path: &str)" in ltlio
    assert "backend.start_save_map_async(&request.output_path)" in runtime
    assert "backend.poll_save_map_async()" in runtime
    assert "patch_min_translation_m" in ltlio
    assert "patch_min_rotation_rad" in ltlio
    assert "map.raw.pcd" not in ltlio
    assert 'action == "track_against_map"' in runtime
    assert "if runtime_mode != SlamMode::Localization" in runtime
    assert '"localization_mode_required"' in runtime


def test_pure_rust_slam_build_declares_native_runtime() -> None:
    cargo_toml = (SLAM_RT_ROOT / "Cargo.toml").read_text(encoding="utf-8")
    runtime = _slamd_runtime_source()
    ltlio = _ltlio_backend_source()
    sdk2_dds = Path("src/kernels/drivers/livox_lidar/src/dds.rs").read_text(encoding="utf-8")
    build_script = Path("scripts/build/build_slam_core.sh").read_text(encoding="utf-8")

    assert 'name = "slamd"' in cargo_toml
    assert 'name = "slamctl"' in cargo_toml
    assert "lingtu_zenoh_bus" in cargo_toml
    assert "LINGTU_SLAM_BUILD_DDS_RUNTIME" in build_script
    assert "LINGTU_SLAM_BUILD_CPP_DDS_RUNTIME" in build_script
    assert "LINGTU_SLAM_BUILD_CYCLONE_DDS_RUNTIME" in build_script
    assert "LINGTU_SLAM_WITH_FASTLIO2" in build_script
    assert "was removed; use" in build_script
    assert "LINGTU_SLAM_BUILD_ROS2_DDS_RUNTIME" not in build_script
    assert "lingtu_slam_rt" in build_script
    assert "libddsc|libpcl_|libgtsam|libstdc" in build_script
    assert not Path("src/localization/slam/module.py").exists()
    assert not Path("src/localization/adapters/ros2/cpp/ros2_dds_runtime.cpp").exists()
    assert "rclcpp" not in runtime
    assert "sensor_msgs" not in runtime
    assert "livox_ros_driver2" not in runtime
    assert "drain_relocalization_requests" in runtime
    assert "bus.write_relocalization_response" in runtime
    assert "track_against_map_started" in runtime
    assert "track_against_map_enabled" in runtime
    assert "track_against_map_failures" in runtime
    assert "--track-against-map-period-s" in runtime
    assert "TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT" in runtime
    assert "registered_cloud_stale" in runtime
    assert "tracking.last_scan_s" in runtime
    assert "topics::TF" in runtime
    assert "use lingtu_zenoh_bus::" in sdk2_dds
    assert "topics::LIDAR_SCAN.wire_key" in sdk2_dds
    assert "topics::RAW_LIDAR_PACKET.wire_key" in sdk2_dds
    assert "QosProfile::SensorStream" in sdk2_dds
    assert "state_estimation_at_scan" in ltlio
    assert "relocalization_max_fitness" in ltlio
    assert "evaluate_relocalization_gate" in ltlio
    assert "relocalization_map_bounds_margin_m" in ltlio
    assert "relocalization_outside_map_bounds" in ltlio
    assert "bus.write_tf(&to_dds_tf_message(" in runtime
    assert "backend.feed_lidar" in runtime
    assert "backend.feed_imu" in runtime
    assert "--log-status-s" in runtime


def test_native_slam_product_binary_names_hide_transport_details() -> None:
    product_surfaces = (
        SLAM_RT_ROOT / "Cargo.toml",
        Path("scripts/build/build_slam_core.sh"),
        Path("scripts/deploy/package_native_release.sh"),
        Path("scripts/deploy/thunder/run_slam_dds.sh"),
        Path("scripts/deploy/thunder/lt-slam.service"),
        Path("src/lingtu/real/service_catalog.py"),
        Path("config/acceptance/mujoco/navigation.json"),
        Path("config/acceptance/mujoco/teleop_avoid.json"),
    )
    combined = "\n".join(path.read_text(encoding="utf-8") for path in product_surfaces)

    assert "build/slam_core/slamd" in combined
    assert "build/slam_core/slamctl" in combined
    assert "messages_cyclone_runtime" not in combined
    assert "messages_control" not in combined


def test_slam_relocalization_has_typed_dds_request_reply_contract() -> None:
    idl = Path("src/message/idl/localization.idl").read_text(encoding="utf-8")
    topics = Path("src/kernels/transport/zenoh_bus/src/generated/topics.rs").read_text(encoding="utf-8")
    runtime_topics = Path("src/message/topics.py").read_text(encoding="utf-8")
    runtime = _slamd_runtime_source()
    control = _slamctl_source()

    assert "struct RelocalizationRequest" in idl
    assert "struct RelocalizationResponse" in idl
    assert "string action" in idl
    assert "string engine" in idl
    assert "boolean has_initial_pose" in idl
    assert "boolean track_against_map_supported" in idl
    assert "boolean track_against_map_enabled" in idl
    assert "long track_against_map_failures" in idl

    assert "SLAM_RELOCALIZATION_REQUEST" in topics
    assert "SLAM_RELOCALIZATION_RESPONSE" in topics
    assert "/slam/relocalization/request" in topics
    assert "/slam/relocalization/response" in topics
    assert "slam_relocalization_request" in runtime_topics
    assert "slam_relocalization_response" in runtime_topics

    assert "normalized_relocalization_action" in runtime
    assert "seeded_relocalize" in runtime
    assert "global_relocalize" in runtime
    assert "query_status" in runtime
    assert re.search(r"backend\s*\.\s*start_relocalize_async\(", runtime)
    assert re.search(r"backend\s*\.\s*poll_relocalize_async\(\)", runtime)
    assert "is_slam_mode_command" in runtime
    assert "execute_slam_mode_command" in runtime

    assert "lingtu.slam.relocalization_response.v1" in control
    assert "track_against_map_enabled" in control
    assert "track_against_map_failures" in control
    assert "cpp_typed_dds" in control
    assert "start_localization" in control
    assert "restore_mapping" in control


def test_relocalization_response_preserves_overlap_evidence_across_boundaries() -> None:
    evidence_fields = [
        "refine_input_points",
        "refine_evaluated_points",
        "refine_support_ratio",
        "refine_overlap_inlier_ratio",
    ]
    expected_declarations = [
        "long refine_input_points;",
        "long refine_evaluated_points;",
        "double refine_support_ratio;",
        "double refine_overlap_inlier_ratio;",
    ]
    idl = Path("src/message/idl/localization.idl").read_text(encoding="utf-8")
    response_struct = idl.split("struct RelocalizationResponse {", 1)[1].split("};", 1)[0]
    assert all(item in response_struct for item in expected_declarations)

    runtime = _slamd_runtime_source()
    control = _slamctl_source()
    for field_name in evidence_fields:
        assert field_name in runtime
        assert field_name in control


def test_native_relocalization_uses_map_icp_with_generation_guard() -> None:
    native_relocalizer = (SLAM_RT_ROOT / "src" / "native_relocalizer.rs").read_text(encoding="utf-8")
    map_icp = (SLAM_RT_ROOT / "src" / "map_icp.rs").read_text(encoding="utf-8")
    ltlio = _ltlio_backend_source()
    gate = (SLAM_RT_ROOT / "src" / "relocalization_gate.rs").read_text(encoding="utf-8")

    assert "self.map_icp.generation()" in native_relocalizer
    assert "self.map_icp.verify_seed(" in native_relocalizer
    assert "self.map_icp.refine(" in native_relocalizer
    assert "map_generation_changed" in native_relocalizer
    assert "pub struct MapIcp" in map_icp
    assert "bounded_seed_planar_icp" in map_icp
    assert "generation_mismatch" in map_icp

    assert "evaluate_relocalization_gate" in ltlio
    assert "relocalization_outside_map_bounds" in ltlio
    assert "relocalization_fitness_rejected" in gate
    assert "relocalization_degeneracy_metrics_unavailable" in gate
    assert "relocalization_translation_jump_rejected" in gate
    assert "relocalization_yaw_jump_rejected" in gate


def test_native_message_topic_contract_stays_ros_free() -> None:
    header = Path("src/kernels/transport/zenoh_bus/src/generated/topics.rs").read_text(encoding="utf-8")

    forbidden = (
        "rclcpp",
        "sensor_msgs",
        "nav_msgs",
        "geometry_msgs",
        "std_msgs",
        "livox_ros_driver2",
    )
    for marker in forbidden:
        assert marker not in header


# Global relocalization capability and track_against_map cooldown survive the status adapter.
def test_global_reloc_status_forwarded() -> None:
    from localization.adapters.status import CppSlamStatusAdapterModule

    adapter = CppSlamStatusAdapterModule()
    statuses = []
    adapter.localization_status._add_callback(statuses.append)
    adapter._publish_status_snapshot({
        "runtime_instance_id": "ltlio-bbs3d-telemetry",
        "source_epoch": 1,
        "observation_sequence": 1,
        "stamp_s": 1.0,
        "state": "TRACKING",
        "alive": True,
        "has_odom": True,
        "global_relocalization_supported": True,
        "track_against_map": {
            "enabled": True,
            "consecutive_failures": 2,
            "global_cooldown_remaining_s": 18.5,
        },
    })
    assert len(statuses) == 1
    assert statuses[0]["global_relocalization_supported"] is True
    assert statuses[0]["track_against_map"]["global_cooldown_remaining_s"] == 18.5


from __future__ import annotations

import json
import math
import time
from threading import Lock
from types import SimpleNamespace

import pytest

from gateway.services.telemetry.loc_cache import LocCache
from gateway.services.telemetry.odometry import handle_odometry
from lingtu.assembly.config.product import resolve_product_host_config
from lingtu.assembly.host.build import host_builder
from lingtu.assembly.host.stacks.localization import slam
from localization.adapters.resolver import localization_adapter_module
from localization.adapters.status import (
    STATUS_SNAPSHOT_HEALTH_SOURCE,
    STATUS_SNAPSHOT_SCHEMA,
    CppSlamStatusAdapterModule,
)
from runtime.msgs.geometry import Quaternion, Vector3
from runtime.msgs.map import MapObservationFrame
from runtime.msgs.sensor import PointCloud2
from runtime.registry import list_plugins
from runtime.tf.tree import FrameTree


@pytest.mark.parametrize("yaw", [0.0, math.pi / 2, math.pi, -math.pi / 2])
def test_snapshot_forwards_changing_linear_velocity_in_body_axes(yaw) -> None:
    adapter = CppSlamStatusAdapterModule()
    seen = []
    events = []
    gateway = SimpleNamespace(
        _frame_tree=FrameTree(), _state_lock=Lock(), _runtime_cache=LocCache(),
        _blackbox=SimpleNamespace(record=lambda *_: None),
        push_event=events.append, _slam_status_throttle=0,
    )
    adapter.odometry.subscribe(seen.append)
    adapter.odometry.subscribe(lambda odom: handle_odometry(gateway, odom))
    orientation = Quaternion.from_euler(0.2, -0.1, yaw)
    for index, body_velocity in enumerate([(0.5, 0.0, 0.0), (-0.2, 0.3, 0.1), (0.0, 0.0, 0.0)]):
        payload = _status_payload()
        payload["stamp_s"] += index
        payload["scan_end_s"] += index
        pose = payload["odometry"]["pose"]
        pose.update({"qx": orientation.x, "qy": orientation.y,
                     "qz": orientation.z, "qw": orientation.w})
        payload["ltlio_velocity"] = orientation.rotate_vector(Vector3(*body_velocity)).to_dict()
        payload["map_odometry"]["twist"].update(dict(zip(("vx", "vy", "vz"), body_velocity)))
        adapter._publish_status_snapshot(payload)
        assert seen[-1].twist.linear.to_tuple() == pytest.approx(body_velocity)
        assert seen[-1].ts == 123.0 + index
        assert events[-1]["data"]["vx"] == pytest.approx(body_velocity[0])
        assert gateway._runtime_cache._odom["vx"] == pytest.approx(body_velocity[0])
    assert len(seen) == 3


def test_cpp_slam_status_adapter_reads_cpp_status_snapshot(tmp_path) -> None:
    path = tmp_path / "slam_status.json"
    adapter = CppSlamStatusAdapterModule(
        status_snapshot_path=str(path),
        status_snapshot_interval_s=0.05,
        status_snapshot_stale_after_s=1.0,
    )
    odometry_seen = []
    status_seen = []
    tf_seen = []
    gnss_seen = []
    scene_seen = []
    adapter.odometry.subscribe(odometry_seen.append)
    adapter.localization_status.subscribe(status_seen.append)
    adapter.map_odom_tf.subscribe(tf_seen.append)
    adapter.gnss_fusion_health.subscribe(gnss_seen.append)
    adapter.scene_mode.subscribe(scene_seen.append)

    adapter.setup()
    try:
        path.write_text(json.dumps(_status_payload()), encoding="utf-8")
        deadline = time.time() + 1.0
        while time.time() < deadline and not odometry_seen:
            time.sleep(0.02)
    finally:
        adapter.stop()

    assert odometry_seen[-1].x == 1.0
    assert odometry_seen[-1].ts == 123.0
    assert status_seen[-1]["health_source"] == STATUS_SNAPSHOT_HEALTH_SOURCE
    assert status_seen[-1]["runtime_instance_id"] == "slam-test-runtime"
    assert status_seen[-1]["source_epoch"] == 1
    assert status_seen[-1]["backend"] == "ltlio"
    assert status_seen[-1]["mode"] == "mapping"
    assert status_seen[-1]["status_target_hz"] == 10.0
    assert status_seen[-1]["imu_input_hz"] == 196.0
    assert status_seen[-1]["lidar_input_hz"] == 10.0
    assert status_seen[-1]["slam_tick_hz"] == 50.0
    assert status_seen[-1]["processed_scan_hz"] == 9.8
    assert status_seen[-1]["imu_batch"] == 18
    assert status_seen[-1]["buffers"]["sync_wait_count"] == 2
    assert status_seen[-1]["map_loaded"] is True
    assert status_seen[-1]["scene_mode"] == "outdoor"
    assert status_seen[-1]["map_odom_tf"]["valid"] is True
    assert status_seen[-1]["relocalization_refine_input_points"] == 485
    assert status_seen[-1]["relocalization_refine_evaluated_points"] == 298
    assert status_seen[-1]["relocalization_min_inliers"] == 30
    assert status_seen[-1]["relocalization_min_evaluated_points"] == 100
    assert status_seen[-1]["relocalization_refine_support_ratio"] == pytest.approx(
        298 / 485
    )
    assert status_seen[-1][
        "relocalization_refine_overlap_inlier_ratio"
    ] == pytest.approx(292 / 298)
    assert tf_seen[-1]["child_frame_id"] == "odom"
    assert tf_seen[-1]["tx"] == 0.1
    assert gnss_seen[-1]["last_fix_type"] == "RTK_FIXED"
    assert scene_seen[-1] == "outdoor"
    health = adapter.health()
    assert health["transport"] == "cpp_status_snapshot"
    assert health["snapshot_backend"] == "file"
    assert health["status_snapshot_contract"] == STATUS_SNAPSHOT_SCHEMA
    assert health["payload_contract"] == "status_and_cloud_snapshots"
    assert health["cloud_payloads"] == "binary_pointcloud2_snapshot"
    assert health["status_snapshot_stale"] is False


def test_cpp_slam_status_adapter_rejects_wrong_map_odom_frames(tmp_path) -> None:
    adapter = CppSlamStatusAdapterModule(status_snapshot_path=str(tmp_path / "unused.json"))
    tf_seen = []
    status_seen = []
    adapter.map_odom_tf.subscribe(tf_seen.append)
    adapter.localization_status.subscribe(status_seen.append)
    payload = _status_payload()
    payload["map_odom_tf"]["frame_id"] = "odom"
    payload["map_odom_tf"]["child_frame_id"] = "map"

    adapter._publish_status_snapshot(payload)

    assert tf_seen == []
    assert "map_odom_tf" not in status_seen[-1]


@pytest.mark.parametrize("replacement", [{"valid": False}, None])
def test_cpp_slam_status_adapter_invalidates_cached_map_odom_tf(replacement) -> None:
    tree = FrameTree()
    adapter = CppSlamStatusAdapterModule(frame_tree=tree)
    tf_seen: list[dict] = []
    status_seen: list[dict] = []
    jump_seen: list[dict] = []
    adapter.map_odom_tf.subscribe(tf_seen.append)
    adapter.localization_status.subscribe(status_seen.append)
    adapter.map_frame_jump_event.subscribe(jump_seen.append)

    adapter._publish_status_snapshot(_status_payload())
    next_payload = _status_payload()
    next_payload["stamp_s"] = 124.0
    next_payload["scan_end_s"] = 124.0
    if replacement is None:
        next_payload.pop("map_odom_tf")
    else:
        next_payload["map_odom_tf"] = replacement
    adapter._publish_status_snapshot(next_payload)

    expected_reason = (
        "map_odom_tf_missing" if replacement is None else "map_odom_tf_invalid"
    )
    assert tf_seen[-1]["valid"] is False
    assert tf_seen[-1]["reason"] == expected_reason
    assert tf_seen[-1]["reset"] is False
    assert status_seen[-1]["map_odom_tf"] == tf_seen[-1]
    assert adapter._last_map_odom_tf is None
    assert tree.parent_of("odom") is None
    assert jump_seen[-1]["reason"] == expected_reason
    assert jump_seen[-1]["reset"] is False


@pytest.mark.parametrize(
    ("change", "expected_reason"),
    [
        ({"runtime_instance_id": "slam-new-runtime"}, "runtime_instance_changed"),
        ({"source_epoch": 2}, "source_epoch_changed"),
        (
            {"stamp_s": 10.0, "scan_end_s": 10.0, "tf_ts": 10.0},
            "source_timestamp_rollback",
        ),
    ],
)
def test_cpp_slam_status_adapter_resets_map_odom_history_at_source_boundary(
    change,
    expected_reason,
) -> None:
    tree = FrameTree()
    adapter = CppSlamStatusAdapterModule(frame_tree=tree)
    tf_seen: list[dict] = []
    jump_seen: list[dict] = []
    adapter.map_odom_tf.subscribe(tf_seen.append)
    adapter.map_frame_jump_event.subscribe(jump_seen.append)

    adapter._publish_status_snapshot(_status_payload())
    next_payload = _status_payload()
    next_payload.update({key: value for key, value in change.items() if key != "tf_ts"})
    next_payload["map_odom_tf"]["tx"] = 2.0
    next_payload["map_odom_tf"]["ts"] = change.get("tf_ts", 124.0)
    if "tf_ts" not in change:
        next_payload["stamp_s"] = 124.0
        next_payload["scan_end_s"] = 124.0
    adapter._publish_status_snapshot(next_payload)

    assert [item["valid"] for item in tf_seen[-2:]] == [False, True]
    assert tf_seen[-2]["reason"] == expected_reason
    assert tf_seen[-2]["reset"] is True
    assert jump_seen[-1]["type"] == "map_frame_jump"
    assert jump_seen[-1]["reason"] == expected_reason
    assert jump_seen[-1]["reset"] is True
    assert not tree.snapshot()["edges"]  # Adapter no longer owns a second TF history.


def test_cpp_slam_status_adapter_reads_cloud_snapshots(tmp_path) -> None:
    status_path = tmp_path / "slam_status.json"
    cloud_dir = tmp_path / "clouds"
    cloud_dir.mkdir()
    (cloud_dir / "map_cloud.bin").write_bytes(
        PointCloud2(
            points=[[1.0, 2.0, 3.0, 0.5], [4.0, 5.0, 6.0, 0.7]],
            ts=124.0,
            frame_id="map",
        ).encode()
    )
    adapter = CppSlamStatusAdapterModule(
        status_snapshot_path=str(status_path),
        cloud_snapshot_dir=str(cloud_dir),
        status_snapshot_interval_s=0.05,
        status_snapshot_stale_after_s=1.0,
    )
    clouds_seen = []
    adapter.map_cloud_frame.subscribe(clouds_seen.append)

    adapter.setup()
    try:
        deadline = time.time() + 1.0
        while time.time() < deadline and not clouds_seen:
            time.sleep(0.02)
    finally:
        adapter.stop()

    assert clouds_seen[-1].frame_id == "map"
    assert clouds_seen[-1].mode == "FULL"
    assert clouds_seen[-1].source == "cpp_slam_status:map_cloud"
    assert clouds_seen[-1].points.shape[0] == 2
    assert clouds_seen[-1].points[0, 0] == 1.0
    assert adapter.health()["message_counts"]["/slam/map_cloud"] >= 1


def test_cpp_slam_status_adapter_reads_lidar_scan_snapshot(tmp_path) -> None:
    status_path = tmp_path / "slam_status.json"
    cloud_dir = tmp_path / "clouds"
    cloud_dir.mkdir()
    (cloud_dir / "lidar_scan.bin").write_bytes(
        PointCloud2(
            points=[[0.1, 0.2, 0.3, 10.0], [1.0, 2.0, 3.0, 20.0]],
            ts=125.0,
            frame_id="livox_frame",
        ).encode()
    )
    adapter = CppSlamStatusAdapterModule(
        status_snapshot_path=str(status_path),
        cloud_snapshot_dir=str(cloud_dir),
        status_snapshot_interval_s=0.05,
        status_snapshot_stale_after_s=1.0,
    )
    scans_seen = []
    adapter.lidar_scan.subscribe(scans_seen.append)

    adapter.setup()
    try:
        deadline = time.time() + 1.0
        while time.time() < deadline and not scans_seen:
            time.sleep(0.02)
    finally:
        adapter.stop()

    assert scans_seen[-1].frame_id == "livox_frame"
    assert scans_seen[-1].num_points == 2
    assert scans_seen[-1].points[0, 0] == pytest.approx(0.1)
    assert adapter.health()["message_counts"]["/lidar/raw_frame"] >= 1


def test_cpp_slam_status_adapter_pairs_registered_scan_with_exact_pose() -> None:
    adapter = CppSlamStatusAdapterModule()
    observations: list[MapObservationFrame] = []
    adapter.map_observation.subscribe(observations.append)
    status = _status_payload()
    status["observation_sequence"] = 9
    status["map_scan_pose"] = {
        "stamp_s": 123.0,
        "frame_id": "map",
        "child_frame_id": "body",
        "pose": {
            "x": 1.1,
            "y": 2.2,
            "z": 0.3,
            "qx": 0.0,
            "qy": 0.0,
            "qz": 0.0,
            "qw": 1.0,
        },
        "sensor_origin": {"x": 1.26, "y": 2.2, "z": 0.42},
    }

    adapter._publish_status_snapshot(status)
    adapter._latest_registered_cloud = PointCloud2(points=[[1.0, 0.0, 0.0]], ts=123.0, frame_id="body")
    adapter._publish_map_observation_if_ready()
    adapter._publish_map_observation_if_ready()

    assert len(observations) == 1
    frame = observations[0]
    assert frame.sequence == 9
    assert frame.sensor_origin.x == pytest.approx(1.26)
    assert frame.sensor_origin.y == pytest.approx(2.2)
    assert frame.sensor_origin.z == pytest.approx(0.42)
    assert frame.to_map_pointcloud2().points[0, :3].tolist() == pytest.approx([2.1, 2.2, 0.3])


def test_cpp_slam_status_adapter_rejects_unpaired_registered_scan() -> None:
    adapter = CppSlamStatusAdapterModule()
    observations: list[MapObservationFrame] = []
    adapter.map_observation.subscribe(observations.append)
    status = _status_payload()
    status["observation_sequence"] = 10
    status["map_scan_pose"] = {
        "stamp_s": 123.0,
        "frame_id": "map",
        "child_frame_id": "body",
        "pose": status["odometry"]["pose"],
        "sensor_origin": {"x": 1.26, "y": 2.2, "z": 0.42},
    }
    adapter._publish_status_snapshot(status)
    adapter._latest_registered_cloud = PointCloud2(points=[[1.0, 0.0, 0.0]], ts=123.1, frame_id="body")

    adapter._publish_map_observation_if_ready()

    assert observations == []


def test_cpp_slam_status_adapter_ignores_diagnostic_tf_time_for_resolved_scan() -> None:
    adapter = CppSlamStatusAdapterModule()
    observations: list[MapObservationFrame] = []
    adapter.map_observation.subscribe(observations.append)
    status = _status_payload()
    status["observation_sequence"] = 10
    status["map_scan_pose"] = {
        "stamp_s": 123.0,
        "frame_id": "map",
        "child_frame_id": "body",
        "pose": status["odometry"]["pose"],
        "sensor_origin": {"x": 1.26, "y": 2.2, "z": 0.42},
    }
    status["map_odom_tf"]["ts"] = 122.9
    adapter._publish_status_snapshot(status)
    adapter._latest_registered_cloud = PointCloud2(
        points=[[1.0, 0.0, 0.0]], ts=123.0, frame_id="body"
    )

    adapter._publish_map_observation_if_ready()

    assert len(observations) == 1


def test_cpp_slam_status_adapter_resolved_scan_does_not_pair_diagnostic_tf() -> None:
    adapter = CppSlamStatusAdapterModule()
    observations: list[MapObservationFrame] = []
    adapter.map_observation.subscribe(observations.append)
    status = _status_payload()
    status["observation_sequence"] = 10
    status["map_scan_pose"] = {
        "stamp_s": 123.0,
        "frame_id": "map",
        "child_frame_id": "body",
        "pose": status["odometry"]["pose"],
        "sensor_origin": {"x": 1.26, "y": 2.2, "z": 0.42},
    }
    status["map_odom_tf"]["ts"] = 122.99991
    adapter._publish_status_snapshot(status)
    adapter._latest_registered_cloud = PointCloud2(
        points=[[1.0, 0.0, 0.0]], ts=123.00009, frame_id="body"
    )

    adapter._publish_map_observation_if_ready()

    assert len(observations) == 1


@pytest.mark.parametrize(
    "pose",
    (
        {"x": 1.0, "y": 2.0, "z": 0.3, "qx": 0.0, "qy": 0.0, "qz": 0.0},
        {
            "x": float("nan"),
            "y": 2.0,
            "z": 0.3,
            "qx": 0.0,
            "qy": 0.0,
            "qz": 0.0,
            "qw": 1.0,
        },
        {"x": 1.0, "y": 2.0, "z": 0.3, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 0.0},
    ),
    ids=("incomplete", "non_finite", "zero_quaternion"),
)
def test_cpp_slam_status_adapter_rejects_malformed_scan_pose(pose) -> None:
    adapter = CppSlamStatusAdapterModule()
    observations: list[MapObservationFrame] = []
    adapter.map_observation.subscribe(observations.append)
    status = _status_payload()
    status["observation_sequence"] = 10
    status["map_scan_pose"] = {
        "stamp_s": 123.0,
        "frame_id": "map",
        "child_frame_id": "body",
        "pose": pose,
        "sensor_origin": {"x": 1.26, "y": 2.2, "z": 0.42},
    }
    adapter._publish_status_snapshot(status)
    adapter._latest_registered_cloud = PointCloud2(
        points=[[1.0, 0.0, 0.0]], ts=123.0, frame_id="body"
    )

    adapter._publish_map_observation_if_ready()

    assert observations == []
    assert adapter.health()["decode_errors"]["map_observation"] == 1


@pytest.mark.parametrize(
    ("updates", "missing"),
    (
        ({}, "qw"),
        ({"tx": float("nan")}, None),
        ({"qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 0.0}, None),
        ({}, "ts"),
    ),
    ids=("incomplete", "non_finite", "zero_quaternion", "defaulted_stamp"),
)
def test_cpp_slam_status_adapter_resolved_scan_does_not_recompute_invalid_tf(
    updates: dict[str, float], missing: str | None
) -> None:
    adapter = CppSlamStatusAdapterModule()
    observations: list[MapObservationFrame] = []
    adapter.map_observation.subscribe(observations.append)
    status = _status_payload()
    status["observation_sequence"] = 10
    status["map_scan_pose"] = {
        "stamp_s": 123.0,
        "frame_id": "map",
        "child_frame_id": "body",
        "pose": status["odometry"]["pose"],
        "sensor_origin": {"x": 1.26, "y": 2.2, "z": 0.42},
    }
    status["map_odom_tf"].update(updates)
    if missing is not None:
        status["map_odom_tf"].pop(missing)
    adapter._publish_status_snapshot(status)
    adapter._latest_registered_cloud = PointCloud2(
        points=[[1.0, 0.0, 0.0]], ts=123.0, frame_id="body"
    )

    adapter._publish_map_observation_if_ready()

    assert len(observations) == 1


def test_cpp_slam_status_adapter_marks_stale_snapshot(tmp_path) -> None:
    path = tmp_path / "slam_status.json"
    adapter = CppSlamStatusAdapterModule(
        status_snapshot_path=str(path),
        status_snapshot_interval_s=0.05,
        status_snapshot_stale_after_s=0.1,
    )
    status_seen = []
    alive_seen = []
    adapter.localization_status.subscribe(status_seen.append)
    adapter.alive.subscribe(alive_seen.append)

    adapter.setup()
    try:
        path.write_text(json.dumps(_status_payload()), encoding="utf-8")
        deadline = time.time() + 1.0
        while time.time() < deadline and not status_seen:
            time.sleep(0.02)
        deadline = time.time() + 1.0
        while time.time() < deadline and status_seen[-1]["state"] != "STALE":
            time.sleep(0.02)
    finally:
        adapter.stop()

    assert status_seen[-1]["state"] == "STALE"
    assert status_seen[-1]["reason"] == "slam_runtime_status_stale"
    assert status_seen[-1]["runtime_instance_id"] == "slam-test-runtime"
    assert status_seen[-1]["observation_sequence"] == 0
    assert status_seen[-1]["map_frame_jump_sequence"] == 0
    assert alive_seen[-1] is False
    assert adapter.health()["status_snapshot_stale"] is True


def test_cpp_slam_status_adapter_marks_rewritten_but_stalled_source_stale(tmp_path) -> None:
    path = tmp_path / "slam_status.json"
    adapter = CppSlamStatusAdapterModule(
        status_snapshot_path=str(path),
        status_snapshot_interval_s=0.05,
        status_snapshot_stale_after_s=0.1,
    )
    status_seen = []
    alive_seen = []
    adapter.localization_status.subscribe(status_seen.append)
    adapter.alive.subscribe(alive_seen.append)
    payload = _status_payload()
    payload["observation_sequence"] = 4
    payload["map_scan_pose"] = {
        "stamp_s": 123.0,
        "frame_id": "map",
        "child_frame_id": "body",
        "pose": payload["odometry"]["pose"],
        "sensor_origin": {"x": 1.26, "y": 2.2, "z": 0.42},
    }

    adapter.setup()
    try:
        path.write_text(json.dumps(payload), encoding="utf-8")
        deadline = time.time() + 1.0
        while time.time() < deadline and not status_seen:
            time.sleep(0.02)

        deadline = time.time() + 1.0
        while time.time() < deadline and status_seen[-1]["state"] != "STALE":
            path.write_text(json.dumps(payload), encoding="utf-8")
            time.sleep(0.06)
        stalled_status = dict(status_seen[-1])

        previous_count = len(status_seen)
        path.write_text(json.dumps(payload), encoding="utf-8")
        deadline = time.time() + 1.0
        while time.time() < deadline and len(status_seen) == previous_count:
            time.sleep(0.02)
        repeated_status = dict(status_seen[-1])

        payload["runtime_instance_id"] = "slam-restarted-runtime"
        previous_count = len(status_seen)
        path.write_text(json.dumps(payload), encoding="utf-8")
        deadline = time.time() + 1.0
        while time.time() < deadline and len(status_seen) == previous_count:
            time.sleep(0.02)
        restarted_without_source_status = dict(status_seen[-1])

        payload["observation_sequence"] = 5
        payload["stamp_s"] = 124.0
        payload["map_scan_pose"]["stamp_s"] = 124.0
        path.write_text(json.dumps(payload), encoding="utf-8")
        deadline = time.time() + 1.0
        while time.time() < deadline and status_seen[-1]["state"] != "TRACKING":
            time.sleep(0.02)
        recovered_status = dict(status_seen[-1])
    finally:
        adapter.stop()

    assert stalled_status["state"] == "STALE"
    assert stalled_status["reason"] == "slam_runtime_source_stale"
    assert stalled_status["alive"] is False
    assert stalled_status["imu_input_hz"] == 0.0
    assert stalled_status["lidar_input_hz"] == 0.0
    assert stalled_status["slam_tick_hz"] == 0.0
    assert stalled_status["processed_scan_hz"] == 0.0
    assert repeated_status["state"] == "STALE"
    assert restarted_without_source_status["state"] == "STALE"
    assert recovered_status["state"] == "TRACKING"
    assert recovered_status["observation_sequence"] == 5
    assert recovered_status["processed_scan_hz"] == 9.8
    assert alive_seen[-1] is True


def test_cpp_slam_status_adapter_is_the_only_status_adapter_name() -> None:
    assert localization_adapter_module("cpp_slam_status") is CppSlamStatusAdapterModule
    assert "native_slam_status" not in list_plugins("localization_adapter")


@pytest.mark.parametrize(
    "adapter_name",
    ("native_slam_status", "native", "native_slam", "slam"),
)
def test_removed_localization_adapter_aliases_fail_closed(adapter_name: str) -> None:
    with pytest.raises(ImportError, match="was removed"):
        localization_adapter_module(adapter_name)

    with pytest.raises(ImportError, match="was removed"):
        slam(
            "native_dds",
            localization_adapter=adapter_name,
        )
def test_slam_stack_can_select_cpp_slam_status_adapter() -> None:
    bp = slam("native_dds", localization_adapter="cpp_slam_status")

    assert bp._entries[0].name == "SlamAdapterModule"
    assert bp._entries[0].module_cls is CppSlamStatusAdapterModule


@pytest.mark.parametrize(
    ("product", "product_variant"),
    (
        ("map", None),
        ("nav", None),
        ("explore", "live"),
        ("explore", "map"),
    ),
)
def test_real_product_host_builders_use_cpp_slam_status_adapter(
    product: str,
    product_variant: str | None,
) -> None:
    config = resolve_product_host_config(
        product,
        "real",
        robot="unitree/go2",
        product_variant=product_variant,
    )
    bp = host_builder(config, product=product)
    slam_entry = next(entry for entry in bp._entries if entry.name == "SlamAdapterModule")

    assert "_selection_kind" not in config
    assert "_env" not in config
    assert config["_endpoint_transport"] == "dds"
    assert config["localization_adapter"] == "cpp_slam_status"
    assert "nav_in_adapter" not in config
    assert "nav_out_adapter" not in config
    assert config["native_navigation_endpoint"] == "lingtu-nav-dds"
    assert slam_entry.module_cls is CppSlamStatusAdapterModule


def test_cpp_slam_status_adapter_adds_map_frame_jump_delta() -> None:
    adapter = CppSlamStatusAdapterModule()
    events = []
    adapter.map_frame_jump_event.subscribe(events.append)

    baseline = _status_payload()
    adapter._publish_status_snapshot(baseline)

    same_pose_jump = json.loads(json.dumps(baseline))
    same_pose_jump["map_frame_jump"] = True
    same_pose_jump["reason"] = "relocalized"
    adapter._publish_status_snapshot(same_pose_jump)

    assert events[-1]["dt_m"] == 0.0
    assert events[-1]["dyaw_deg"] == 0.0
    assert events[-1]["old_xyz"] == [0.1, 0.2, 0.0]
    assert events[-1]["new_xyz"] == [0.1, 0.2, 0.0]

    moved_jump = json.loads(json.dumps(baseline))
    moved_jump["stamp_s"] = 124.0
    moved_jump["map_frame_jump"] = True
    moved_jump["reason"] = "relocalized"
    moved_jump["map_odom_tf"]["tx"] = 1.3
    adapter._publish_status_snapshot(moved_jump)

    assert events[-1]["dt_m"] == 1.2
    assert events[-1]["dyaw_deg"] == 0.0
    assert events[-1]["old_xyz"] == [0.1, 0.2, 0.0]
    assert events[-1]["new_xyz"] == [1.3, 0.2, 0.0]


def test_cpp_slam_status_adapter_resets_observation_cursor_for_new_runtime() -> None:
    adapter = CppSlamStatusAdapterModule()
    observations: list[MapObservationFrame] = []
    adapter.map_observation.subscribe(observations.append)

    first = _status_payload()
    first["observation_sequence"] = 10
    first["map_scan_pose"] = {
        "stamp_s": 123.0,
        "frame_id": "map",
        "child_frame_id": "body",
        "pose": first["odometry"]["pose"],
        "sensor_origin": {"x": 1.26, "y": 2.2, "z": 0.42},
    }
    adapter._latest_registered_cloud = PointCloud2(points=[[1.0, 0.0, 0.0]], ts=123.0, frame_id="body")
    adapter._publish_status_snapshot(first)

    second = json.loads(json.dumps(first))
    second["runtime_instance_id"] = "slam-new-runtime"
    second["source_epoch"] = 2
    second["observation_sequence"] = 1
    second["stamp_s"] = 200.0
    second["map_scan_pose"]["stamp_s"] = 200.0
    second["map_odom_tf"]["ts"] = 200.0
    adapter._latest_registered_cloud = PointCloud2(points=[[2.0, 0.0, 0.0]], ts=200.0, frame_id="body")
    adapter._publish_status_snapshot(second)

    assert [frame.sequence for frame in observations] == [10, 1]
    assert [frame.reset_epoch for frame in observations] == [1, 2]
    assert adapter._last_observation_sequence == 1
    assert adapter._last_observation_runtime_id == "slam-new-runtime"


def test_cpp_slam_status_adapter_recovers_after_same_runtime_source_epoch_reset() -> None:
    adapter = CppSlamStatusAdapterModule(status_snapshot_stale_after_s=0.1)
    statuses: list[dict] = []
    observations: list[MapObservationFrame] = []
    adapter.localization_status.subscribe(statuses.append)
    adapter.map_observation.subscribe(observations.append)

    first = _status_payload()
    first["source_epoch"] = 7
    first["observation_sequence"] = 10
    first["map_scan_pose"] = {
        "stamp_s": 123.0,
        "frame_id": "map",
        "child_frame_id": "body",
        "pose": first["odometry"]["pose"],
        "sensor_origin": {"x": 1.26, "y": 2.2, "z": 0.42},
    }
    adapter._latest_registered_cloud = PointCloud2(
        points=[[1.0, 0.0, 0.0]], ts=123.0, frame_id="body"
    )
    adapter._publish_status_snapshot(first)

    adapter._last_source_progress_monotonic -= 1.0
    adapter._publish_status_snapshot(first)
    assert statuses[-1]["state"] == "STALE"

    recovered = json.loads(json.dumps(first))
    recovered["source_epoch"] = 8
    recovered["observation_sequence"] = 1
    recovered["stamp_s"] = 10.0
    recovered["scan_end_s"] = 10.0
    recovered["map_scan_pose"]["stamp_s"] = 10.0
    recovered["map_odom_tf"]["ts"] = 10.0
    adapter._latest_registered_cloud = PointCloud2(
        points=[[2.0, 0.0, 0.0]], ts=10.0, frame_id="body"
    )
    adapter._publish_status_snapshot(recovered)

    assert statuses[-1]["state"] == "TRACKING"
    assert statuses[-1]["source_epoch"] == 8
    assert statuses[-1]["source_data_stale"] is False
    assert [frame.sequence for frame in observations] == [10, 1]


def test_cpp_slam_status_adapter_rejects_runaway_ltlio_velocity() -> None:
    adapter = CppSlamStatusAdapterModule()
    odometry_seen = []
    status_seen = []
    alive_seen = []
    adapter.odometry.subscribe(odometry_seen.append)
    adapter.localization_status.subscribe(status_seen.append)
    adapter.alive.subscribe(alive_seen.append)

    # C++ ltlio.cpp owns the 3.0 m/s velocity fault gate and reports LOST +
    # ltlio_velocity_out_of_bounds; the adapter forwards that fault without
    # overriding state or publishing odometry.
    payload = _status_payload()
    payload.update(
        {
            "state": "LOST",
            "reason": "ltlio_velocity_out_of_bounds",
            "has_odom": False,
            "confidence": 0.0,
            "localization_quality": 0.0,
            "ltlio_velocity": {
                "x": -58.9,
                "y": 58.1,
                "z": -2804.8,
            },
        }
    )
    adapter._publish_status_snapshot(payload)

    assert odometry_seen == []
    assert status_seen[-1]["state"] == "LOST"
    assert status_seen[-1]["reason"] == "ltlio_velocity_out_of_bounds"
    assert status_seen[-1]["ltlio_speed_mps"] > 2800.0
    assert status_seen[-1]["alive"] is False
    assert status_seen[-1]["has_odom"] is False
    assert alive_seen[-1] is False


def test_cpp_slam_status_adapter_preserves_ltlio_weak_modes() -> None:
    adapter = CppSlamStatusAdapterModule()
    payload = _status_payload()
    payload["ltlio_degeneracy"] = {
        "available": True,
        "detected": True,
        "degenerate_dof_count": 2,
        "condition_number": 12.0,
        "min_eigenvalue": 0.1,
        "max_eigenvalue": 1.2,
        "effective_ratio": 0.5,
        "pos_cov_trace": 0.2,
        "iter_num": 3,
        "converged": True,
        "direction_frame": "imu",
        "rotation_scale_m": 0.5,
        "eigenvalues": [1.0, 0.9, 0.8, 0.1, 0.05, 0.01],
        "principal_directions": [[float(i == j) for i in range(6)] for j in range(6)],
        "categories": ["OBSERVABLE", "PARTIAL", "UNOBSERVABLE", "OBSERVABLE", "PARTIAL", "UNOBSERVABLE"],
        "support_ratios": [1.0, 0.8, 0.0, 0.9, 0.7, 0.1],
        "update_applied": False,
        "guidance": "turn_or_retrace_for_features",
    }
    seen = []
    adapter.localization_status.subscribe(seen.append)
    adapter._publish_status_snapshot(payload)
    diag = seen[-1]["ltlio_degeneracy"]
    assert seen[-1]["degeneracy"] == "SEVERE"
    assert diag["direction_frame"] == "imu"
    assert diag["categories"][2] == "UNOBSERVABLE"
    assert diag["update_applied"] is False


def test_cpp_slam_status_adapter_marks_unavailable_ltlio_diagnostics_unknown() -> None:
    adapter = CppSlamStatusAdapterModule()
    payload = _status_payload()
    payload["ltlio_degeneracy"] = {"available": False, "guidance": "awaiting_lidar_geometry"}
    seen = []
    adapter.localization_status.subscribe(seen.append)
    adapter._publish_status_snapshot(payload)
    assert seen[-1]["degeneracy"] == "UNKNOWN"
    assert seen[-1]["ltlio_degeneracy"]["available"] is False
    assert seen[-1]["ltlio_degeneracy"]["condition_number"] is None
    assert seen[-1]["ltlio_degeneracy"]["eigenvalues"] is None


def test_unavailable_ltlio_diagnostics_override_legacy_degeneracy() -> None:
    from runtime.contracts.localization import degeneracy_level

    assert degeneracy_level({"degeneracy": "NONE", "ltlio_degeneracy": {"available": False}}) == "UNKNOWN"


def _status_payload() -> dict:
    return {
        "schema_version": STATUS_SNAPSHOT_SCHEMA,
        "runtime_instance_id": "slam-test-runtime",
        "source_epoch": 1,
        "source": "cpp_cyclone_slam",
        "backend": "ltlio",
        "mode": "mapping",
        "state": "TRACKING",
        "reason": "tracking",
        "alive": True,
        "has_odom": True,
        "stamp_s": 123.0,
        "confidence": 0.8,
        "localization_quality": 0.7,
        "status_target_hz": 10.0,
        "imu_input_hz": 196.0,
        "lidar_input_hz": 10.0,
        "slam_tick_hz": 50.0,
        "processed_scan_hz": 9.8,
        "observation_sequence": 0,
        "registered_points": 10,
        "map_points": 20,
        "imu_buffer": 3,
        "lidar_buffer": 1,
        "imu_batch": 18,
        "scan_start_s": 122.9,
        "scan_end_s": 123.0,
        "last_imu_s": 123.01,
        "sync_wait_count": 2,
        "imu_rollback_count": 0,
        "lidar_rollback_count": 0,
        "dropped_lidar_frames": 0,
        "dropped_imu_frames": 0,
        "map_loaded": True,
        "map_frame_jump": False,
        "map_frame_jump_sequence": 0,
        "scene_mode": "outdoor",
        "relocalization_refine_backend": "fixed_transform_seed_check",
        "relocalization_refine_iterations": 0,
        "relocalization_refine_inliers": 292,
        "relocalization_refine_input_points": 485,
        "relocalization_refine_evaluated_points": 298,
        "relocalization_min_inliers": 30,
        "relocalization_min_evaluated_points": 100,
        "relocalization_refine_support_ratio": 298 / 485,
        "relocalization_refine_overlap_inlier_ratio": 292 / 298,
        "relocalization_refine_converged": True,
        "relocalization_refine_pos_cov_trace": 0.01,
        "gnss_fusion_health": {
            "enabled": True,
            "alignment_locked": True,
            "last_fix_type": "RTK_FIXED",
            "last_gnss_age_s": 0.2,
            "last_residual_m": 0.03,
            "relock_count": 1,
        },
        "map_odom_tf": {
            "valid": True,
            "frame_id": "map",
            "child_frame_id": "odom",
            "tx": 0.1,
            "ty": 0.2,
            "tz": 0.0,
            "qx": 0.0,
            "qy": 0.0,
            "qz": 0.0,
            "qw": 1.0,
            "ts": 123.0,
        },
        "map_odometry": {
            "frame_id": "map", "child_frame_id": "body",
            "pose": {"x": 1.0, "y": 2.0, "z": 0.3, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0},
            "twist": {"vx": 0.0, "vy": 0.0, "vz": 0.0, "wx": 0.0, "wy": 0.0, "wz": 0.0},
        },
        "odometry": {
            "frame_id": "odom",
            "child_frame_id": "body",
            "pose": {
                "x": 1.0,
                "y": 2.0,
                "z": 0.3,
                "qx": 0.0,
                "qy": 0.0,
                "qz": 0.0,
                "qw": 1.0,
            },
        },
    }


def test_native_map_pose_is_not_recomputed_from_diagnostic_tf() -> None:
    adapter = CppSlamStatusAdapterModule()
    seen = []
    adapter.odometry.subscribe(seen.append)
    payload = _status_payload()
    payload["map_odometry"]["pose"]["x"] = 42.0
    payload["map_odometry"]["twist"]["wz"] = 0.7
    payload["map_odom_tf"]["tx"] = -100.0
    adapter._publish_status_snapshot(payload)
    assert seen[-1].x == 42.0
    assert seen[-1].frame_id == "map"
    assert seen[-1].twist.angular.z == 0.7


def test_missing_native_map_pose_does_not_fall_back_to_raw_odometry() -> None:
    adapter = CppSlamStatusAdapterModule()
    seen = []
    adapter.odometry.subscribe(seen.append)
    payload = _status_payload()
    payload["map_odometry"] = None
    adapter._publish_status_snapshot(payload)
    assert seen == []


@pytest.mark.parametrize("native_distance", [None, 12.5])
def test_native_distance_reaches_gateway_without_map_pose_recount(native_distance) -> None:
    adapter = CppSlamStatusAdapterModule()
    seen = []
    events = []
    gateway = SimpleNamespace(
        _frame_tree=FrameTree(), _state_lock=Lock(), _runtime_cache=LocCache(),
        _blackbox=SimpleNamespace(record=lambda *_: None),
        push_event=events.append, _slam_status_throttle=0,
    )
    adapter.odometry.subscribe(seen.append)
    adapter.odometry.subscribe(lambda odom: handle_odometry(gateway, odom))
    for index, map_x in enumerate([0.0, 0.4, 0.0]):
        payload = _status_payload()
        payload["stamp_s"] += index
        payload["scan_end_s"] += index
        payload["map_odometry"]["pose"]["x"] = map_x
        if native_distance is not None:
            payload["map_odometry"].update(
                session_distance_m=native_distance, session_distance_source="slam_odom",
            )
        adapter._publish_status_snapshot(payload)
        assert seen[-1].session_distance_m == native_distance
        assert type(seen[-1]).from_dict(seen[-1].to_dict()).session_distance_m == native_distance
        assert events[-1]["data"]["session_distance_m"] == native_distance
        assert gateway._runtime_cache._odom["session_distance_m"] == native_distance
        expected_source = "slam_odom" if native_distance is not None else None
        assert events[-1]["data"]["session_distance_source"] == expected_source


# Low confidence with a live odometry stream must keep pose_fresh=True instead of triggering stale-pose fallback.
def test_low_confidence_live_snapshot_keeps_pose_fresh(monkeypatch) -> None:
    from gateway.services.runtime.runtime_status import classify_pose_freshness

    monkeypatch.delenv("LINGTU_SLAM_STATUS_STALE_AFTER_S", raising=False)
    adapter = CppSlamStatusAdapterModule()
    assert adapter._status_snapshot_stale_after_s == pytest.approx(2.0)

    seen: list[dict] = []
    adapter.localization_status.subscribe(seen.append)

    payload = _status_payload()
    payload["confidence"] = 0.25
    payload["localization_quality"] = 0.25
    adapter._publish_status_snapshot(payload)

    assert seen[-1]["pose_fresh"] is True
    assert seen[-1]["odom_age_ms"] == 0.0
    assert classify_pose_freshness(seen[-1]) == (True, "fresh")

    # Faulted/lost snapshot explicitly marks pose_fresh=False.
    lost_payload = _status_payload()
    lost_payload["stamp_s"] = 124.0
    lost_payload["scan_end_s"] = 124.0
    lost_payload["state"] = "LOST"
    adapter._publish_status_snapshot(lost_payload)
    assert seen[-1]["pose_fresh"] is False
    assert classify_pose_freshness(seen[-1]) == (False, "lost")


# Unchanged status snapshots and identical-byte rewrites skip redundant json.loads while updates propagate immediately.
def test_status_poll_skips_unchanged(tmp_path, monkeypatch) -> None:
    import os

    import localization.adapters.status as status_mod

    path = tmp_path / "slam_status.json"
    first = _status_payload()
    first["observation_sequence"] = 1
    path.write_text(json.dumps(first), encoding="utf-8")

    parse_calls = 0
    real_loads = status_mod.json.loads

    def counted_loads(data, *args, **kwargs):
        nonlocal parse_calls
        parse_calls += 1
        return real_loads(data, *args, **kwargs)

    monkeypatch.setattr(status_mod.json, "loads", counted_loads)
    adapter = CppSlamStatusAdapterModule(status_snapshot_path=str(path))
    statuses: list[dict] = []
    adapter.localization_status.subscribe(statuses.append)

    assert adapter._poll_status_snapshot() is True
    assert parse_calls == 1
    assert len(statuses) == 1

    # Repeated polls on unchanged file skip file read and json.loads completely.
    for _ in range(10):
        assert adapter._poll_status_snapshot() is False
    assert parse_calls == 1
    assert len(statuses) == 1

    # Touching mtime with identical bytes also skips json.loads.
    st = os.stat(path)
    os.utime(path, ns=(st.st_atime_ns, st.st_mtime_ns + 1_000_000))
    assert adapter._poll_status_snapshot() is False
    assert parse_calls == 1

    # Updating payload content propagates immediately.
    second = _status_payload()
    second["observation_sequence"] = 2
    second["stamp_s"] = 124.0
    second["scan_end_s"] = 124.0
    path.write_text(json.dumps(second), encoding="utf-8")
    os.utime(path, ns=(st.st_atime_ns, st.st_mtime_ns + 2_000_000))
    assert adapter._poll_status_snapshot() is True
    assert parse_calls == 2
    assert len(statuses) == 2
    assert statuses[-1]["observation_sequence"] == 2


# Same-mtime updates that change size or inode (atomic rename) still trigger an immediate reload.
def test_status_poll_same_mtime_update(tmp_path) -> None:
    import os

    path = tmp_path / "slam_status.json"
    first = _status_payload()
    first["observation_sequence"] = 1
    path.write_text(json.dumps(first), encoding="utf-8")
    fixed_ns = os.stat(path).st_mtime_ns

    adapter = CppSlamStatusAdapterModule(status_snapshot_path=str(path))
    statuses: list[dict] = []
    adapter.localization_status.subscribe(statuses.append)
    assert adapter._poll_status_snapshot() is True
    assert statuses[-1]["observation_sequence"] == 1

    # Same mtime_ns + different file size (in-place overwrite) reloads immediately.
    second = _status_payload()
    second["observation_sequence"] = 2000
    second["stamp_s"] = 124.0
    second["scan_end_s"] = 124.0
    path.write_text(json.dumps(second), encoding="utf-8")
    os.utime(path, ns=(fixed_ns, fixed_ns))
    assert adapter._poll_status_snapshot() is True
    assert statuses[-1]["observation_sequence"] == 2000

    # Same mtime_ns + identical size via atomic rename (new inode) reloads immediately.
    third = _status_payload()
    third["observation_sequence"] = 3000
    third["stamp_s"] = 125.0
    third["scan_end_s"] = 125.0
    tmp_file = tmp_path / "slam_status.json.tmp"
    tmp_file.write_text(json.dumps(third), encoding="utf-8")
    os.utime(tmp_file, ns=(fixed_ns, fixed_ns))
    os.replace(tmp_file, path)
    os.utime(path, ns=(fixed_ns, fixed_ns))
    assert adapter._poll_status_snapshot() is True
    assert statuses[-1]["observation_sequence"] == 3000


# Unchanged cloud snapshots skip redundant PointCloud2.decode while same-mtime replacements reload.
def test_cloud_poll_skips_unchanged(tmp_path, monkeypatch) -> None:
    import os

    cloud_path = tmp_path / "map_cloud.bin"
    c1 = PointCloud2(points=[[1.0, 2.0, 3.0]], frame_id="map", ts=10.0)
    cloud_path.write_bytes(c1.encode())
    fixed_ns = os.stat(cloud_path).st_mtime_ns

    decode_calls = 0
    real_decode = PointCloud2.decode

    def counted_decode(raw: bytes) -> PointCloud2:
        nonlocal decode_calls
        decode_calls += 1
        return real_decode(raw)

    monkeypatch.setattr(PointCloud2, "decode", classmethod(lambda cls, raw: counted_decode(raw)))
    adapter = CppSlamStatusAdapterModule(cloud_snapshot_dir=str(tmp_path))
    frames = []
    adapter.map_cloud_frame.subscribe(frames.append)

    adapter._poll_cloud_snapshots()
    assert decode_calls == 1
    assert len(frames) == 1

    for _ in range(5):
        adapter._poll_cloud_snapshots()
    assert decode_calls == 1
    assert len(frames) == 1

    # Atomic replace with same mtime_ns (new inode) reloads immediately.
    c2 = PointCloud2(points=[[4.0, 5.0, 6.0]], frame_id="map", ts=11.0)
    tmp_cloud = tmp_path / "map_cloud.bin.tmp"
    tmp_cloud.write_bytes(c2.encode())
    os.utime(tmp_cloud, ns=(fixed_ns, fixed_ns))
    os.replace(tmp_cloud, cloud_path)
    os.utime(cloud_path, ns=(fixed_ns, fixed_ns))

    adapter._poll_cloud_snapshots()
    assert decode_calls == 2
    assert len(frames) == 2
    assert frames[-1].points[0, 0] == pytest.approx(4.0)

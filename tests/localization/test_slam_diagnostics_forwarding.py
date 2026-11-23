from __future__ import annotations

import pytest

from localization.adapters.status import CppSlamStatusAdapterModule
from runtime.contracts.messages import validate_message


def _payload() -> dict:
    return {
        "runtime_instance_id": "slam-diag-test",
        "source_epoch": 1,
        "state": "TRACKING",
        "reason": "tracking",
        "alive": True,
        "has_odom": False,
        "stamp_s": 10.0,
        "confidence": 0.8,
        "localization_quality": 0.75,
        "observation_sequence": 1,
        "scan_end_s": 10.0,
        "ltlio_degeneracy": {
            "detected": True,
            "degenerate_dof_count": 2,
            "condition_number": 42000.0,
            "min_eigenvalue": 0.25,
            "max_eigenvalue": 10500.0,
            "effective_ratio": 2.0 / 3.0,
            "pos_cov_trace": 0.004,
            "iter_num": 4,
            "converged": True,
        },
        "ltlio_lidar_update": {
            "attempted": True,
            "accepted": False,
            "attempt_sequence": 9,
            "rejection_reason": "candidate_translation_limit_exceeded",
            "previous_rejection_reason": "no_valid_measurement",
            "consecutive_rejections": 2,
            "downsampled_points": 1832,
            "effective_points": 417,
            "candidate": {
                "translation_m": 0.72,
                "rotation_rad": 0.03,
                "velocity_mps": 0.91,
                "velocity_delta_mps": 0.12,
            },
            "thresholds": {
                "max_translation_m": 0.5,
                "max_rotation_rad": 0.35,
                "max_velocity_mps": 3.0,
                "max_velocity_delta_mps": 1.0,
            },
            "information_ldlt": {
                "evaluated": False,
                "decomposition_success": False,
                "positive": False,
            },
            "candidate_covariance": {
                "evaluated": False,
                "finite": False,
                "positive_diagonal": False,
            },
            "posterior_covariance": {
                "evaluated": False,
                "finite": False,
                "positive_diagonal": False,
            },
        },
    }


def test_cpp_slam_adapter_forwards_ltlio_degeneracy_metrics() -> None:
    adapter = CppSlamStatusAdapterModule()
    statuses: list[dict] = []
    adapter.localization_status.subscribe(statuses.append)

    adapter._publish_status_snapshot(_payload())

    status = statuses[-1]
    assert status["degeneracy"] == "SEVERE"
    assert validate_message("localization_status", status) == []
    assert status["degeneracy_detected"] is True
    assert status["degenerate_dof_count"] == 2
    assert status["condition_number"] == 42000.0
    assert status["min_eigenvalue"] == 0.25
    assert status["max_eigenvalue"] == 10500.0
    assert status["effective_ratio"] == 2.0 / 3.0
    assert status["pos_cov_trace"] == 0.004
    assert status["ieskf_iter_num"] == 4
    assert status["ieskf_converged"] is True
    assert status["ltlio_degeneracy"]["detected"] is True


@pytest.mark.parametrize(
    ("mode", "active", "phase", "entries", "exits"),
    [("auto", True, "cruising", 1, 0), ("auto", False, "idle", 1, 1),
     ("off", False, "idle", 0, 0)],
)
def test_cpp_slam_adapter_forwards_elevator_status(
    mode: str, active: bool, phase: str, entries: int, exits: int,
) -> None:
    adapter = CppSlamStatusAdapterModule()
    statuses: list[dict] = []
    adapter.localization_status.subscribe(statuses.append)
    payload = _payload()
    elevator = {
        "mode": mode, "active": active, "phase": phase,
        "height_m": 3.5, "velocity_mps": 0.6 if active else 0.0,
        "acceleration_mps2": 0.0, "range_quantile_m": 1.8,
        "velocity_variance": None, "entries": entries, "exits": exits,
    }
    payload["elevator"] = elevator

    adapter._publish_status_snapshot(payload)

    assert statuses[-1]["elevator"] == elevator
    assert statuses[-1]["elevator"] is not elevator


def test_cpp_slam_adapter_does_not_invent_elevator_status() -> None:
    adapter = CppSlamStatusAdapterModule()
    statuses: list[dict] = []
    adapter.localization_status.subscribe(statuses.append)
    adapter._publish_status_snapshot(_payload())
    assert "elevator" not in statuses[-1]


def test_cpp_slam_adapter_does_not_invent_metrics_when_block_is_missing() -> None:
    adapter = CppSlamStatusAdapterModule()
    statuses: list[dict] = []
    adapter.localization_status.subscribe(statuses.append)
    payload = _payload()
    payload.pop("ltlio_degeneracy")

    adapter._publish_status_snapshot(payload)

    status = statuses[-1]
    assert status["ltlio_degeneracy"] is None
    assert status["degeneracy"] == "UNKNOWN"
    assert "degeneracy_detected" not in status
    assert "condition_number" not in status


def test_cpp_slam_adapter_forwards_ltlio_lidar_update_diagnostics_unchanged() -> None:
    adapter = CppSlamStatusAdapterModule()
    statuses: list[dict] = []
    adapter.localization_status.subscribe(statuses.append)
    payload = _payload()

    adapter._publish_status_snapshot(payload)

    assert statuses[-1]["reason"] == "tracking"
    assert statuses[-1]["ltlio_lidar_update"] == payload["ltlio_lidar_update"]


def test_ltlio_degeneracy_reaches_gateway_sse_and_rest_without_semantic_policy() -> None:
    from gateway.gateway_module import GatewayModule
    from gateway.schemas import LocalizationStatusResponse
    from gateway.services.runtime_status import build_localization_status
    from gateway.services.sse import subscribe

    adapter = CppSlamStatusAdapterModule()
    gateway = GatewayModule()
    events = subscribe(gateway)
    adapter.localization_status.subscribe(gateway._on_localization_status)

    adapter._publish_status_snapshot(_payload())

    event = events.get_nowait()
    assert event["type"] == "slam_diag"
    assert event["data"]["degeneracy_detected"] is True
    assert event["data"]["min_eigenvalue"] == 0.25
    assert event["data"]["max_eigenvalue"] == 10500.0
    assert event["data"]["degeneracy"] == "SEVERE"

    payload = build_localization_status(gateway)
    model = LocalizationStatusResponse.model_validate(payload)
    assert model.degeneracy_detected is True
    assert model.min_eigenvalue == 0.25
    assert model.max_eigenvalue == 10500.0
    assert model.degeneracy == "SEVERE"


def test_cpp_slam_adapter_removes_dead_ports_and_skips_unsubscribed_cloud_snapshots(
    tmp_path,
) -> None:
    from runtime.msgs.sensor import PointCloud2

    cloud = PointCloud2(points=[[1.0, 2.0, 3.0]], frame_id="map", ts=12.5).encode()
    for filename in (
        "map_cloud.bin",
        "registered_cloud.bin",
        "lidar_scan.bin",
        "saved_map_cloud.bin",
    ):
        (tmp_path / filename).write_bytes(cloud)

    adapter = CppSlamStatusAdapterModule(cloud_snapshot_dir=str(tmp_path))
    assert "imu" not in adapter.ports_out
    assert "saved_map" not in adapter.ports_out
    assert "visual_odom" not in adapter.ports_in
    assert "gnss_odom" not in adapter.ports_in

    adapter._poll_cloud_snapshots()
    assert adapter.health()["message_counts"] == {}
    assert adapter._cloud_snapshot_mtime_ns == {}

    frames = []
    adapter.map_cloud_frame.subscribe(frames.append)
    adapter._poll_cloud_snapshots()
    assert len(frames) == 1
    assert "map_cloud.bin" in adapter._cloud_snapshot_mtime_ns
    assert "registered_cloud.bin" not in adapter._cloud_snapshot_mtime_ns
    assert "saved_map_cloud.bin" not in adapter._cloud_snapshot_mtime_ns

    observations = []
    adapter.map_observation.subscribe(observations.append)
    adapter._poll_cloud_snapshots()
    assert "registered_cloud.bin" in adapter._cloud_snapshot_mtime_ns
    assert adapter._latest_registered_cloud is not None


def test_cpp_slam_adapter_aligns_capabilities_with_runtime_policy() -> None:
    from runtime.runtime_policy import backend_capability_defaults

    adapter = CppSlamStatusAdapterModule(backend_profile="native_dds")
    statuses: list[dict] = []
    adapter.localization_status.subscribe(statuses.append)

    adapter._publish_status_snapshot(_payload())

    expected = backend_capability_defaults("native_dds")
    assert statuses[-1]["restart_recovery_supported"] is expected["restart_recovery_supported"]
    assert statuses[-1]["restart_recovery_supported"] is True
    assert statuses[-1]["map_save_supported"] is expected["map_save_supported"]
    assert statuses[-1]["map_save_source"] == expected["map_save_source"]


def test_cpp_slam_adapter_defers_velocity_faults_to_native_slam() -> None:
    adapter = CppSlamStatusAdapterModule()
    statuses: list[dict] = []
    odometry_seen = []
    adapter.localization_status.subscribe(statuses.append)
    adapter.odometry.subscribe(odometry_seen.append)

    high_speed_tracking = _payload()
    high_speed_tracking["ltlio_velocity"] = {"x": 6.0, "y": 0.0, "z": 0.0}
    adapter._publish_status_snapshot(high_speed_tracking)
    assert statuses[-1]["state"] == "TRACKING"
    assert statuses[-1]["reason"] == "tracking"
    assert statuses[-1]["ltlio_speed_mps"] == pytest.approx(6.0)
    assert "max_reasonable_speed_mps" not in statuses[-1]

    native_fault = _payload()
    native_fault.update(
        {
            "observation_sequence": 2,
            "stamp_s": 11.0,
            "scan_end_s": 11.0,
            "state": "LOST",
            "reason": "ltlio_velocity_out_of_bounds",
            "alive": False,
            "has_odom": False,
            "confidence": 0.0,
            "localization_quality": 0.0,
            "ltlio_velocity": {"x": 4.0, "y": 0.0, "z": 0.0},
        }
    )
    adapter._publish_status_snapshot(native_fault)
    assert odometry_seen == []
    assert statuses[-1]["state"] == "LOST"
    assert statuses[-1]["reason"] == "ltlio_velocity_out_of_bounds"
    assert statuses[-1]["alive"] is False
    assert statuses[-1]["ltlio_speed_mps"] == pytest.approx(4.0)


def test_cpp_slam_adapter_staleness_uses_monotonic_clock(monkeypatch) -> None:
    import localization.adapters.status as status_mod

    clock = {"mono": 100.0, "wall": 1000.0}
    monkeypatch.setattr(status_mod.time, "monotonic", lambda: clock["mono"])
    monkeypatch.setattr(status_mod.time, "time", lambda: clock["wall"])

    adapter = CppSlamStatusAdapterModule(status_snapshot_stale_after_s=0.5)
    statuses: list[dict] = []
    adapter.localization_status.subscribe(statuses.append)
    adapter._publish_status_snapshot(_payload())

    # Jumping wall clock forward must not trigger staleness while monotonic clock is fresh.
    clock["wall"] += 60.0
    clock["mono"] += 0.05
    adapter._publish_stale_if_needed()
    assert len(statuses) == 1
    assert adapter.health()["status_snapshot_stale"] is False
    assert adapter.health()["status_snapshot_age_s"] == pytest.approx(0.05)

    clock["mono"] += 0.55
    adapter._publish_stale_if_needed()
    assert len(statuses) == 2
    assert statuses[-1]["state"] == "STALE"
    assert statuses[-1]["status_snapshot_age_s"] == pytest.approx(0.6)


def test_cpp_slam_adapter_resets_observation_cursor_on_same_epoch_runtime_restart() -> None:
    from runtime.msgs.sensor import PointCloud2

    adapter = CppSlamStatusAdapterModule()
    observations = []
    adapter.map_observation.subscribe(observations.append)

    def _obs_payload(runtime_id: str, sequence: int, stamp_s: float) -> dict:
        payload = _payload()
        payload.update(
            {
                "runtime_instance_id": runtime_id,
                "source_epoch": 1,
                "observation_sequence": sequence,
                "stamp_s": stamp_s,
                "scan_end_s": stamp_s,
                "map_scan_pose": {
                    "stamp_s": stamp_s,
                    "frame_id": "map",
                    "child_frame_id": "body",
                    "pose": {
                        "x": 1.0,
                        "y": 2.0,
                        "z": 0.0,
                        "qx": 0.0,
                        "qy": 0.0,
                        "qz": 0.0,
                        "qw": 1.0,
                    },
                    "sensor_origin": {"x": 1.0, "y": 2.0, "z": 0.2},
                },
            }
        )
        return payload

    adapter._latest_registered_cloud = PointCloud2(points=[[1.0, 0.0, 0.0]], ts=10.0, frame_id="body")
    adapter._publish_status_snapshot(_obs_payload("slam-a", 10, 10.0))

    adapter._latest_registered_cloud = PointCloud2(points=[[2.0, 0.0, 0.0]], ts=11.0, frame_id="body")
    adapter._publish_status_snapshot(_obs_payload("slam-b", 1, 11.0))

    assert [obs.sequence for obs in observations] == [10, 1]
    assert adapter._last_observation_runtime_id == "slam-b"
    assert adapter._last_observation_sequence == 1


def test_slam_stack_omits_dead_endpoint_contract_kwarg() -> None:
    from lingtu.assembly.host.stacks.localization import slam

    bp = slam(
        "native_dds",
        localization_adapter="cpp_slam_status",
        endpoint_contract="field_dds_v1",
    )
    assert bp._entries[0].config == {"backend_profile": "native_dds"}

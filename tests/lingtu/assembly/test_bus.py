from __future__ import annotations

import struct
import time
from unittest.mock import Mock

import pytest

import lingtu.assembly.host.native_state_bridge as host_bus_module
from lingtu.assembly.host.native_state_bridge import HostBus
from nav.adapters.native.abi import NativeCommandClientError


def _grid(
    *,
    width: int = 0,
    height: int = 0,
    values: bytes = b"",
) -> dict[str, object]:
    return {
        "width": width,
        "height": height,
        "resolution": 0.1,
        "origin": {
            "x": 0.0,
            "y": 0.0,
            "z": 0.0,
            "qx": 0.0,
            "qy": 0.0,
            "qz": 0.0,
            "qw": 1.0,
        },
        "cell_count": width * height,
        "values_f32": values,
    }


def _map_scene_payload(
    timestamp_s: float,
    *,
    generation: int = 5,
) -> dict[str, object]:
    return {
        "timestamp_s": timestamp_s,
        "frame_id": "map",
        "producer_boot_id": "mapd-boot",
        "receive_sequence": 7,
        "reset_epoch": 3,
        "observation_sequence": 11,
        "generation": generation,
        "live": True,
        "sensor_pose": {
            "x": 1.0,
            "y": 2.0,
            "z": 0.5,
            "qx": 0.0,
            "qy": 0.0,
            "qz": 0.0,
            "qw": 1.0,
        },
        "payload_bytes": 36,
        "clouds": {
            "live": {
                "point_count": 1,
                "points_xyzi_f32": struct.pack("<4f", 1.0, 2.0, 3.0, 4.0),
            },
            "voxel": {"point_count": 0, "points_xyzi_f32": b""},
            "accumulated": {"point_count": 0, "points_xyzi_f32": b""},
        },
        "grids": {
            "occupancy": _grid(
                width=2,
                height=1,
                values=struct.pack("<2f", 0.25, 0.75),
            ),
            "elevation": _grid(),
            "esdf": _grid(),
            "surface_projection": _grid(width=3, height=1, values=struct.pack("<3f", -1, 0, 100)),
            "ground_height": _grid(width=2, height=1, values=struct.pack("<2f", 0.1, 0.2)),
            "ground_roughness": _grid(width=2, height=1, values=struct.pack("<2f", 0.01, 0.02)),
            "ground_support": _grid(width=2, height=1, values=struct.pack("<2f", 3, 4)),
        },
    }


def _map_scene_health(
    timestamp_s: float,
    *,
    generation: int = 5,
    capacity_rejections: int = 0,
) -> dict[str, object]:
    return {
        "received_samples": 1,
        "valid_samples": 1,
        "stale_samples": 0,
        "invalid_samples": 0,
        "capacity_rejections": capacity_rejections,
        "replaced_samples": 0,
        "consumer_buffer_retries": 1,
        "last_receive_sequence": 7,
        "last_generation": generation,
        "last_sample_timestamp_s": timestamp_s,
        "pending": False,
        "last_error": "",
        "state_received_samples": 1,
        "state_valid_samples": 1,
        "state_stale_samples": 0,
        "state_invalid_samples": 0,
        "state_timestamp_s": timestamp_s,
        "state_producer_boot_id": "mapd-boot",
        "state_received": True,
        "state_running": True,
        "state_live": True,
        "state_required_publications_ready": True,
        "state_current_generation_published": True,
        "state_capacity_limited": False,
        "state_reset_epoch": 3,
        "state_observation_sequence": 11,
        "state_generation": generation,
        "state_scene_published_generation": generation,
        "state_error": "",
    }


def test_host_bus_projects_native_navigation_state() -> None:
    bus = HostBus(poll_period_s=0.01)
    observed = []
    bus.navigation_state._add_callback(observed.append)

    class Session:
        def read_navigation_state(self):
            bus._stop_event.set()
            return {
                "timestamp_s": 42.0,
                "frame_id": "map",
                "boot_id": "navd-boot",
                "sequence": 8,
                "control_mode": 1,
                "lifecycle_state": 2,
                "active_task_id": "navigation-task-7",
                "active_request_id": "goal-7",
                "goal_epoch": 7,
                "map_id": "site-a",
                "map_content_epoch": 3,
                "planning_state": 2,
                "execution_state": 1,
                "recovery_state": 0,
                "progress": 0.25,
                "authority": "autonomy",
                "hold_reason": "",
                "failure_code": "",
            }

        def take_navigation_goal_status(self):
            return None

        def take_global_path(self):
            return None

        def take_local_path(self):
            return None

    bus._session = Session()
    bus._poll()

    assert len(observed) == 1
    assert observed[0].boot_id == "navd-boot"
    assert observed[0].sequence == 8
    assert observed[0].active_task_id == "navigation-task-7"
    assert observed[0].to_dict()["lifecycle_state_name"] == "EXECUTING"
    assert bus.startup_readiness() == "not_running"


def test_host_bus_publishes_ordered_navigation_goal_status() -> None:
    bus = HostBus()
    observed = []
    bus.navigation_goal_status._add_callback(observed.append)
    pending = [
        {
            "timestamp_s": 43.0,
            "frame_id": "map",
            "boot_id": "navd-boot",
            "sequence": 1,
            "task_id": "navigation-task-7",
            "request_id": "goal-7",
            "state": 1,
            "goal_epoch": 7,
            "reason": "planning",
        },
        {
            "timestamp_s": 43.1,
            "frame_id": "map",
            "boot_id": "navd-boot",
            "sequence": 1,
            "task_id": "navigation-task-7",
            "request_id": "goal-7",
            "state": 3,
            "goal_epoch": 7,
            "reason": "duplicate",
        },
        {
            "timestamp_s": 44.0,
            "frame_id": "map",
            "boot_id": "navd-boot",
            "sequence": 2,
            "task_id": "navigation-task-7",
            "request_id": "goal-7",
            "state": 4,
            "goal_epoch": 7,
            "reason": "goal_reached",
        },
    ]

    class Session:
        def take_navigation_goal_status(self):
            return pending.pop(0) if pending else None

    bus._session = Session()
    bus._drain_navigation_goal_status()

    assert [status.sequence for status in observed] == [1, 2]
    assert observed[-1].terminal is True
    assert observed[-1].to_dict()["state_name"] == "REACHED"


def test_host_bus_projects_ordered_native_inspection_task_events() -> None:
    bus = HostBus(require_inspection_task_events=True)
    observed = []
    bus.inspection_task_event._add_callback(observed.append)
    pending = [
        {
            "timestamp_s": 45.0,
            "frame_id": "map",
            "boot_id": "navd-boot",
            "event_sequence": 1,
            "kind": 1,
            "task_id": "inspection-task-7",
            "request_id": "inspection-start-7",
            "state": 2,
            "map_id": "field-map",
            "map_content_epoch": 3,
            "route_id": "route-a",
            "route_revision": 7,
            "point_index": 0,
            "point_count": 2,
            "loop_index": 0,
            "retry_count": 0,
            "point_id": "dock",
            "action": "capture:overview",
            "action_request_id": "",
            "evidence_id": "",
            "reason": "planning_route",
        },
        {
            "timestamp_s": 45.1,
            "frame_id": "map",
            "boot_id": "navd-boot",
            "event_sequence": 1,
            "kind": 2,
            "task_id": "inspection-task-7",
            "request_id": "inspection-start-7",
            "state": 9,
            "map_id": "field-map",
            "map_content_epoch": 3,
            "route_id": "route-a",
            "route_revision": 7,
            "point_index": 0,
            "point_count": 2,
            "loop_index": 0,
            "retry_count": 0,
            "point_id": "dock",
            "action": "capture:overview",
            "action_request_id": "",
            "evidence_id": "",
            "reason": "duplicate_must_not_replace_truth",
        },
    ]

    class Session:
        def take_inspection_task_event(self):
            return pending.pop(0) if pending else None

    bus._session = Session()
    bus._inspection_task_events_enabled = True
    bus._drain_inspection_task_events()

    assert len(observed) == 1
    assert observed[0].task_id == "inspection-task-7"
    assert observed[0].state_name == "PLANNING"
    assert observed[0].terminal is False


def test_host_bus_projects_ordered_native_exploration_run_events() -> None:
    bus = HostBus(require_exploration_run_events=True)
    observed = []
    bus.exploration_run_event._add_callback(observed.append)
    pending = [
        {
            "timestamp_s": 46.0,
            "frame_id": "map",
            "boot_id": "explore-boot",
            "event_sequence": 1,
            "kind": 1,
            "exploration_run_id": "01K1M9S4FX27T8XMY6QJNBAV3W",
            "start_request_id": "01K1M9S4FX27T8XMY6QJNBAV3X",
            "command_request_id": "01K1M9S4FX27T8XMY6QJNBAV3X",
            "product_session_id": "product-session-7",
            "state": 1,
            "route": "live",
            "map_id": "",
            "map_content_epoch": 0,
            "reason": "start_admitted",
            "motion_stop_confirmed": False,
            "motion_stop_reason": "",
        },
        {
            "timestamp_s": 46.1,
            "frame_id": "map",
            "boot_id": "explore-boot",
            "event_sequence": 1,
            "kind": 2,
            "exploration_run_id": "01K1M9S4FX27T8XMY6QJNBAV3W",
            "start_request_id": "01K1M9S4FX27T8XMY6QJNBAV3X",
            "command_request_id": "01K1M9S4FX27T8XMY6QJNBAV3Y",
            "product_session_id": "product-session-7",
            "state": 8,
            "route": "live",
            "map_id": "",
            "map_content_epoch": 0,
            "reason": "duplicate_must_not_replace_truth",
            "motion_stop_confirmed": True,
            "motion_stop_reason": "zero_output_and_odometry_still",
        },
    ]

    class Session:
        def take_exploration_run_event(self):
            return pending.pop(0) if pending else None

    bus._session = Session()
    bus._exploration_run_events_enabled = True
    bus._drain_exploration_run_events()

    assert len(observed) == 1
    assert observed[0].exploration_run_id == "01K1M9S4FX27T8XMY6QJNBAV3W"
    assert observed[0].state_name == "ADMITTED"
    assert observed[0].terminal is False
    assert bus.health()["exploration_run_events"] == {
        "required": True,
        "enabled": True,
        "received": 1,
        "cursors": {"explore-boot": 1},
        "discarded": 1,
        "error": "",
    }


def test_host_bus_setup_enables_configured_streams(monkeypatch) -> None:
    class Session:
        def __init__(self) -> None:
            self.checked_open = False

        def require_open(self) -> None:
            self.checked_open = True

    session = Session()
    monkeypatch.setattr(host_bus_module, "get_native_command_session", lambda **_: session)

    bus = HostBus(require_exploration_run_events=True, require_map_scene=True)
    bus.setup()
    assert session.checked_open is True
    assert bus._map_scene_enabled is True
    assert bus._traversability_enabled is True
    assert bus._joint_state_enabled is True
    assert bus._exploration_run_events_enabled is True


def test_host_bus_projects_native_global_and_local_paths() -> None:
    bus = HostBus()
    global_paths = []
    local_paths = []
    bus.global_path._add_callback(global_paths.append)
    bus.local_path._add_callback(local_paths.append)

    class Session:
        def take_global_path(self):
            return {
                "timestamp_s": 50.0,
                "frame_id": "map",
                "receive_sequence": 1,
                "points": [
                    {"x": 1.0, "y": 2.0, "z": 0.1},
                    {"x": 3.0, "y": 4.0, "z": 0.2},
                ],
            }

        def take_local_path(self):
            return {
                "timestamp_s": 50.1,
                "frame_id": "map",
                "receive_sequence": 2,
                "points": [{"x": 0.2, "y": 0.3, "z": 0.0}],
            }

    bus._session = Session()
    bus._poll_paths()

    assert len(global_paths) == 1
    assert len(global_paths[0].poses) == 2
    assert global_paths[0].poses[1].z == 0.2
    assert len(local_paths) == 1
    assert local_paths[0].poses[0].x == 0.2


def test_host_bus_projects_map_scene_only_after_aligned_mapd_state() -> None:
    timestamp_s = time.time()
    bus = HostBus(require_map_scene=True, map_scene_max_age_s=30.0)
    observed = []
    bus.map_scene._add_callback(observed.append)

    class Session:
        def take_map_scene(self):
            return _map_scene_payload(timestamp_s)

        def read_map_scene_health(self):
            return _map_scene_health(timestamp_s)

    bus._session = Session()
    bus._map_scene_enabled = True
    bus._poll_map_scene()

    assert bus.map_readiness() is None
    assert len(observed) == 1
    assert observed[0].source == "mapd"
    assert observed[0].sequence == 7
    assert {layer["id"] for layer in observed[0].layers} == {
        "maps.live_cloud", "maps.voxel_cloud", "maps.accumulated_cloud",
        "maps.occupancy", "maps.elevation", "maps.esdf",
    }
    assert observed[0].layers[0]["point_count"] == 1
    occupancy = next(
        layer
        for layer in observed[0].layers
        if layer["id"] == "maps.occupancy"
    )
    assert occupancy["grid"].shape == (1, 2)
    health = bus.health()["map_scene"]
    assert health["cursor"] == ["mapd-boot", 7]
    assert health["generation"] == 5
    assert health["native"]["consumer_buffer_retries"] == 1


@pytest.mark.parametrize("scene_generation", [4, 6])
@pytest.mark.parametrize("env", ["real", "sim"])
def test_host_bus_map_readiness_accepts_fresh_async_scene_but_rejects_capacity(scene_generation, env) -> None:
    timestamp_s = time.time()
    bus = HostBus(env=env, require_map_scene=True, map_scene_max_age_s=2.0)

    class Session:
        def __init__(self):
            self.capacity_rejections = 0

        def take_map_scene(self):
            payload = _map_scene_payload(timestamp_s, generation=scene_generation)
            payload["observation_sequence"] = 10 if scene_generation == 4 else 12
            return payload

        def read_map_scene_health(self):
            return _map_scene_health(
                timestamp_s,
                generation=5,
                capacity_rejections=self.capacity_rejections,
            )

    session = Session()
    bus._session = session
    bus._map_scene_enabled = True
    bus._poll_map_scene()

    assert bus.map_readiness() is None

    bus._scene_received_monotonic -= 3
    assert bus.map_readiness() == "map_scene_stale"
    bus._scene_received_monotonic = time.monotonic()
    bus._map_health["state_reset_epoch"] = 4
    assert bus.map_readiness() == "map_scene_epoch_mismatch"
    bus._map_health["state_reset_epoch"] = 3
    bus._map_health["state_producer_boot_id"] = "other-boot"
    assert bus.map_readiness() == "map_scene_boot_mismatch"
    bus._map_health["state_producer_boot_id"] = "mapd-boot"
    bus._map_health["state_current_generation_published"] = False
    assert bus.map_readiness() == "mapd_current_generation_pending"
    bus._map_health["state_current_generation_published"] = True

    session.capacity_rejections = 1
    bus._poll_map_scene()
    assert bus.map_readiness() == "map_scene_capacity_rejected"


# Sensor-time MapScene stamps may differ from host wall time by an NTP step (no RTC);
# freshness comes from monotonic receipt, so only invalid stamps are rejected.
@pytest.mark.parametrize(("env", "scene_offset", "expected"), [
    ("real", -919.6, None),
    ("real", 30.0, None),
    ("sim", -30.0, None),
    ("sim", 30.0, None),
    ("real", float("nan"), "map_scene_timestamp_stale"),
    ("sim", float("inf"), "map_scene_timestamp_stale"),
])
def test_host_bus_map_scene_uses_its_environment_clock(env, scene_offset, expected) -> None:
    timestamp_s = time.time()
    bus = HostBus(env=env, require_map_scene=True)

    class Session:
        def take_map_scene(self):
            return _map_scene_payload(timestamp_s + scene_offset)

        def read_map_scene_health(self):
            return _map_scene_health(timestamp_s)

    bus._session = Session()
    bus._map_scene_enabled = True
    bus._poll_map_scene()

    assert bus.map_readiness() == expected
    bus._map_health["state_timestamp_s"] -= 919.6
    assert bus.map_readiness() == expected
    bus._map_health["state_timestamp_s"] = 0.0
    assert bus.map_readiness() == "mapd_state_timestamp_stale"


def test_host_bus_projects_native_traversability_as_latest_control_risk() -> None:
    bus = HostBus()
    observed: list[dict[str, object]] = []
    bus.traversability._add_callback(observed.append)
    bus._traversability_enabled = True

    class Session:
        def take_traversability_grid(self):
            return {
                "timestamp_s": time.time(),
                "frame_id": "map",
                "receive_sequence": 4,
                "reset_epoch": 2,
                "width": 2,
                "height": 2,
                "resolution": 0.2,
                "origin": {"x": 1.0, "y": -2.0, "z": 0.0},
                "yaw": 0.0,
                "cells_u8": bytes((0, 20, 80, 100)),
            }

    bus._session = Session()
    bus._poll_traversability()

    assert len(observed) == 1
    payload = observed[0]
    assert payload["source"] == "native_nav_client"
    assert payload["control_authority"] is True
    assert payload["value_semantics"] == "control_risk_0_100"
    assert payload["grid"].shape == (2, 2)
    assert payload["grid"].tolist() == [[0, 20], [80, 100]]


def test_host_bus_navigation_state_staleness_blocks_readiness(monkeypatch) -> None:
    bus = HostBus(navigation_state_max_age_s=1.5)
    bus._running = True
    bus._received = True
    bus._nav_received_monotonic = 100.0
    now = [101.4]
    monkeypatch.setattr(host_bus_module.time, "monotonic", lambda: now[0])

    assert bus.startup_readiness() is None

    now[0] = 101.6
    assert bus.startup_readiness() == "navd_navigation_state_stale"
    health = bus.health()
    assert health["ok"] is False
    assert health["readiness"] == "navd_navigation_state_stale"
    assert health["navigation"]["max_age_s"] == 1.5
    assert health["navigation"]["age_s"] == pytest.approx(1.6)


@pytest.mark.parametrize("stream", ["global_path", "local_path", "traversability_grid"])
def test_display_read_failure_does_not_stop_navigation_updates(monkeypatch, stream) -> None:
    bus = HostBus()
    bus._running = True
    bus._traversability_enabled = True
    observed = []
    global_paths = []
    local_paths = []
    bus.navigation_state._add_callback(observed.append)
    bus.global_path._add_callback(global_paths.append)
    bus.local_path._add_callback(local_paths.append)
    session = Mock()
    session.read_navigation_state.side_effect = [
        {
            "timestamp_s": time.time(), "frame_id": "map", "boot_id": "navd", "sequence": n,
            "control_mode": 1, "lifecycle_state": 2, "active_task_id": "task",
            "active_request_id": "goal", "goal_epoch": 1, "map_id": "room",
            "map_content_epoch": 1, "planning_state": 2, "execution_state": 1,
            "recovery_state": 0, "progress": 0.25, "authority": "autonomy",
            "hold_reason": "", "failure_code": "",
        }
        for n in (1, 2)
    ]
    path = {"timestamp_s": time.time(), "frame_id": "map", "points": [{"x": 1, "y": 0, "z": 0}]}
    session.take_navigation_goal_status.return_value = None
    session.take_global_path.return_value = path
    session.take_local_path.return_value = path
    session.take_traversability_grid.return_value = None
    getattr(session, "take_" + stream).side_effect = [
        NativeCommandClientError("native telemetry read failed"),
        None if stream == "traversability_grid" else path,
    ]
    bus._session = session
    monkeypatch.setattr(bus._stop_event, "wait", Mock(side_effect=[False, False, True]))

    bus._poll()

    assert [state.sequence for state in observed] == [1, 2]
    assert len(global_paths) == (1 if stream == "global_path" else 2)
    assert len(local_paths) == (1 if stream == "local_path" else 2)
    assert bus._running
    assert bus._failure == ""
    assert bus.startup_readiness() is None


@pytest.mark.parametrize("method", ["read_navigation_state", "take_navigation_goal_status"])
def test_core_navigation_read_failure_still_blocks_readiness(monkeypatch, method) -> None:
    bus = HostBus()
    bus._running = True
    session = Mock()
    session.read_navigation_state.return_value = None
    getattr(session, method).side_effect = NativeCommandClientError("core read failed")
    bus._session = session
    monkeypatch.setattr(bus._stop_event, "wait", Mock(return_value=False))

    bus._poll()

    assert not bus._running
    assert bus.startup_readiness() == "native_host_bus_failed:core read failed"

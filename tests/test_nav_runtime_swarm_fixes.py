"""Regression tests for native nav client ABI slicing and HostBus isolation."""

from __future__ import annotations

import ctypes
import threading
from types import SimpleNamespace

import pytest

from lingtu.assembly.host.native_state_bridge import HostBus
from nav.adapters.native.abi import (
    NativeCommandClientError,
    NativeCommandSession,
    _NativeMapScenePoint,
)


def _make_stub_session(**funcs: object) -> NativeCommandSession:
    session = NativeCommandSession.__new__(NativeCommandSession)
    session.lock = threading.Lock()
    session._state_changed = threading.Condition(session.lock)
    session._active_calls = 0
    session.handle = 1
    session.goal_timeout_ms = 1000
    session.cancel_timeout_ms = 1000
    defaults = {
        "lingtu_nav_client_last_error": lambda _h: b"stub error",
    }
    defaults.update(funcs)
    session.library = SimpleNamespace(**defaults)
    return session


def test_map_scene_slices_by_copy_count() -> None:
    """P0 #6: abi.py slices map_scene buffers by post-copy header counts."""
    calls = 0

    def fake_take(_handle, header_ptr, buffers_ptr) -> int:
        nonlocal calls
        calls += 1
        hdr = header_ptr._obj
        hdr.timestamp_s = 10.0
        hdr.frame_id = b"map"
        hdr.producer_boot_id = b"boot-1"
        hdr.receive_sequence = 7
        hdr.reset_epoch = 1
        hdr.observation_sequence = 3
        hdr.generation = 4
        hdr.live = 1
        if buffers_ptr is None:
            hdr.live_point_count = 4
            hdr.occupancy.width = 2
            hdr.occupancy.height = 2
            hdr.occupancy.resolution = 0.1
            hdr.occupancy.cell_count = 4
            return 2
        bufs = buffers_ptr._obj
        assert bufs.live_point_capacity == 4
        assert bufs.occupancy_cell_capacity == 4
        # Simulate copy returning fewer items than probed capacity.
        hdr.live_point_count = 2
        hdr.occupancy.width = 2
        hdr.occupancy.height = 1
        hdr.occupancy.cell_count = 2
        for i in range(2):
            bufs.live_points[i] = _NativeMapScenePoint(float(i), 1.0, 2.0, 3.0)
        bufs.occupancy_cells[0] = 0.25
        bufs.occupancy_cells[1] = 0.75
        return 1

    session = _make_stub_session(lingtu_nav_client_take_map_scene=fake_take)
    scene = session.take_map_scene()

    assert calls == 2
    assert scene is not None
    live = scene["clouds"]["live"]
    occ = scene["grids"]["occupancy"]
    assert live["point_count"] == 2
    assert len(live["points_xyzi_f32"]) == 2 * ctypes.sizeof(_NativeMapScenePoint)
    assert occ["cell_count"] == 2
    assert len(occ["values_f32"]) == 2 * ctypes.sizeof(ctypes.c_float)


def test_map_scene_rejects_oversized_copy() -> None:
    """P0 #6: abi.py rejects post-copy count exceeding allocated capacity."""

    def fake_take(_handle, header_ptr, buffers_ptr) -> int:
        hdr = header_ptr._obj
        if buffers_ptr is None:
            hdr.live_point_count = 2
            return 2
        hdr.live_point_count = 5
        return 1

    session = _make_stub_session(lingtu_nav_client_take_map_scene=fake_take)
    with pytest.raises(NativeCommandClientError, match="inconsistent live point count"):
        session.take_map_scene()


def test_path_slices_by_copy_count() -> None:
    """P0 #6: _take_path slices points by post-copy header.point_count."""

    def fake_take(_handle, header_ptr, points_buf, cap) -> int:
        hdr = header_ptr._obj
        hdr.timestamp_s = 5.0
        hdr.frame_id = b"map"
        hdr.receive_sequence = 2
        if points_buf is None:
            hdr.point_count = 5
            return 2
        assert cap == 5
        hdr.point_count = 2
        points_buf[0].x, points_buf[0].y, points_buf[0].z = 1.0, 2.0, 0.0
        points_buf[1].x, points_buf[1].y, points_buf[1].z = 3.0, 4.0, 0.5
        return 1

    session = _make_stub_session(lingtu_nav_client_take_global_path=fake_take)
    path = session.take_global_path()

    assert path is not None
    assert len(path["points"]) == 2
    assert path["points"][1] == {"x": 3.0, "y": 4.0, "z": 0.5}


def test_traversability_slices_copy_count() -> None:
    """P0 #6: take_traversability_grid slices cells by post-copy cell_count."""

    def fake_take(_handle, header_ptr, cells_buf, cap) -> int:
        hdr = header_ptr._obj
        hdr.timestamp_s = 8.0
        hdr.frame_id = b"map"
        hdr.receive_sequence = 9
        hdr.width = 2
        hdr.height = 1
        hdr.resolution = 0.2
        if cells_buf is None:
            hdr.cell_count = 6
            return 2
        assert cap == 6
        hdr.cell_count = 2
        cells_buf[0] = 10
        cells_buf[1] = 20
        return 1

    session = _make_stub_session(lingtu_nav_client_take_traversability_grid=fake_take)
    grid = session.take_traversability_grid()

    assert grid is not None
    assert grid["cells_u8"] == bytes([10, 20])


def test_hostbus_survives_map_scene_err() -> None:
    """P0 #6: _poll_map_scene errors do not kill HostBus nav_state polling."""
    bus = HostBus(poll_hz=200.0, enable_map_scene=True)
    published_states: list[object] = []
    bus.navigation_state.subscribe(published_states.append)
    done = threading.Event()
    scene_calls = 0

    class _FakeSession:
        def read_navigation_state(self) -> dict[str, object]:
            return {
                "timestamp_s": 12.0,
                "frame_id": "map",
                "boot_id": "navd-1",
                "sequence": scene_calls + 1,
                "control_mode": 0,
                "teleop_local_planner": False,
                "lifecycle_state": 0,
                "active_task_id": "",
                "active_request_id": "",
                "goal_epoch": 0,
                "map_id": "",
                "map_content_epoch": 0,
                "planning_state": 0,
                "execution_state": 0,
                "recovery_state": 0,
                "progress": 0.0,
                "authority": "autonomy",
                "hold_reason": "",
                "failure_code": "",
            }

        def take_navigation_goal_status(self):
            return None

        def take_inspection_task_event(self):
            return None

        def take_exploration_run_event(self):
            return None

        def take_global_path(self):
            return None

        def take_local_path(self):
            return None

        def take_joint_state(self):
            return None

        def take_traversability_grid(self):
            return None

        def take_map_scene(self):
            nonlocal scene_calls
            scene_calls += 1
            if scene_calls == 1:
                raise NativeCommandClientError("simulated probe race")
            if scene_calls >= 3:
                done.set()
                return None
            # Second poll returns malformed payload missing layers.
            return {
                "timestamp_s": 12.0,
                "frame_id": "map",
                "producer_boot_id": "mapd-1",
                "receive_sequence": 1,
                "reset_epoch": 1,
                "observation_sequence": 1,
                "generation": 1,
                "live": True,
                "clouds": None,
                "grids": None,
            }

        def read_map_scene_health(self):
            return {
                "state_valid_samples": 1,
                "capacity_rejections": 0,
                "state_error": "",
            }

    bus._session = _FakeSession()  # type: ignore[assignment]
    bus._map_scene_enabled = True
    bus.start()
    try:
        assert done.wait(timeout=3.0), "HostBus thread died on map_scene error"
        assert bus._failure == ""
        assert bus._running is True
        assert len(published_states) >= 3
        assert bus._scene_discarded >= 2
    finally:
        bus.stop()

"""Tests for direct /api/v1/mode HTTP routes on GatewayModule."""

from __future__ import annotations

from typing import Any

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from gateway.routes.mode import register_mode_routes
from lingtu.mode_controller import RuntimeModeController
from lingtu.switch_contracts import MAP_ACTIVATION_TOKEN_SCHEMA

pytestmark = pytest.mark.usefixtures("mock_nav_stop_confirmation")


class _FakeNav:
    def __init__(self) -> None:
        self.calls: list[tuple[str, dict[str, Any]]] = []

    def stop_motion(self, reason: str = "stop", *, request_id: str = "") -> bool:
        self.calls.append(("stop_motion", {"reason": reason}))
        return True

    def configure_mode(self, **kwargs: Any) -> dict[str, Any]:
        self.calls.append(("configure_mode", dict(kwargs)))
        return {"accepted": True, "reason": "ok"}

    def configure_exploration_route(self, **kwargs: Any) -> dict[str, Any]:
        self.calls.append(("configure_exploration_route", dict(kwargs)))
        return {"accepted": True, "reason": "ok"}

    def slam_command(self, action: str, **kwargs: Any) -> dict[str, Any]:
        self.calls.append(("slam_command", {"action": action, **kwargs}))
        return {"success": True, "action": action, "message": "ok"}


def _fake_map_activator(operation: str, map_name: str | None, _timeout_s: float) -> dict[str, Any]:
    if operation == "clear":
        return {
            "schema_version": MAP_ACTIVATION_TOKEN_SCHEMA,
            "operation": "clear",
            "accepted": True,
            "message": "cleared",
        }
    if operation == "stage":
        assert map_name
        identity = {
            "present": True,
            "map_id": map_name,
            "content_epoch": 2,
            "frame_id": "map",
            "artifacts": [
                {"type": "POINTCLOUD", "uri": f"file:///var/lib/lingtu/maps/{map_name}/map.pcd"},
                {"type": "OCCUPANCY_2D", "uri": f"file:///var/lib/lingtu/maps/{map_name}/occupancy.bin"},
            ],
        }
        return {
            "schema_version": MAP_ACTIVATION_TOKEN_SCHEMA,
            "operation": "stage",
            "accepted": True,
            "target": identity,
            "active": identity,
            "changed": True,
        }
    raise AssertionError(f"Unexpected map activation op: {operation}")


class _FakeGateway:
    def __init__(self, controller: RuntimeModeController) -> None:
        self._mode_controller = controller
        self._compiled_env = "sim"
        self._compiled_product = ""
        self._compiled_product_session_id = "persistent"
        self._exploring = False
        self.events: list[dict[str, Any]] = []

    def push_event(self, event: dict[str, Any]) -> None:
        self.events.append(event)


def _make_client() -> tuple[TestClient, _FakeGateway, _FakeNav]:
    nav = _FakeNav()
    events: list[dict[str, Any]] = []
    controller = RuntimeModeController(
        env="sim",
        profile="standard",
        nav_commands=nav,
        map_activator=_fake_map_activator,
        on_mode_changed=lambda s: events.append(s.to_dict()),
        environment={"NAV_MAP_DIR": "/var/lib/lingtu/maps", "LINGTU_RECORDING_BIN": ""},
    )
    gw = _FakeGateway(controller)
    app = FastAPI()
    register_mode_routes(app, gw)
    return TestClient(app), gw, nav


def test_mode_routes_get_switch_and_stop():
    client, _gw, nav = _make_client()

    resp = client.get("/api/v1/mode")
    assert resp.status_code == 200
    body = resp.json()
    assert body["available"] is True
    assert body["mode"] == "teleop"
    assert body["teleop_avoid"] is False

    # Switch to map with teleop_avoid enabled
    resp_map = client.post("/api/v1/mode/switch", json={"mode": "map", "teleop_avoid": True})
    assert resp_map.status_code == 200
    assert resp_map.json()["ok"] is True
    assert resp_map.json()["mode"] == "map"
    assert resp_map.json()["map_save_allowed"] is True

    # Switch to nav requiring map_name -> 400 when missing
    resp_bad = client.post("/api/v1/mode/switch", json={"mode": "nav"})
    assert resp_bad.status_code == 400
    assert resp_bad.json()["error"] == "map_name_required"

    # Switch to mapless nav when allow_mapless=True
    resp_mapless = client.post("/api/v1/mode/switch", json={"mode": "nav", "allow_mapless": True})
    assert resp_mapless.status_code == 200
    assert resp_mapless.json()["mode"] == "nav"
    assert resp_mapless.json()["slam_mode"] == "odometry"
    assert resp_mapless.json()["control_mode"] == "autonomy"
    assert resp_mapless.json()["active_map"] is None

    # Switch to nav with map_name
    resp_nav = client.post("/api/v1/mode/switch", json={"mode": "nav", "map_name": "hall"})
    assert resp_nav.status_code == 200
    assert resp_nav.json()["mode"] == "nav"
    assert resp_nav.json()["active_map"] == "hall"

    # Switch to explore (saved map)
    resp_exp = client.post("/api/v1/mode/switch", json={"mode": "explore", "map_name": "hall"})
    assert resp_exp.status_code == 200
    assert resp_exp.json()["mode"] == "explore"
    assert resp_exp.json()["explore_route"] == "map"

    # Stop returns to teleop standby
    resp_stop = client.post("/api/v1/mode/stop", json={"reason": "user_done"})
    assert resp_stop.status_code == 200
    assert resp_stop.json()["mode"] == "teleop"
    assert resp_stop.json()["teleop_avoid"] is False
    assert nav.calls[-1][0] == "configure_mode"
    assert nav.calls[-1][1]["teleop_local_planner"] is False


def test_mode_routes_reject_invalid_payloads():
    client, _gw, _nav = _make_client()
    assert client.post("/api/v1/mode/switch", content=b"not-json").status_code == 400
    assert client.post("/api/v1/mode/switch", json=[]).status_code == 400
    assert client.post("/api/v1/mode/switch", json={}).status_code == 400
    assert client.post("/api/v1/mode/switch", json={"mode": "bogus"}).status_code == 400


def test_mode_routes_report_unavailable_when_nav_commands_missing():
    controller = RuntimeModeController(
        env="sim",
        profile="standard",
        nav_commands_provider=lambda: None,
        environment={"LINGTU_RECORDING_BIN": ""},
    )
    gw = _FakeGateway(controller)
    app = FastAPI()
    register_mode_routes(app, gw)
    client = TestClient(app)

    resp = client.get("/api/v1/mode")
    assert resp.status_code == 200
    assert resp.json()["available"] is False

    switch_resp = client.post("/api/v1/mode/switch", json={"mode": "map"})
    assert switch_resp.status_code == 503
    assert switch_resp.json()["error"] == "nav_commands_unavailable"


def test_mode_switch_cancels_gateway_visual_servo_module():
    from gateway.routes.mode import ensure_mode_controller

    nav = _FakeNav()
    servo_reasons: list[str] = []

    class _FakeVisualServo:
        def cancel_for_mode_switch(self, reason: str = "mode_switch") -> bool:
            servo_reasons.append(reason)
            return True

    class _GatewayWithServo:
        def __init__(self) -> None:
            self._mode_controller = None
            self._compiled_env = "sim"
            self._compiled_product = ""
            self._compiled_product_session_id = "persistent"
            self._exploring = False
            self._all_modules = {
                "nav.commands": nav,
                "VisualServoModule": _FakeVisualServo(),
            }
            self.events: list[dict[str, Any]] = []

        def push_event(self, event: dict[str, Any]) -> None:
            self.events.append(event)

    gw = _GatewayWithServo()
    controller = ensure_mode_controller(gw)
    controller._map_activator = _fake_map_activator
    controller._environment = {"NAV_MAP_DIR": "/var/lib/lingtu/maps", "LINGTU_RECORDING_BIN": ""}

    app = FastAPI()
    register_mode_routes(app, gw)
    client = TestClient(app)

    resp = client.post("/api/v1/mode/switch", json={"mode": "teleop_avoid"})
    assert resp.status_code == 200
    assert resp.json()["mode"] == "teleop_avoid"
    assert servo_reasons == ["mode_switch:teleop_avoid"]
    assert nav.calls[0] == ("stop_motion", {"reason": "mode_switch:teleop_avoid"})


# Confirming follow in standby auto-switches to mapless nav and restores standby on cancel,
# while preserving an already-loaded nav map and rejecting active mapping mode.
def test_follow_auto_switch_and_restore_preserves_loaded_map():
    from gateway.routes.mode import ensure_follow_autonomy_mode, restore_follow_standby_mode

    client, gw, nav = _make_client()

    # Follow preserves odometry and restores the operator's selected teleop mode.
    for mode in ("teleop", "teleop_avoid"):
        assert client.post("/api/v1/mode/switch", json={"mode": mode}).status_code == 200
        ok, err = ensure_follow_autonomy_mode(gw, follow_task_id="follow-1")
        assert ok is True and err is None
        assert gw._mode_controller.current_mode().mode == "nav"
        assert gw._mode_controller.current_mode().map_name is None
        assert restore_follow_standby_mode(gw, follow_task_id="follow-1", reason="cancel") is True
        assert gw._mode_controller.current_mode().mode == mode
        assert not any(name == "slam_command" for name, _ in nav.calls)

    # 2. Loaded map in nav stays untouched across follow start and cancel.
    resp_nav = client.post("/api/v1/mode/switch", json={"mode": "nav", "map_name": "hall"})
    assert resp_nav.status_code == 200
    calls_before = len(nav.calls)
    ok, err = ensure_follow_autonomy_mode(gw, follow_task_id="follow-2")
    assert ok is True and err is None
    assert len(nav.calls) == calls_before
    assert restore_follow_standby_mode(gw, follow_task_id="follow-2") is False
    assert gw._mode_controller.current_mode().mode == "nav"
    assert gw._mode_controller.current_mode().active_map if hasattr(gw._mode_controller.current_mode(), "active_map") else gw._mode_controller.current_mode().map_name == "hall"

    # 3. Mapping and exploration block follow.
    for blocked_mode in ("map", "explore"):
        assert client.post("/api/v1/mode/switch", json={"mode": blocked_mode}).status_code == 200
        ok, err = ensure_follow_autonomy_mode(gw, follow_task_id=f"follow-{blocked_mode}")
        assert ok is False
        assert err == f"follow_blocked_in_{blocked_mode}_mode"
        assert gw._mode_controller.current_mode().mode == blocked_mode


# Mapless nav (used by standby person follow) must not inherit saved_active_map as active_map.
def test_runtime_projection_keeps_mapless_nav_without_saved_map(monkeypatch):
    from gateway.services.runtime import session_view

    client, gw, _nav = _make_client()
    monkeypatch.setattr(session_view, "read_active_map", lambda _gw: "stale_saved_map")

    assert client.post("/api/v1/mode/switch", json={"mode": "nav", "allow_mapless": True}).status_code == 200
    proj = session_view._runtime_projection(gw)
    assert proj["product"] == "nav"
    assert proj["active_map"] is None
    assert proj["saved_active_map"] == "stale_saved_map"

    assert client.post("/api/v1/mode/switch", json={"mode": "nav", "map_name": "hall"}).status_code == 200
    proj_map = session_view._runtime_projection(gw)
    assert proj_map["active_map"] == "hall"


# Gateway-only restart recovers live nav/map mode from resident slamd and mapd.
@pytest.mark.parametrize("boot_mode", ["teleop", "teleop_avoid"])
def test_recover_live_mode_on_restart(tmp_path, monkeypatch, boot_mode):
    import json

    from gateway.maps import transport as map_transport
    from gateway.routes.mode import ensure_mode_controller

    status_file = tmp_path / "slam_status.json"
    status_file.write_text(json.dumps({"alive": True, "mode": "localization"}), encoding="utf-8")
    monkeypatch.setenv("LINGTU_SLAM_STATUS_JSON", str(status_file))
    monkeypatch.setattr(map_transport, "active_map", lambda _gw: "go2_1129")

    class _RestartedGw:
        _compiled_env = "real"
        _compiled_product = boot_mode
        _compiled_product_session_id = "persistent"
        _nav_commands = _FakeNav()

        def push_event(self, _event: dict[str, Any]) -> None:
            pass

    ctrl = ensure_mode_controller(_RestartedGw())
    assert ctrl.current_mode().mode == "nav"
    assert ctrl.current_mode().map_name == "go2_1129"


# Gateway-only restart recovers raw teleop, map avoid flag, and active live/map explore accurately.
def test_recover_live_mode_nav_and_explore(tmp_path, monkeypatch):
    import json
    import time

    from gateway.maps import transport as map_transport
    from gateway.routes.mode import ensure_mode_controller

    slam_file = tmp_path / "slam_status.json"
    nav_file = tmp_path / "nav_status.json"
    explore_file = tmp_path / "explore_status.json"
    monkeypatch.setenv("LINGTU_SLAM_STATUS_JSON", str(slam_file))
    monkeypatch.setenv("LINGTU_NAV_STATUS_FILE", str(nav_file))
    monkeypatch.setenv("LINGTU_EXPLORE_STATUS_FILE", str(explore_file))
    monkeypatch.setattr(map_transport, "active_map", lambda _gw: "hall")

    def _new_gw() -> Any:
        class _RestartedGw:
            _compiled_env = "real"
            _compiled_product = "teleop"
            _compiled_product_session_id = "persistent"
            _nav_commands = _FakeNav()

            def push_event(self, _event: dict[str, Any]) -> None:
                pass

        return _RestartedGw()

    now = time.time()
    # 1. Odometry preserves the live teleop mode across a Gateway restart.
    slam_file.write_text(json.dumps({"alive": True, "mode": "odometry", "snapshot_written_at_s": now}), encoding="utf-8")
    for mode, avoid in (("teleop", False), ("teleop_avoid", True)):
        nav_file.write_text(json.dumps({"control_mode": mode, "stamp_s": now}), encoding="utf-8")
        state = ensure_mode_controller(_new_gw()).current_mode()
        assert state.mode == mode
        assert state.teleop_avoid is avoid

    # 2. Mapping with avoid OFF must recover map with teleop_avoid=False.
    slam_file.write_text(json.dumps({"alive": True, "mode": "mapping", "snapshot_written_at_s": now}), encoding="utf-8")
    nav_file.write_text(json.dumps({"control_mode": "teleop", "stamp_s": now}), encoding="utf-8")
    ctrl_map = ensure_mode_controller(_new_gw())
    assert ctrl_map.current_mode().mode == "map"
    assert ctrl_map.current_mode().teleop_avoid is False

    # 3. Active live exploration overrides mapping slam status.
    explore_file.write_text(
        json.dumps({"active": True, "route": "live", "state": "planning", "stamp_s": now}),
        encoding="utf-8",
    )
    nav_file.write_text(json.dumps({"control_mode": "autonomy", "stamp_s": now}), encoding="utf-8")
    ctrl_exp_live = ensure_mode_controller(_new_gw())
    assert ctrl_exp_live.current_mode().mode == "explore"
    assert ctrl_exp_live.current_mode().explore_route == "live"
    assert ctrl_exp_live.current_mode().map_name is None

    # 4. Active map exploration recovers explore with map route and map_name.
    slam_file.write_text(json.dumps({"alive": True, "mode": "localization", "snapshot_written_at_s": now}), encoding="utf-8")
    explore_file.write_text(
        json.dumps({
            "active": True,
            "route": "map",
            "map": {"map_id": "office", "live": False},
            "state": "executing",
            "stamp_s": now,
        }),
        encoding="utf-8",
    )
    ctrl_exp_map = ensure_mode_controller(_new_gw())
    assert ctrl_exp_map.current_mode().mode == "explore"
    assert ctrl_exp_map.current_mode().explore_route == "map"
    assert ctrl_exp_map.current_mode().map_name == "office"

    # 5. Stale explore status is ignored and falls back to live nav recovery.
    explore_file.write_text(
        json.dumps({"active": True, "route": "live", "state": "planning", "stamp_s": now - 60.0}),
        encoding="utf-8",
    )
    ctrl_nav = ensure_mode_controller(_new_gw())
    assert ctrl_nav.current_mode().mode == "nav"
    assert ctrl_nav.current_mode().map_name == "hall"

    # 6. Idle live explore (slamd mapping + navd autonomy) recovers explore instead of map.
    slam_file.write_text(json.dumps({"alive": True, "mode": "mapping", "snapshot_written_at_s": now}), encoding="utf-8")
    nav_file.write_text(json.dumps({"control_mode": "autonomy", "stamp_s": now}), encoding="utf-8")
    explore_file.write_text(
        json.dumps({"active": False, "route": "live", "state": "idle", "stamp_s": now}),
        encoding="utf-8",
    )
    ctrl_exp_idle = ensure_mode_controller(_new_gw())
    assert ctrl_exp_idle.current_mode().mode == "explore"
    assert ctrl_exp_idle.current_mode().explore_route == "live"


# Mode switch broadcasts clear cached Gateway global/local paths and emit empty SSE path events.
def test_mode_switch_clears_cached_paths():
    from threading import RLock

    from gateway.routes.mode import ensure_mode_controller

    nav = _FakeNav()

    class _PathGateway:
        def __init__(self) -> None:
            self._state_lock = RLock()
            self._mode_controller = None
            self._compiled_env = "sim"
            self._compiled_product = ""
            self._compiled_product_session_id = "persistent"
            self._exploring = False
            self._all_modules = {"nav.commands": nav}
            self._last_path = [{"x": 1.0, "y": 2.0, "z": 0.0}]
            self._last_local_path = [{"x": 0.5, "y": 0.1, "z": 0.0}]
            self._last_path_meta = {"frame_id": "map", "stamp_s": 10.0, "receive_sequence": 1}
            self._last_local_path_meta = {"frame_id": "map", "stamp_s": 10.5, "receive_sequence": 2}
            self._local_path_last_sent_mono = 123.4
            self.events: list[dict[str, Any]] = []

        def push_event(self, event: dict[str, Any]) -> None:
            self.events.append(event)

    gw = _PathGateway()
    controller = ensure_mode_controller(gw)
    controller._map_activator = _fake_map_activator
    controller._environment = {"NAV_MAP_DIR": "/var/lib/lingtu/maps", "LINGTU_RECORDING_BIN": ""}

    controller.switch_mode("map")

    assert gw._last_path == []
    assert gw._last_local_path == []
    assert gw._last_path_meta is None
    assert gw._last_local_path_meta is None
    assert gw._local_path_last_sent_mono == -1.0
    assert {"type": "global_path", "points": [], "frame_id": None, "stamp_s": None, "receive_sequence": None} in gw.events
    assert {"type": "local_path", "points": [], "frame_id": None, "stamp_s": None, "receive_sequence": None} in gw.events


# Native LOCALIZING state without map pose must report relocalizing (not stale/no_odometry) while staying not-ready.
def test_localizing_state_maps_to_relocalizing():
    from gateway.services.runtime.runtime_status import build_localization_status_from_parts

    status = build_localization_status_from_parts(
        None,
        {"mode": "navigating", "active_map": "go2_1129", "localizer_ready": False},
        0.0,
        {"state": "LOCALIZING", "confidence": 0.0, "mode": "localization", "reason": "awaiting_relocalization"},
    )
    assert status["state"] == "relocalizing"
    assert status["ready"] is False
    assert "relocalization_pending" in status["reasons"]


def test_mode_switch_fails_closed_when_mapd_unavailable(monkeypatch):
    from threading import RLock

    from gateway.routes import mode as mode_routes
    from gateway.routes.mode import ensure_mode_controller

    class _DownMapClient:
        def service(self, *_args: Any, **_kwargs: Any) -> dict[str, Any]:
            raise RuntimeError("mapd socket refused")

    class _RealGateway:
        def __init__(self) -> None:
            self._state_lock = RLock()
            self._mode_controller = None
            self._compiled_env = "real"
            self._compiled_product = ""
            self._compiled_product_session_id = "persistent"
            self._exploring = False
            self._all_modules = {"nav.commands": _FakeNav()}
            self._map_client = _DownMapClient()
            self.events: list[dict[str, Any]] = []

        def push_event(self, event: dict[str, Any]) -> None:
            self.events.append(event)

    gw = _RealGateway()
    ctrl = ensure_mode_controller(gw)
    ctrl._map_activator = _fake_map_activator
    ctrl._environment = {"NAV_MAP_DIR": "/var/lib/lingtu/maps", "LINGTU_RECORDING_BIN": ""}
    app = FastAPI()
    register_mode_routes(app, gw)
    client = TestClient(app)

    monkeypatch.setattr(mode_routes, "mapd_request", lambda *_a, **_kw: (_ for _ in ()).throw(RuntimeError("mapd down")))
    resp = client.post("/api/v1/mode/switch", json={"mode": "map"})
    assert resp.status_code == 503
    payload = resp.json()
    assert payload["error"] == "map_save_status_unavailable"


# Failed standby restore retains ownership and surfaces the blocker until retry succeeds.
def test_restore_failure_keeps_ownership():
    from gateway.routes.mode import acquire_follow_autonomy_mode, restore_follow_standby_mode
    from lingtu.mode_controller import ModeSwitchError

    client, gw, _nav = _make_client()
    ok, err, token = acquire_follow_autonomy_mode(gw, follow_task_id="follow-1")
    assert ok is True and err is None and token

    controller = gw._mode_controller
    controller._map_save_check = lambda: (_ for _ in ()).throw(
        ModeSwitchError("map_save_in_progress", "SaveMap active", status_code=409)
    )
    assert restore_follow_standby_mode(gw, follow_task_id="follow-1", reason="cancel") is False
    assert controller.current_mode().mode == "nav"
    assert gw._follow_auto_standby_mode == "teleop"
    assert gw._follow_auto_task_id == "follow-1"
    assert client.get("/api/v1/mode").json()["follow_standby_restore_error"] == "map_save_in_progress"

    controller._map_save_check = lambda: None
    assert restore_follow_standby_mode(gw, follow_task_id="follow-1", reason="cancel") is True
    assert controller.current_mode().mode == "teleop"
    assert "follow_standby_restore_error" not in client.get("/api/v1/mode").json()


# Empty or stale task references cannot release another Follow task's standby lease.
def test_old_task_cannot_clear_standby():
    from gateway.routes.mode import acquire_follow_autonomy_mode, restore_follow_standby_mode

    _client, gw, _nav = _make_client()
    ok, err, token = acquire_follow_autonomy_mode(gw, follow_task_id="follow-2")
    assert ok is True and err is None and token

    assert restore_follow_standby_mode(gw, follow_task_id="") is False
    assert restore_follow_standby_mode(gw, follow_task_id="follow-1") is False
    assert gw._mode_controller.current_mode().mode == "nav"
    assert restore_follow_standby_mode(gw, lease_token=token) is True
    assert gw._mode_controller.current_mode().mode == "teleop"


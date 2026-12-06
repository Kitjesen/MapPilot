"""Regression tests for Gateway & ModeController swarm fixes (#7,#8,#9,#11,#12,#23-#28,#44,#52,#53)."""

from __future__ import annotations

import asyncio
import json
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from gateway.gateway_module import GatewayModule
from gateway.maps import routes as map_routes
from gateway.navigation.projection import is_hard_safety_hold, project_navigation_status
from gateway.navigation.status import evaluate_navigation_gate
from gateway.routes.commands import register_command_routes
from gateway.routes.mode import ensure_mode_controller, mode_status_payload, register_mode_routes
from gateway.routes.operations import register_operation_routes
from gateway.routes.safety import register_safety_routes
from gateway.schemas import MapSaveRequest, ModeRequest
from gateway.services.exploration import exploration
from gateway.services.agent import robot_tools
from gateway.services.control import stop as stop_service
from gateway.services.exploration.explore_runs import ExploreRuns
from gateway.services.runtime.readiness import build_readiness_snapshot
from gateway.services.runtime.state_snapshot import build_state_snapshot
from lingtu import control as control_mod
from lingtu.mode_controller import (
    ModeState,
    ModeSwitchError,
    RuntimeModeController,
    resolve_explore_status_path,
    resolve_slam_status_path,
)
from lingtu.switch_contracts import MAP_ACTIVATION_TOKEN_SCHEMA


def _map_identity(map_id: str, *, include_occ: bool = True) -> dict[str, Any]:
    artifacts = [{"type": "POINTCLOUD", "uri": f"file:///maps/{map_id}/map.pcd"}]
    if include_occ:
        artifacts.append({"type": "OCCUPANCY_2D", "uri": f"file:///maps/{map_id}/occupancy.bin"})
    return {
        "present": True,
        "map_id": map_id,
        "content_epoch": 5,
        "frame_id": "map",
        "artifacts": artifacts,
    }


class _StrictExploreCommands:
    """Matches real Commands.start_exploration / stop_exploration required-ID contract."""

    def __init__(self, *, reject_stop: bool = False) -> None:
        self.calls: list[tuple[str, dict[str, Any]]] = []
        self.reject_stop = reject_stop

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

    def start_exploration(
        self,
        exploration_run_id: str,
        product_session_id: str,
        reason: str = "operator_start",
        request_id: str | None = None,
    ) -> dict[str, Any]:
        assert exploration_run_id and product_session_id
        self.calls.append(
            (
                "start_exploration",
                {
                    "exploration_run_id": exploration_run_id,
                    "product_session_id": product_session_id,
                    "reason": reason,
                    "request_id": request_id,
                },
            )
        )
        return {
            "accepted": True,
            "exploration_run_id": exploration_run_id,
            "request_id": request_id,
        }

    def stop_exploration(
        self,
        exploration_run_id: str,
        product_session_id: str,
        reason: str = "operator_stop",
        request_id: str | None = None,
    ) -> dict[str, Any]:
        self.calls.append(
            (
                "stop_exploration",
                {
                    "exploration_run_id": exploration_run_id,
                    "product_session_id": product_session_id,
                    "reason": reason,
                    "request_id": request_id,
                },
            )
        )
        return {
            "accepted": not self.reject_stop,
            "exploration_run_id": exploration_run_id,
            "request_id": request_id,
            "reason": "rejected_by_test" if self.reject_stop else "exploration_stop_admitted",
        }


def _ok_activator(op: str, map_name: str | None, _timeout: float) -> dict[str, Any]:
    if op == "clear":
        return {"schema_version": MAP_ACTIVATION_TOKEN_SCHEMA, "operation": "clear", "accepted": True}
    assert map_name
    ident = _map_identity(map_name)
    return {
        "schema_version": MAP_ACTIVATION_TOKEN_SCHEMA,
        "operation": "stage",
        "accepted": True,
        "target": ident,
        "active": ident,
    }


# P0 #7: end_exploration and POST /api/v1/explore/stop resolve active run/session IDs
# from fresh sim explore.status.json or ExploreRuns journal without TypeError.
def test_explore_stop_resolves_run_id(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    sim_root = tmp_path / "sim_session"
    sim_root.mkdir()
    status_file = sim_root / "explore.status.json"
    status_file.write_text(
        json.dumps(
            {
                "schema_version": "lingtu.explore.status.v2",
                "stamp_s": time.time(),
                "active": True,
                "paused": False,
                "state": "running",
                "exploration_run_id": "run-sim-001",
                "product_session_id": "sess-sim-001",
            }
        ),
        encoding="utf-8",
    )
    monkeypatch.delenv("LINGTU_EXPLORE_STATUS_FILE", raising=False)
    monkeypatch.setenv("LINGTU_SESSION_ROOT", str(sim_root))

    cmds = _StrictExploreCommands()
    gw = GatewayModule()
    gw._nav_commands = cmds
    gw._exploring = False
    gw.setup()

    with TestClient(gw._app) as client:
        resp = client.post("/api/v1/explore/stop")
    assert resp.status_code == 200
    assert resp.json()["status"]["accepted"] is True
    stop_calls = [args for name, args in cmds.calls if name == "stop_exploration"]
    assert len(stop_calls) == 1
    assert stop_calls[0]["exploration_run_id"] == "run-sim-001"
    assert stop_calls[0]["product_session_id"] == "sess-sim-001"

    # Also resolves from ExploreRuns journal when status file is absent/stale.
    status_file.unlink()
    runs = ExploreRuns(journal_path=tmp_path / "runs.json", id_factory=lambda: "01K1M9S4FX27T8XMY6QJNBAV3W")
    runs.reserve_start("req-1", product_session_id="sess-j1", route="live", map=None)
    runs.record_admission("01K1M9S4FX27T8XMY6QJNBAV3W", accepted=True, reason="started")
    gw._explore_runs = runs
    gw._exploring = True

    res = exploration.end_exploration(gw, reason="mode_switch")
    assert res["accepted"] is True
    stop_calls = [args for name, args in cmds.calls if name == "stop_exploration"]
    assert stop_calls[-1]["exploration_run_id"] == "01K1M9S4FX27T8XMY6QJNBAV3W"
    assert stop_calls[-1]["product_session_id"] == "sess-j1"


# P0 #7: begin_exploration passes required run & session IDs to Commands.start_exploration.
def test_begin_exploration_passes_ids(monkeypatch: pytest.MonkeyPatch) -> None:
    cmds = _StrictExploreCommands()
    gw = SimpleNamespace(_nav_commands=cmds, _compiled_product_session_id="sess-legacy")
    monkeypatch.setattr(exploration, "_native_status", lambda: {"active": False, "product_session_id": "sess-legacy"})

    res = exploration.begin_exploration(gw)
    assert res["accepted"] is True
    start_calls = [args for name, args in cmds.calls if name == "start_exploration"]
    assert len(start_calls) == 1
    assert start_calls[0]["product_session_id"] == "sess-legacy"
    assert start_calls[0]["exploration_run_id"]


# P0 #7: switching out of explore resolves sim explore.status.json and fails closed if stop fails.
@pytest.mark.usefixtures("mock_nav_stop_confirmation")
def test_mode_switch_stops_explore_fail_closed(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    sim_root = tmp_path / "sim"
    sim_root.mkdir()
    status_file = sim_root / "explore.status.json"
    status_file.write_text(
        json.dumps(
            {
                "schema_version": "lingtu.explore.status.v2",
                "stamp_s": time.time(),
                "active": True,
                "state": "running",
                "exploration_run_id": "run-live-9",
                "product_session_id": "persistent",
            }
        ),
        encoding="utf-8",
    )
    assert resolve_explore_status_path({"LINGTU_SESSION_ROOT": str(sim_root)}) == status_file

    # Fail-closed when stop_exploration rejects.
    bad_cmds = _StrictExploreCommands(reject_stop=True)
    ctrl_bad = RuntimeModeController(
        env="sim",
        initial_mode="explore",
        nav_commands=bad_cmds,
        map_activator=_ok_activator,
        environment={"LINGTU_SESSION_ROOT": str(sim_root), "LINGTU_RECORDING_BIN": ""},
    )
    with pytest.raises(ModeSwitchError) as exc_info:
        ctrl_bad.switch_mode("nav", map_name="hall")
    assert exc_info.value.code == "explore_stop_rejected"
    assert ctrl_bad.current_mode().mode == "explore"
    assert not any(name == "configure_mode" for name, _ in bad_cmds.calls)

    # Succeeds and calls stop_exploration with active IDs when accepted.
    good_cmds = _StrictExploreCommands()
    ctrl_good = RuntimeModeController(
        env="sim",
        initial_mode="explore",
        nav_commands=good_cmds,
        map_activator=_ok_activator,
        environment={"LINGTU_SESSION_ROOT": str(sim_root), "LINGTU_RECORDING_BIN": ""},
    )
    state = ctrl_good.switch_mode("nav", map_name="hall")
    assert state.mode == "nav"
    stops = [args for name, args in good_cmds.calls if name == "stop_exploration"]
    assert stops == [{"exploration_run_id": "run-live-9", "product_session_id": "persistent", "reason": "operator_switch", "request_id": None}]

    # Gateway route mode controller stops active exploration even when gw._exploring is False.
    monkeypatch.delenv("LINGTU_EXPLORE_STATUS_FILE", raising=False)
    monkeypatch.setenv("LINGTU_SESSION_ROOT", str(sim_root))
    gw_cmds = _StrictExploreCommands()
    gw = GatewayModule()
    gw._nav_commands = gw_cmds
    gw._exploring = False
    gw_ctrl = ensure_mode_controller(gw)
    gw_ctrl._map_activator = _ok_activator
    gw_ctrl._environment = {"LINGTU_SESSION_ROOT": str(sim_root), "LINGTU_RECORDING_BIN": ""}
    gw_ctrl._state = ModeState(mode="explore", env="sim", explore_route="live", session_id="persistent")
    gw_ctrl.switch_mode("teleop_avoid")
    gw_stops = [args for name, args in gw_cmds.calls if name == "stop_exploration"]
    assert len(gw_stops) == 1
    assert gw_stops[0]["exploration_run_id"] == "run-live-9"


# P0 #8: read-only UDS pre-validation rejects missing/unready map before stopping motion or clearing mapd.
def test_bad_map_preserves_live_slam_uds(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    uds_actions: list[str] = []

    class _FakeMapClient:
        def __init__(self, **_kwargs: Any) -> None:
            pass

        def service(self, action: str, **kwargs: Any) -> dict[str, Any]:
            uds_actions.append(action)
            if action == "get_record" and kwargs.get("map_id") == "missing":
                return {"action": "get_record", "success": False, "reason_code": "map_not_found", "message": "map not found"}
            if action == "get_record" and kwargs.get("map_id") == "no_occ":
                return {
                    "action": "get_record",
                    "success": True,
                    "record": {
                        "map_id": "no_occ",
                        "content_epoch": 2,
                        "scope": {"frame_id": "map"},
                        "health": {"activation_ready": True, "blockers": []},
                        "artifacts": [{"type": "POINTCLOUD", "uri": "file:///maps/no_occ/map.pcd"}],
                    },
                }
            raise AssertionError(f"Unexpected mutating action: {action}")

    monkeypatch.setattr("runtime.endpoints.mapd.MapClient", _FakeMapClient)
    cmds = _StrictExploreCommands()
    ctrl = RuntimeModeController(
        env="sim",
        initial_mode="map",
        nav_commands=cmds,
        environment={"LINGTU_MAPD_QUERY_SOCKET": str(tmp_path / "mapd.sock"), "LINGTU_RECORDING_BIN": ""},
    )

    with pytest.raises(ModeSwitchError) as exc1:
        ctrl.switch_mode("nav", map_name="missing")
    assert exc1.value.status_code == 404
    assert ctrl.current_mode().mode == "map"
    assert cmds.calls == []
    assert uds_actions == ["get_record"]

    with pytest.raises(ModeSwitchError) as exc2:
        ctrl.switch_mode("explore", map_name="no_occ")
    assert exc2.value.code == "map_artifacts_incomplete"
    assert ctrl.current_mode().mode == "map"
    assert cmds.calls == []
    assert uds_actions == ["get_record", "get_record"]


# P0 #8: rejected map stage never triggers destructive _fallback_to_safe_standby (_mapctl clear).
@pytest.mark.usefixtures("mock_nav_stop_confirmation")
def test_stage_reject_skips_fallback() -> None:
    map_ops: list[tuple[str, str | None]] = []

    def failing_activator(op: str, map_name: str | None, _timeout: float) -> dict[str, Any]:
        map_ops.append((op, map_name))
        return {
            "schema_version": MAP_ACTIVATION_TOKEN_SCHEMA,
            "operation": op,
            "accepted": False,
            "message": "map not found",
        }

    cmds = _StrictExploreCommands()
    ctrl = RuntimeModeController(
        env="sim",
        initial_mode="map",
        nav_commands=cmds,
        map_activator=failing_activator,
        environment={"LINGTU_RECORDING_BIN": ""},
    )
    with pytest.raises(ModeSwitchError) as exc:
        ctrl.switch_mode("nav", map_name="ghost")
    assert exc.value.status_code == 404
    assert ctrl.current_mode().mode == "map"
    assert map_ops == [("stage", "ghost")]
    assert not any(name == "slam_command" for name, _ in cmds.calls)


# P0 #9 & #12: Gateway E-stop handlers cancel AgentPlannerModule and VisualServoModule.
def test_estop_routes_cancel_agent_servo(monkeypatch: pytest.MonkeyPatch) -> None:
    agent_reasons: list[str] = []
    servo_reasons: list[str] = []

    class _FakeAgent:
        def cancel_all_for_estop(self, *, reason: str = "estop") -> None:
            agent_reasons.append(reason)

    class _FakeServo:
        def cancel_for_estop(self, *, reason: str = "estop") -> None:
            servo_reasons.append(reason)

    monkeypatch.setattr("gateway.services.control.stop.estop", lambda *_a, **_kw: True)
    monkeypatch.setattr("gateway.routes.safety.native_control.estop", lambda *_a, **_kw: True)
    monkeypatch.setattr("gateway.routes.commands.native_estop", lambda *_a, **_kw: True)

    gw = GatewayModule()
    gw._all_modules = {"AgentPlannerModule": _FakeAgent(), "VisualServoModule": _FakeServo()}
    gw.setup()

    # 1. stop.py:stop()
    res1 = stop_service.stop(gw)
    assert res1["accepted"] is True
    assert gw._mode == "estop"

    # 2. POST /api/v1/safety/modes/estop
    with TestClient(gw._app) as client:
        res2 = client.post("/api/v1/safety/modes/estop", json={"enabled": True})
        assert res2.status_code == 200
        # 3. POST /api/v1/mode (mode="estop")
        res3 = client.post("/api/v1/mode", json={"mode": "estop"})
        assert res3.status_code == 200

    assert agent_reasons == ["estop", "estop", "estop"]
    assert servo_reasons == ["estop", "estop", "estop"]


# P0 #11: mode switches rejected during E-stop in both RuntimeModeController and HTTP route.
def test_mode_switch_blocked_during_estop(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    cmds = _StrictExploreCommands()
    ctrl_cb = RuntimeModeController(
        env="sim",
        nav_commands=cmds,
        map_activator=_ok_activator,
        estop_check=lambda: True,
        environment={"LINGTU_RECORDING_BIN": ""},
    )
    with pytest.raises(ModeSwitchError) as exc:
        ctrl_cb.switch_mode("map")
    assert exc.value.code == "estop_latched"
    assert exc.value.status_code == 409
    assert cmds.calls == []

    # Also detects fresh native nav status file with estop_latched=True.
    nav_status = tmp_path / "nav.status.json"
    nav_status.write_text(
        json.dumps({"stamp_s": time.time(), "active_cmd_source": "estop", "control_authority": {"estop_latched": True}}),
        encoding="utf-8",
    )
    ctrl_file = RuntimeModeController(
        env="sim",
        nav_commands=cmds,
        map_activator=_ok_activator,
        environment={"LINGTU_SESSION_ROOT": str(tmp_path), "LINGTU_RECORDING_BIN": ""},
    )
    with pytest.raises(ModeSwitchError) as exc2:
        ctrl_file.switch_mode("map")
    assert exc2.value.code == "estop_latched"

    # HTTP /api/v1/mode/switch and /api/v1/mode/stop reject during E-stop.
    monkeypatch.setattr("gateway.services.control.stop.read_navigation_status", lambda: None)
    gw = GatewayModule()
    gw._nav_commands = cmds
    gw._mode = "estop"
    gw.setup()
    with TestClient(gw._app) as client:
        r_switch = client.post("/api/v1/mode/switch", json={"mode": "map"})
        r_stop = client.post("/api/v1/mode/stop", json={"reason": "test"})
    assert r_switch.status_code == 409 and r_switch.json()["error"] == "estop_latched"
    assert r_stop.status_code == 409 and r_stop.json()["error"] == "estop_latched"


# P0 #11: POST /api/v1/mode/switch enforces control lease ownership.
def test_mode_switch_respects_lease(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr("gateway.services.control.stop.read_navigation_status", lambda: None)
    cmds = _StrictExploreCommands()
    gw = GatewayModule()
    gw._nav_commands = cmds
    gw._lease.acquire("op-a", ttl=60.0)
    ctrl = ensure_mode_controller(gw)
    ctrl._map_activator = _ok_activator
    ctrl._environment = {"LINGTU_RECORDING_BIN": ""}
    gw.setup()

    with TestClient(gw._app) as client:
        denied = client.post("/api/v1/mode/switch", json={"mode": "map"}, headers={"X-Operator-Id": "op-b"})
        allowed = client.post("/api/v1/mode/switch", json={"mode": "map"}, headers={"X-Operator-Id": "op-a"})
    assert denied.status_code == 403 and denied.json()["error"] == "control_lease"
    assert allowed.status_code == 200 and allowed.json()["mode"] == "map"


# P1 #23: GET /api/v1/explore/runs and /runs/{id} succeed on submitted & rejected runs (state=None).
def test_explore_runs_submitted_rejected(tmp_path: Path) -> None:
    ids = iter(["01K1M9S4FX27T8XMY6QJNBAV3W", "01K1M9S4FX27T8XMY6QJNBAV3X"])
    runs = ExploreRuns(journal_path=tmp_path / "explore_runs.json", id_factory=lambda: next(ids))
    r1 = runs.reserve_start("req-sub", product_session_id="sess-1", route="live", map=None)["run"]
    r2 = runs.reserve_start("req-rej", product_session_id="sess-1", route="live", map=None)["run"]
    runs.record_admission(r2["exploration_run_id"], accepted=False, reason="native_busy")

    gw = SimpleNamespace(_explore_runs=runs, _go2rtc_upstream="")
    app = FastAPI()
    register_operation_routes(app, gw)
    with TestClient(app) as client:
        listed = client.get("/api/v1/explore/runs")
        one_sub = client.get(f"/api/v1/explore/runs/{r1['exploration_run_id']}")
        one_rej = client.get(f"/api/v1/explore/runs/{r2['exploration_run_id']}")

    assert listed.status_code == 200
    assert len(listed.json()["runs"]) == 2
    for resp in (one_sub, one_rej):
        assert resp.status_code == 200
        body = resp.json()
        assert body["state"] is None
        assert body["state_available"] is False
        assert "phase" in body
        assert "transition" in body
        assert "continuity" in body


# P1 #24: GET /api/v1/readiness reports ready=True / HTTP 200 in teleop_avoid and map modes.
@pytest.mark.parametrize(("mode", "session_mode"), [("teleop_avoid", "idle"), ("map", "mapping")])
def test_readiness_ready_teleop_avoid_map(
    monkeypatch: pytest.MonkeyPatch,
    mode: str,
    session_mode: str,
) -> None:
    from gateway.navigation import status as nav_status
    from gateway.services.runtime import runtime_status

    gw = GatewayModule()
    gw._all_modules = {"GatewayModule": SimpleNamespace(health=lambda: {"state": "ok"})}
    gw._mode_controller = SimpleNamespace(
        current_mode=lambda: ModeState(mode=mode, env="real", teleop_avoid=True)
    )
    gw._session_mode = session_mode
    gw._session_snapshot = lambda: {"mode": session_mode, "product": mode}
    monkeypatch.setattr(
        runtime_status,
        "build_localization_status",
        lambda *_a, **_kw: {"state": "tracking", "pose_fresh": True, "runtime": {}, "frames": {}},
    )
    monkeypatch.setattr(
        nav_status,
        "_native_endpoint_readiness",
        lambda *_a, **_kw: {
            "required": True,
            "ok": True,
            "navigation_ready": True,
            "status_available": True,
            "expected_control_mode": "teleop_avoid",
            "active_cmd_source": "none",
            "blockers": [],
            "input_gate": {"ready": True},
            "control_authority": {"owner": "native_endpoint"},
        },
    )

    payload, status_code = build_readiness_snapshot(gw, now=200.0)
    assert status_code == 200
    assert payload["ready"] is True
    assert payload["motion_ready"] is True
    assert payload["status"] == "ready"
    assert payload["reasons"] == []


# P1 #25: GatewayModule.start() eagerly initializes _mode_controller & recovers live mode;
# save_map enforces map_save_allowed before any /api/v1/mode request.
def test_gateway_start_inits_mode_ctrl(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    from gateway.maps import transport as map_transport
    from gateway.services.host import lifecycle

    slam_file = tmp_path / "slam.status.json"
    slam_file.write_text(json.dumps({"alive": True, "mode": "localization"}), encoding="utf-8")
    monkeypatch.setenv("LINGTU_ENV", "sim")
    monkeypatch.setenv("LINGTU_SESSION_ROOT", str(tmp_path))
    monkeypatch.delenv("LINGTU_SLAM_STATUS_FILE", raising=False)
    monkeypatch.delenv("LINGTU_SLAM_STATUS_JSON", raising=False)
    monkeypatch.setattr(map_transport, "active_map", lambda _gw: "site_a")
    monkeypatch.setattr(lifecycle, "start_background_threads", lambda _gw: None)

    gw = GatewayModule()
    gw._defer_server = True
    gw._compiled_env = "sim"
    gw._nav_commands = _StrictExploreCommands()
    gw._recording = SimpleNamespace(blackbox_autostart=False)
    gw.setup()
    gw.start()

    assert gw._mode_controller is not None
    assert gw._mode_controller.current_mode().mode == "nav"
    assert gw._mode_controller.current_mode().map_name == "site_a"

    # save_map is blocked in nav mode with HTTP 409 map_save_not_allowed_in_mode.
    resp = asyncio.run(map_routes.save_map(gw, MapSaveRequest(name="blocked_save")))
    assert resp.status_code == 409
    assert json.loads(resp.body)["reason_code"] == "map_save_not_allowed_in_mode"


# P1 #25: concurrent first calls to ensure_mode_controller construct a single instance.
def test_ensure_mode_ctrl_thread_safe() -> None:
    gw = GatewayModule()
    results: list[Any] = []
    barrier = threading.Barrier(6)

    def worker() -> None:
        barrier.wait()
        results.append(ensure_mode_controller(gw))

    threads = [threading.Thread(target=worker) for _ in range(6)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()

    assert len(results) == 6
    assert len({id(item) for item in results}) == 1


# P1 #26: projection preserves operator_takeover over autonomy/obstacle holds while
# prioritizing hard safety holds (geofence:*, estop_latched).
def test_proj_hard_vs_autonomy_holds() -> None:
    assert is_hard_safety_hold("geofence:zone_1") is True
    assert is_hard_safety_hold("estop_latched") is True
    assert is_hard_safety_hold("turn_blocked") is False

    base_facts = {
        "navigation_state_fresh": True,
        "navigation_state": {"lifecycle_state_name": "EXECUTING", "authority": "operator"},
        "goal_status": {},
        "can_accept_goal": False,
        "blockers": ["turn_blocked", "operator_takeover"],
        "control": {
            "active_cmd_source": "teleop",
            "operator_takeover_latched": True,
            "resume_required": True,
            "hold_reason": "turn_blocked",
            "estop_latched": False,
        },
        "native_endpoint": {
            "required": True,
            "status_available": True,
            "active_cmd_source": "teleop",
            "input_gate": {"ready": True},
            "motion_stop_evidence": {"state": "NOT_REQUESTED"},
        },
        "odometry": {"vx": 0.0, "wz": 0.0},
        "odometry_fresh": True,
    }
    proj = project_navigation_status(base_facts)
    assert proj["control"]["authority"] == "OPERATOR"
    assert proj["control"]["reason"] == "operator_takeover"

    # Hard geofence hold overrides both operator takeover and earlier blockers.
    geo_facts = {
        **base_facts,
        "blockers": ["localization_not_tracking", "geofence:dock_1"],
        "control": {**base_facts["control"], "hold_reason": "geofence:dock_1"},
    }
    geo_proj = project_navigation_status(geo_facts)
    assert geo_proj["control"]["reason"] == "geofence:dock_1"
    assert geo_proj["motion"]["permission"] == "HELD"
    assert geo_proj["motion"]["reason"] == "geofence:dock_1"


# P1 #27: build_state_snapshot includes mode matching GET /api/v1/mode shape.
def test_state_snapshot_includes_mode() -> None:
    gw = GatewayModule()
    gw._nav_commands = _StrictExploreCommands()
    snapshot = build_state_snapshot(gw)
    expected = mode_status_payload(gw)
    assert "mode" in snapshot
    assert snapshot["mode"]["mode"] == expected["mode"] == "teleop"
    assert snapshot["mode"]["available"] is True
    assert snapshot["mode"]["available_modes"] == expected["available_modes"]


# P1 #28: resolve_slam_status_path supports sim/env overrides and hold release waits for epoch advance.
@pytest.mark.usefixtures("mock_nav_stop_confirmation")
def test_slam_path_and_hold_epoch_guard(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    from lingtu import mode_controller

    assert resolve_slam_status_path(env="sim", environment={"LINGTU_SESSION_ROOT": str(tmp_path)}) == (
        tmp_path / "slam.status.json"
    )
    assert resolve_slam_status_path(
        env="sim",
        environment={"LINGTU_SLAM_STATUS_FILE": "/custom/a.json", "LINGTU_SLAM_STATUS_JSON": "/custom/b.json"},
    ) == Path("/custom/a.json")

    slam_file = tmp_path / "slam.status.json"
    # Pre-switch map-A status already localized at source_epoch=4.
    slam_file.write_text(
        json.dumps({"mode": "localization", "map_loaded": True, "relocalization_state": "localized", "source_epoch": 4}),
        encoding="utf-8",
    )

    resumes: list[str] = []
    stale_checked = threading.Event()
    hold_released = threading.Event()

    class _NavWithResume(_StrictExploreCommands):
        def resume_autonomy_with_receipt(self, reason: str) -> dict[str, Any]:
            resumes.append(reason)
            if len(resumes) == 2:
                hold_released.set()
            return {"accepted": True}

    status_advanced = mode_controller._slam_status_advanced

    def check_epoch(pre_marker, current, cur_mtime_ns):
        advanced = status_advanced(pre_marker, current, cur_mtime_ns)
        if not advanced:
            stale_checked.set()
        return advanced

    monkeypatch.setattr(mode_controller, "_slam_status_advanced", check_epoch)
    ctrl = RuntimeModeController(
        env="sim",
        initial_mode="nav",
        initial_map_name="map_a",
        nav_commands=_NavWithResume(),
        map_activator=_ok_activator,
        environment={"LINGTU_SESSION_ROOT": str(tmp_path), "LINGTU_RECORDING_BIN": ""},
    )
    state = ctrl.switch_mode("nav", map_name="map_b")
    assert state.map_name == "map_b"
    assert state.relocalization_pending
    assert stale_checked.wait(2.0)
    assert len(resumes) == 1

    slam_file.write_text(
        json.dumps({"mode": "localization", "map_loaded": True, "relocalization_state": "localized", "source_epoch": 5}),
        encoding="utf-8",
    )
    assert hold_released.wait(2.0)
    assert len(resumes) == 2


# P1 #44: capabilities() exposes gnss and camera.configured accurately.
def test_capabilities_exposes_gnss_camera(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    gnss_file = tmp_path / "gnss_status.json"
    gnss_file.write_text(
        json.dumps({"location": {"lat": 31.23, "lon": 121.47, "ts": time.time(), "fix_type": 4, "accuracy_m": 0.5}}),
        encoding="utf-8",
    )
    monkeypatch.setenv("LINGTU_GNSS_STATUS_FILE", str(gnss_file))
    monkeypatch.setattr(robot_tools, "read_navigation_status", lambda: None)

    gw = SimpleNamespace(_all_modules={"camera": SimpleNamespace(health=lambda: {"ports_out": {}})})
    caps = robot_tools.capabilities(gw)
    assert caps["gnss"]["configured"] is True
    assert caps["gnss"]["available"] is True
    assert caps["gnss"]["state"] == "ready"
    assert caps["camera"]["configured"] is True

    # Missing file falls back cleanly to configured=False unless fusion health reports enabled.
    gnss_file.unlink()
    caps_off = robot_tools.capabilities(SimpleNamespace(_all_modules={}))
    assert caps_off["gnss"]["configured"] is False
    assert caps_off["camera"]["configured"] is False
    caps_fusion = robot_tools.capabilities(
        SimpleNamespace(_all_modules={}, _localization_status={"gnss_fusion_health": {"enabled": True}})
    )
    assert caps_fusion["gnss"]["configured"] is True


# P2 #52: E-stop reconciles gw._mode against fresh native navd and rejects legacy /api/v1/mode out of estop.
def test_estop_reconciles_external_clear(monkeypatch: pytest.MonkeyPatch) -> None:
    fresh_clear = {
        "stamp_s": time.time(),
        "active_cmd_source": "none",
        "control_authority": {"owner": "native_endpoint", "estop_latched": False},
        "input_gate": {"ready": True},
        "control_mode": "autonomy",
        "global_planner": "octoplanner3d",
        "planner_map": "/maps/a/map.pcd",
        "publish_cmd_vel": True,
        "navigation_ready": True,
    }
    monkeypatch.setattr(
        "gateway.services.control.stop.read_navigation_status",
        lambda: {**fresh_clear, "stamp_s": time.time()},
    )

    gw = GatewayModule()
    gw._mode = "estop"
    gw.setup()

    with TestClient(gw._app) as client:
        resp = client.get("/api/v1/safety/modes/estop")
    assert resp.status_code == 200
    assert resp.json()["active"] is False
    assert gw._mode == "manual"

    # evaluate_navigation_gate also reconciles gw._mode when fresh native status reports clear.
    gw._mode = "estop"
    gw._compiled_command_output_mode = "endpoint_only"
    gw._mode_controller = SimpleNamespace(current_mode=lambda: ModeState(mode="nav", map_name="a"))
    gate = evaluate_navigation_gate(gw, facts={
        "ts": time.time(),
        "mode": "estop",
        "navigation_state": {},
        "odometry": {"vx": 0.0, "wz": 0.0},
        "odometry_received_at": time.time(),
        "localization_status": {},
        "navigation_goal_status_by_task": {},
        "navigation_goal_status_by_request": {},
        "native_endpoint_status": {**fresh_clear, "stamp_s": time.time()},
    })
    assert gate["control"]["estop_latched"] is False
    assert gw._mode == "manual"

    # Legacy POST /api/v1/mode cannot clear E-stop while native E-stop is latched.
    fresh_estop = {
        "stamp_s": time.time(),
        "active_cmd_source": "estop",
        "control_authority": {"owner": "native_endpoint", "estop_latched": True},
    }
    monkeypatch.setattr(
        "gateway.services.control.stop.read_navigation_status",
        lambda: {**fresh_estop, "stamp_s": time.time()},
    )
    with TestClient(gw._app) as client:
        rejected = client.post("/api/v1/mode", json={"mode": "manual"})
    assert rejected.status_code == 409
    assert rejected.json()["error"] == "estop_latched"


# P2 #53: ProductControl.mode() defaults to 65 s timeout to exceed server switch budget.
def test_cli_mode_default_timeout_65s(monkeypatch: pytest.MonkeyPatch) -> None:
    seen: list[float] = []

    def fake_request(method: str, path: str, *, body=None, gateway_url=None, timeout_s=10.0):
        seen.append(timeout_s)
        return {"ok": True, "mode": body["mode"]}

    monkeypatch.setattr(control_mod, "_gateway_json_request", fake_request)
    res = control_mod.ProductControl.mode("nav", map_name="hall")
    assert res["ok"] is True
    assert seen == [65.0]

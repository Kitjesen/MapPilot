"""L5 Full-Stack Gateway + PilotModule + RuntimeModeController + SSE E2E Tests (TC-L5-01..04)."""

from __future__ import annotations

import asyncio
import json
import threading
import time
from typing import Any

import numpy as np
from fastapi import FastAPI
from fastapi.testclient import TestClient

from decision.pilot import PilotModule
from gateway.routes.commands import register_command_routes
from gateway.routes.mode import ensure_mode_controller, register_mode_routes
from gateway.services.commands import ControlLease
from gateway.services.event_handlers import handle_agent_message
from gateway.services.module_refs import attach_module_refs
from gateway.services.stop import stop as gw_stop
from gateway.services.stop import stop_motion as gw_stop_motion
from lingtu.mode_controller import MAP_ACTIVATION_TOKEN_SCHEMA, ModeSwitchError
from message.generated.enums import NavigationControlMode, NavigationExecutionState, NavigationLifecycle
from runtime.msgs.geometry import Pose, Quaternion, Twist, Vector3
from runtime.msgs.nav import NavigationState, Odometry
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat, PointCloud2


class _FakeNavCommands:
    def __init__(self, nav_status_path) -> None:
        self._nav_status_path = nav_status_path
        self.goals: list[dict[str, Any]] = []
        self.stops: list[str] = []
        self.estops: list[str] = []
        self.order: list[str] = []

    def send_goal(self, x: float, y: float, z: float, yaw: float | None, **kw: Any) -> dict[str, Any]:
        self.goals.append({"x": x, "y": y, "z": z, "yaw": yaw, **kw})
        return {"accepted": True, "task_id": kw["task_id"]}

    def stop_motion(self, reason: str = "stop", *, request_id: str | None = None) -> bool:
        self.stops.append(reason)
        self.order.append(f"nav_stop:{reason}")
        self._nav_status_path.write_text(
            json.dumps(
                {
                    "stamp_s": time.time(),
                    "motion_stop_evidence": {"request_id": request_id, "state": "CONFIRMED"},
                }
            ),
            encoding="utf-8",
        )
        return True

    def cancel_task(self, task_id: str, reason: str = "cancel") -> dict[str, Any]:
        return {"accepted": True}

    def estop(self, reason: str = "estop", *, request_id: str | None = None) -> bool:
        self.estops.append(reason)
        return True

    def slam_command(self, action: str, **kw: Any) -> dict[str, Any]:
        return {"success": True}

    def configure_mode(self, **kw: Any) -> dict[str, Any]:
        return {"accepted": True}


class _FullStackTestGateway:
    """In-process Gateway harness exercising real PilotModule, ControlLease, SSE, and ModeController."""

    def __init__(self, pilot: PilotModule, nav_cmd: _FakeNavCommands, tmp_path) -> None:
        self._state_lock = threading.RLock()
        self._mode = "manual"
        self._navigation_state = None
        self._lease = ControlLease()
        self._all_modules: dict[str, Any] = {}
        self._nav_commands = nav_cmd
        self._pilot_runtime = None
        self._openxnav_runtime = None
        self._mode_controller = None
        self._compiled_env = "sim"
        self._compiled_product = "nav"
        self._compiled_product_session_id = "l5-e2e"
        self._sse_events: list[dict[str, Any]] = []
        self._recording = None
        self.localization = type("_Loc", (), {"bind": lambda self, _: None})()
        self._tmp_path = tmp_path

        attach_module_refs(self, {"PilotModule": pilot, "nav.commands": nav_cmd})
        pilot.on_system_modules(self._all_modules)
        pilot.setup()
        pilot.agent_message.subscribe(lambda msg: handle_agent_message(self, msg))

    def push_event(self, ev: dict[str, Any]) -> None:
        with self._state_lock:
            self._sse_events.append(ev)

    def _run_control_command(self, name: str, body: Any, fn: Any, **kw: Any) -> Any:
        return fn()

    def _publish_command_ack(self, content: dict[str, Any], *, status_code: int = 200) -> None:
        return None


def _seed_pilot_sensors(pilot: PilotModule) -> None:
    xs, ys = np.meshgrid(np.linspace(-1.0, 14.0, 80), np.linspace(-3.0, 3.0, 31))
    floor = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)]).astype(np.float32)
    pilot._on_odometry(
        Odometry(
            pose=Pose(position=Vector3(0.0, 0.0, 0.42), orientation=Quaternion(0.0, 0.0, 0.0, 1.0)),
            twist=Twist(),
            ts=time.time(),
            frame_id="map",
        )
    )
    pilot._on_lidar_scan(PointCloud2(points=floor, ts=time.time(), frame_id="map"))
    pilot._on_camera_info(CameraIntrinsics(fx=160.0, fy=160.0, cx=80.0, cy=60.0, width=160, height=120))
    pilot._on_color_image(Image(data=np.full((120, 160, 3), 100, dtype=np.uint8), format=ImageFormat.BGR, ts=time.time()))
    pilot._on_navigation_state(
        NavigationState(
            ts=time.time(),
            boot_id="boot-l5",
            sequence=1,
            control_mode=int(NavigationControlMode.AUTONOMY),
            lifecycle_state=int(NavigationLifecycle.IDLE),
            execution_state=int(NavigationExecutionState.IDLE),
            authority="autonomy",
        )
    )


# TC-L5-01 .. TC-L5-04: HTTP routes, SSE stream, ControlLease 403, ModeController Step-2 interlock & 409 guard, E-STOP.
def test_l5_pilot_gateway_interlock(tmp_path, monkeypatch) -> None:
    nav_status = tmp_path / "nav.status.json"
    monkeypatch.setenv("LINGTU_NAV_STATUS_FILE", str(nav_status))
    monkeypatch.setenv("LINGTU_SESSION_ROOT", str(tmp_path))

    step1_done = threading.Event()
    turn = {"n": 0}

    async def slow_step_vlm(msgs: list[dict], tools: list[dict]) -> dict[str, Any]:
        k = turn["n"]
        turn["n"] += 1
        if k == 0:
            return {
                "role": "assistant",
                "tool_calls": [
                    {"id": "l5_0", "type": "function", "function": {"name": "move_pixel", "arguments": '{"obs_id": "obs_0001", "view_idx": 0, "u": 0.5, "v": 0.72}'}}
                ],
            }
        step1_done.set()
        await asyncio.sleep(5.0)
        return {"role": "assistant", "content": "done"}

    nav_cmd = _FakeNavCommands(nav_status)
    pilot = PilotModule(vlm_turn_override=slow_step_vlm, min_cycle_interval_s=0.0, max_image_age_s=0.0)
    gw = _FullStackTestGateway(pilot, nav_cmd, tmp_path)
    _seed_pilot_sensors(pilot)

    ctrl = ensure_mode_controller(gw)
    recording_active = {"flag": True}

    def _rec_guard() -> None:
        if recording_active["flag"]:
            raise ModeSwitchError("recording_in_progress", "recording active", status_code=409)

    ctrl._recording_check = _rec_guard
    ctrl._map_activator = lambda op, operand, timeout: {
        "schema_version": MAP_ACTIVATION_TOKEN_SCHEMA,
        "operation": op,
        "accepted": True,
    }
    orig_pre = ctrl._pre_motion_stop

    def _traced_pre(reason: str) -> None:
        nav_cmd.order.append(f"pilot_stop:{reason}")
        if orig_pre is not None:
            orig_pre(reason)

    ctrl._pre_motion_stop = _traced_pre

    app = FastAPI()
    register_command_routes(app, gw, profile="compact")
    register_mode_routes(app, gw)
    client = TestClient(app)

    # TC-L5-02: ControlLease owned by client-A blocks client-B with HTTP 403.
    gw._lease.acquire("client-A", ttl=60.0)
    r_403 = client.post("/api/v1/agent/pilot/start", json={"instruction": "go lobby", "client_id": "client-B"})
    assert r_403.status_code == 403

    # TC-L5-01: Start via /api/v1/agent/pilot/start with valid lease -> goal dispatched & SSE pilot_started/pilot_step emitted.
    r_start = client.post("/api/v1/agent/pilot/start", json={"instruction": "walk to lobby", "client_id": "client-A"})
    assert r_start.status_code == 200
    assert r_start.json()["running"] is True
    assert step1_done.wait(timeout=3.0)
    assert len(nav_cmd.goals) == 1
    assert nav_cmd.goals[0]["continue_motion"] is True
    phases = [e.get("phase") for e in gw._sse_events if e.get("type") == "agent_message"]
    assert "pilot_started" in phases and "pilot_step" in phases

    # TC-L5-03a: While lingtu_recorder is active, mode switch returns 409 and MUST NOT kill active Pilot!
    r_rec_409 = client.post(
        "/api/v1/mode/switch",
        json={"mode": "teleop_avoid", "client_id": "client-A"},
    )
    assert r_rec_409.status_code == 409
    assert client.get("/api/v1/agent/pilot/status").json()["running"] is True
    assert not any(x.startswith("pilot_stop:") for x in nav_cmd.order)

    # TC-L5-03b: Recorder idle -> nav -> teleop_avoid stops Pilot in Step 2 STRICTLY BEFORE nav.stop_motion!
    recording_active["flag"] = False
    r_sw = client.post(
        "/api/v1/mode/switch",
        json={"mode": "teleop_avoid", "client_id": "client-A"},
    )
    assert r_sw.status_code == 200
    assert client.get("/api/v1/agent/pilot/status").json()["running"] is False
    p_idx = next(i for i, x in enumerate(nav_cmd.order) if x.startswith("pilot_stop:"))
    n_idx = next(i for i, x in enumerate(nav_cmd.order) if x.startswith("nav_stop:mode_switch:teleop_avoid"))
    assert p_idx < n_idx

    # TC-L5-02b: Starting Pilot while in teleop_avoid is rejected with HTTP 409 pilot_requires_nav_mode.
    r_wrong_mode = client.post("/api/v1/agent/pilot/start", json={"instruction": "go lobby", "client_id": "client-A"})
    assert r_wrong_mode.status_code == 409
    assert r_wrong_mode.json()["error"] == "pilot_requires_nav_mode"

    # Switch back to nav, start Pilot again, and verify TC-L5-04: /api/v1/stop & motion_stop abort Pilot immediately!
    r_back = client.post("/api/v1/mode/switch", json={"mode": "nav", "allow_mapless": True, "client_id": "client-A"})
    assert r_back.status_code == 200
    # allow_mapless nav switch clears stale map poses; feed fresh live sensors before restarting Pilot.
    _seed_pilot_sensors(pilot)
    turn["n"] = 0
    step1_done.clear()
    r_start2 = client.post("/api/v1/agent/pilot/start", json={"instruction": "second run", "client_id": "client-A"})
    assert r_start2.status_code == 200
    assert step1_done.wait(timeout=3.0)

    gw_stop_motion(gw, type("_StopReq", (), {"request_id": "req-ms-1", "client_id": "client-A"})())
    assert client.get("/api/v1/agent/pilot/status").json()["running"] is False

    # TC-L5-04b: Full emergency stop (/api/v1/stop path) latches estop and aborts active Pilot.
    turn["n"] = 0
    step1_done.clear()
    r_start3 = client.post("/api/v1/agent/pilot/start", json={"instruction": "estop run", "client_id": "client-A"})
    assert r_start3.status_code == 200
    assert step1_done.wait(timeout=3.0)

    estop_resp = gw_stop(gw, type("_StopReq", (), {"request_id": "req-estop-1", "client_id": "client-A"})())
    assert estop_resp["accepted"] is True
    assert estop_resp["native_control"] == "estop"
    assert nav_cmd.estops == ["rest_emergency_stop"]
    assert client.get("/api/v1/agent/pilot/status").json()["running"] is False

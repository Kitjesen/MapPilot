"""Tests for Phase 1-3 NavPilot, LLM stack, Host wiring, Gateway, and Mode interlock."""

from __future__ import annotations

import asyncio
import threading
import time
from itertools import pairwise
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from decision.llm.client import (
    FallbackLLMClient,
    GeminiClient,
    LLMConfig,
    LLMError,
    MoonshotClient,
    create_llm_client,
)
from decision.llm.doso_gateway import DosoGatewayClient
from decision.modules.llm import LLMModule
from decision.pilot import (
    AsyncContextManager,
    CameraIntrinsics,
    CameraView,
    HistoryStep,
    LidarPixelRaycaster,
    MotionStateGate,
    NavPilot,
    ObservationTicket,
    PilotActionPorts,
    PilotModule,
    PilotToolExecutor,
    Pose3D,
    RobotMotionState,
    RollingLidarVoxelMap,
    build_camera_extrinsic,
)
from gateway.routes.commands import register_command_routes
from gateway.routes.mode import ensure_mode_controller
from gateway.services.commands import ControlLease
from gateway.services.module_refs import attach_module_refs
from gateway.services.stop import cancel_active_tasks_for_estop, stop_motion
from lingtu.assembly.host.wiring.connect import full_stack_wire_specs
from lingtu.mode_controller import ModeSwitchError, RuntimeModeController
from message.generated.enums import NavigationControlMode, NavigationExecutionState, NavigationLifecycle
from runtime.host import HostBuilder
from runtime.module import Module
from runtime.msgs.geometry import Pose, Quaternion, Twist, Vector3
from runtime.msgs.nav import NavigationGoalStatus, NavigationState, Odometry
from runtime.msgs.sensor import CameraIntrinsics as RuntimeCameraIntrinsics
from runtime.msgs.sensor import Image, ImageFormat, PointCloud2
from runtime.stream import In, Out


def _view0(pose: Pose3D) -> CameraView:
    img = np.full((120, 160, 3), 120, dtype=np.uint8)
    intr = CameraIntrinsics.from_hfov(160, 120, 90.0)
    T = build_camera_extrinsic(pose, mount_offset_body_m=(0.0, 0.0, 0.45), view_yaw_rad=0.0)
    return CameraView(view_idx=0, name="front", image_bgr=img, intrinsics=intr, T_world_cam=T)


class _FakeStream:
    """Minimal async chunk iterator matching openai.AsyncStream."""

    def __init__(self, chunks: list[Any]) -> None:
        self._chunks = list(chunks)

    def __aiter__(self):
        async def _gen():
            for c in self._chunks:
                yield c

        return _gen()

    async def close(self) -> None:
        return None


def _text_stream(text: str, *, prompt_tokens: int = 12, completion_tokens: int = 5) -> _FakeStream:
    delta = SimpleNamespace(content=text, tool_calls=None, reasoning_content=None)
    chunk = SimpleNamespace(
        usage=SimpleNamespace(prompt_tokens=prompt_tokens, completion_tokens=completion_tokens),
        choices=[SimpleNamespace(delta=delta, finish_reason="stop")],
    )
    return _FakeStream([chunk])


def _tool_stream(
    call_id: str,
    name: str,
    arguments: str,
    *,
    finish_reason: str = "tool_calls",
) -> _FakeStream:
    frag = SimpleNamespace(
        index=0,
        id=call_id,
        type="function",
        function=SimpleNamespace(name=name, arguments=arguments),
    )
    delta = SimpleNamespace(content="", tool_calls=[frag], reasoning_content=None)
    chunk = SimpleNamespace(
        usage=SimpleNamespace(prompt_tokens=10, completion_tokens=4),
        choices=[SimpleNamespace(delta=delta, finish_reason=finish_reason)],
    )
    return _FakeStream([chunk])


# -- Phase 1: LLM Clients, DOSO Gateway, LLMModule -------------------------


def test_moonshot_kimi_k32_flash_vision_and_thinking_mode() -> None:
    cfg = LLMConfig(backend="kimi", model="kimi-k3.2-flash", api_key_env="MOONSHOT_API_KEY")
    client = MoonshotClient(cfg)
    assert client.supports_vision is True

    captured: list[dict[str, Any]] = []

    class _FakeCompletions:
        async def create(self, **kwargs: Any) -> Any:
            captured.append(kwargs)
            return _text_stream("ok", prompt_tokens=12, completion_tokens=5)

    client._client = SimpleNamespace(chat=SimpleNamespace(completions=_FakeCompletions()))

    asyncio.run(client.chat_with_tools([{"role": "user", "content": "hi"}], [], thinking_mode="disabled"))
    assert captured[-1]["extra_body"] == {"thinking": {"type": "disabled"}}
    assert client.last_usage["prompt_tokens"] == 12

    asyncio.run(client.chat_with_tools([{"role": "user", "content": "hi"}], [], thinking_mode="enabled"))
    assert "extra_body" not in captured[-1]
    assert captured[-1]["max_tokens"] >= 8192


def test_gemini_client_registration_and_relaxed_finish_reason() -> None:
    client = create_llm_client(LLMConfig(backend="google", model="gemini-2.5-flash"))
    assert isinstance(client, GeminiClient)
    assert client.supports_parallel_tool_calls is False
    assert client.strict_tool_finish_reason is False

    class _FakeCompletions:
        async def create(self, **kwargs: Any) -> Any:
            assert "parallel_tool_calls" not in kwargs
            return _tool_stream("call_g1", "stop", '{"success": true, "summary": "ok"}', finish_reason="stop")

    client._client = SimpleNamespace(chat=SimpleNamespace(completions=_FakeCompletions()))
    out = asyncio.run(client.chat_with_tools([{"role": "user", "content": "go"}], [{"type": "function"}]))
    assert out["tool_calls"][0]["function"]["name"] == "stop"


def test_fallback_llm_client_failover_on_429() -> None:
    class _StubClient:
        config = LLMConfig(backend="mock")

        def __init__(self, *, fail_exc: Exception | None = None, reply: dict[str, Any] | None = None) -> None:
            self._fail_exc = fail_exc
            self._reply = reply or {"role": "assistant", "content": "ok"}
            self.last_usage: dict[str, int] = {"prompt_tokens": 3, "completion_tokens": 2}

        async def chat_with_tools(self, messages: list[dict], tools: list[dict], **kw: Any) -> dict[str, Any]:
            if self._fail_exc is not None:
                raise self._fail_exc
            return self._reply

    primary = _StubClient(fail_exc=LLMError("HTTP 429 rate limit exceeded"))
    backup = _StubClient(reply={"role": "assistant", "content": "from-backup"})
    fb = FallbackLLMClient(primary, [backup])  # type: ignore[arg-type]
    out = asyncio.run(fb.chat_with_tools([{"role": "user", "content": "hi"}], []))
    assert out["content"] == "from-backup"
    assert fb.fallback_count == 1
    assert fb.last_usage["prompt_tokens"] == 3


def test_doso_gateway_401_clears_token_and_retries(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("DOSO_VOICE_GATEWAY_URL", "https://gw.example.com")
    monkeypatch.setenv("DOSO_DEVICE_ID", "dev-1")

    client = DosoGatewayClient(LLMConfig(backend="doso_gateway", model="nav_plan"))
    calls = {"token": 0, "api": 0}

    def _fake_resolve() -> str:
        calls["token"] += 1
        return f"doso1.tok.{calls['token']}"

    class _Fake401(Exception):
        status_code = 401

    class _FakeCompletions:
        async def create(self, **kwargs: Any) -> Any:
            calls["api"] += 1
            if calls["api"] == 1:
                raise _Fake401("401 unauthorized")
            return _text_stream("recovered", prompt_tokens=2, completion_tokens=1)

    monkeypatch.setattr(client, "_resolve_token", _fake_resolve)
    client._client = SimpleNamespace(api_key="old", chat=SimpleNamespace(completions=_FakeCompletions()))
    client._active_token = "old"

    out = asyncio.run(client.chat_with_tools([{"role": "user", "content": "ping"}], []))
    assert out["content"] == "recovered"
    assert calls["token"] >= 2
    assert calls["api"] == 2
    assert client._active_token.startswith("doso1.tok.")


def test_llm_module_chat_with_tools_telemetry_and_circuit_breaker() -> None:
    mod = LLMModule(backend="mock")

    class _MockToolClient:
        def __init__(self) -> None:
            self.fail = False
            self.last_usage = {"prompt_tokens": 10, "completion_tokens": 5}

        async def chat_with_tools(self, messages: list[dict], tools: list[dict], **kw: Any) -> dict[str, Any]:
            if self.fail:
                raise TimeoutError("timed out")
            return {"role": "assistant", "content": "ok"}

    mock_client = _MockToolClient()
    mod._client = mock_client
    mod._cb_threshold = 2

    res = asyncio.run(mod.chat_with_tools([{"role": "user", "content": "hi"}], []))
    assert res["content"] == "ok"
    snap = mod.telemetry_snapshot()
    assert snap["calls"] == 1
    assert snap["prompt_tokens"] == 10
    assert snap["completion_tokens"] == 5

    mock_client.fail = True
    for _ in range(2):
        with pytest.raises(TimeoutError):
            asyncio.run(mod.chat_with_tools([{"role": "user", "content": "hi"}], []))
    assert mod.telemetry_snapshot()["circuit_breaker"] == "open"
    with pytest.raises(LLMError, match="Circuit breaker open"):
        asyncio.run(mod.chat_with_tools([{"role": "user", "content": "hi"}], []))


# -- Phase 2: NavPilot Safety, Cancel, Context, Gate -----------------------


def test_nav_pilot_halts_on_exception_and_threadsafe_cancel() -> None:
    vmap = RollingLidarVoxelMap(voxel_size_m=0.14)
    raycaster = LidarPixelRaycaster(vmap, support_height_m=0.45)
    stops: list[str] = []

    def capture() -> ObservationTicket:
        p = Pose3D.from_xyz_rpy(1.0, 0.0, 0.0, 0.45, yaw=0.0)
        return ObservationTicket("obs_1", 1.0, p, (_view0(p),))

    # 1. VLM exception must trigger finally -> stop_motion("pilot_aborted").
    async def crashing_vlm(msgs: list[dict], tools: list[dict]) -> dict[str, Any]:
        raise RuntimeError("upstream_boom")

    pilot_err = NavPilot(
        capture_ticket=capture,
        vlm_turn=crashing_vlm,
        raycaster=raycaster,
        ports=PilotActionPorts(
            dispatch_goal=lambda **kw: {"ok": True},
            stop_motion=lambda r: (stops.append(r), {"ok": True})[1],
        ),
        min_cycle_interval_s=0.0,
    )
    with pytest.raises(RuntimeError, match="upstream_boom"):
        asyncio.run(pilot_err.run("walk forward"))
    assert "pilot_aborted" in stops

    # 2. Thread-safe request_cancel aborts slow in-flight VLM turn cleanly and halts.
    stops.clear()
    entered = threading.Event()

    async def slow_vlm(msgs: list[dict], tools: list[dict]) -> dict[str, Any]:
        entered.set()
        await asyncio.sleep(5.0)
        return {"role": "assistant", "content": "late"}

    pilot_cancel = NavPilot(
        capture_ticket=capture,
        vlm_turn=slow_vlm,
        raycaster=raycaster,
        ports=PilotActionPorts(
            dispatch_goal=lambda **kw: {"ok": True},
            stop_motion=lambda r: (stops.append(r), {"ok": True})[1],
        ),
        min_cycle_interval_s=0.0,
    )

    def _cancel_from_other_thread() -> None:
        assert entered.wait(timeout=2.0)
        pilot_cancel.request_cancel()

    t = threading.Thread(target=_cancel_from_other_thread, daemon=True)
    t.start()
    t0 = time.monotonic()
    res = asyncio.run(pilot_cancel.run("walk forward"))
    elapsed = time.monotonic() - t0
    t.join(timeout=1.0)
    assert elapsed < 1.5
    assert res.success is False
    assert "pilot_cancelled" in stops


def test_stop_defaults_false_and_context_no_fake_noop() -> None:
    vmap = RollingLidarVoxelMap(voxel_size_m=0.14)
    raycaster = LidarPixelRaycaster(vmap, support_height_m=0.45)
    ex = PilotToolExecutor(
        session_task_id="t1",
        raycaster=raycaster,
        ports=PilotActionPorts(dispatch_goal=lambda **kw: {"ok": True}, stop_motion=lambda r: {"ok": True}),
    )
    out = asyncio.run(ex.execute("stop", {}))
    assert out.terminal is True
    assert out.payload["success"] is False

    # Context manager preserves tool_call_id + reasoning_content, no fake noop, and caps images.
    ctx = AsyncContextManager(instruction="find exit", max_history_images=4)
    for idx in range(1, 6):
        ctx.append_step(
            HistoryStep(
                step_idx=idx,
                obs_id=f"obs_{idx}",
                pose_text=f"pose{idx}",
                view_image_urls=(f"data:image/jpeg;base64,IMG{idx}",),
                assistant_text=f"step {idx}",
                reasoning_content=f"chain {idx}",
                tool_name="noop" if idx == 1 else "wait",
                tool_args_json="{}" if idx == 1 else '{"seconds": 1.0, "reason": "door"}',
                tool_result_json='{"ok": true}',
                tool_call_id="" if idx == 1 else f"real_call_{idx}",
            )
        )
    p = Pose3D.from_xyz_rpy(6.0, 0.0, 0.0, 0.45, yaw=0.0)
    cur_ticket = ObservationTicket("obs_6", 6.0, p, (_view0(p),))
    msgs = ctx.build_messages(cur_ticket, current_view_urls=("data:image/jpeg;base64,CUR",))

    # Never fabricate fake "noop" tool call.
    for m in msgs:
        for tc in m.get("tool_calls") or []:
            assert tc["function"]["name"] != "noop"
    # Never emit consecutive user turns.
    for a, b in pairwise(msgs):
        assert not (a.get("role") == "user" and b.get("role") == "user")
    # Real tool_call_id and reasoning_content preserved.
    tool_msgs = [m for m in msgs if m.get("role") == "tool"]
    assert len(tool_msgs) == 4
    assert tool_msgs[-1]["tool_call_id"] == "real_call_5"
    asst_with_rc = [m for m in msgs if m.get("role") == "assistant" and m.get("reasoning_content")]
    assert len(asst_with_rc) == 5
    # History images capped at 4 (steps 2..5) + 1 current = 5 total (step 1 image trimmed).
    img_count = sum(
        1
        for m in msgs
        if isinstance(m.get("content"), list)
        for part in m["content"]
        if part.get("type") == "image_url"
    )
    assert img_count == 5


def test_motion_state_gate_estop_and_autonomy_veto() -> None:
    gate = MotionStateGate(RobotMotionState(estop_active=True))
    d1 = gate.check_move()
    assert d1.allowed is False and d1.reason == "estop_active"

    gate.sync_observation(RobotMotionState(estop_active=False, autonomy_allowed=False))
    d2 = gate.check_move()
    assert d2.allowed is False and d2.reason == "autonomy_mode_disabled"


# -- Phase 3: PilotModule, Host Wiring, Gateway, ModeController Interlock --


def test_pilot_module_host_wiring_and_estop_abort() -> None:
    # Verify full_stack_wire_specs includes PilotModule's 2 explicit wires.
    specs = full_stack_wire_specs(
        {"SlamAdapterModule", "camera", "host.bus", "nav.commands", "PilotModule", "GatewayModule"},
        driver_module="StubDriver",
        slam_profile="fastlio2",
        enable_semantic=True,
    )
    pairs = {(s.out_module, s.out_port, s.in_module, s.in_port) for s in specs}
    assert ("SlamAdapterModule", "odometry", "PilotModule", "odometry") in pairs
    assert ("PilotModule", "agent_message", "GatewayModule", "agent_message") in pairs

    class _StubSlam(Module, layer=1):
        odometry: Out[Odometry]
        lidar_scan: Out[PointCloud2]
        gnss_fusion_health: Out[dict]
        map_odom_tf: Out[dict]

    class _StubCamera(Module, layer=1):
        color_image: Out[Image]
        camera_info: Out[RuntimeCameraIntrinsics]

    class _StubHostBus(Module, layer=1):
        navigation_state: Out[NavigationState]
        navigation_goal_status: Out[NavigationGoalStatus]

    class _StubGateway(Module, layer=5):
        agent_message: In[dict]

        def __init__(self) -> None:
            super().__init__()
            self.events: list[dict[str, Any]] = []

        def setup(self) -> None:
            self.agent_message.subscribe(lambda m: self.events.append(m))

    class _StubNavCommands(Module, layer=3):
        runtime_id = "nav.commands"

        def __init__(self) -> None:
            super().__init__()
            self.goals: list[dict[str, Any]] = []
            self.stops: list[str] = []

        def send_goal(self, x: float, y: float, z: float, yaw: float | None, **kw: Any) -> dict[str, Any]:
            self.goals.append({"x": x, "y": y, "z": z, "yaw": yaw, **kw})
            return {"accepted": True, "task_id": kw["task_id"]}

        def stop_motion(self, reason: str = "stop") -> bool:
            self.stops.append(reason)
            return True

        def cancel_task(self, task_id: str, reason: str = "cancel") -> dict[str, Any]:
            return {"accepted": True}

    turn = {"n": 0}
    dispatched_evt = threading.Event()

    async def fake_vlm(msgs: list[dict], tools: list[dict]) -> dict[str, Any]:
        n = turn["n"]
        turn["n"] += 1
        if n == 0:
            return {
                "role": "assistant",
                "tool_calls": [
                    {
                        "id": "c0",
                        "type": "function",
                        "function": {"name": "move_pixel", "arguments": '{"obs_id": "obs_0001", "view_idx": 0, "u": 0.5, "v": 0.72}'},
                    }
                ],
            }
        dispatched_evt.set()
        await asyncio.sleep(5.0)
        return {"role": "assistant", "content": "done"}

    slam = _StubSlam()
    cam = _StubCamera()
    bus = _StubHostBus()
    gw = _StubGateway()
    nav_cmd = _StubNavCommands()
    pilot = PilotModule(vlm_turn_override=fake_vlm, min_cycle_interval_s=0.0)

    bp = HostBuilder()
    bp.add(slam, alias="SlamAdapterModule")
    bp.add(cam, alias="camera")
    bp.add(bus, alias="host.bus")
    bp.add(nav_cmd, alias="nav.commands")
    bp.add(pilot, alias="PilotModule")
    bp.add(gw, alias="GatewayModule")
    # Apply only the 2 PilotModule explicit wires; all other 7 ports rely on auto_wire()!
    bp.wire("SlamAdapterModule", "odometry", "PilotModule", "odometry")
    bp.wire("PilotModule", "agent_message", "GatewayModule", "agent_message")
    bp.auto_wire()

    system = bp.build()
    system.start()
    try:
        xs, ys = np.meshgrid(np.linspace(-1.0, 12.0, 80), np.linspace(-3.0, 3.0, 31))
        floor = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)]).astype(np.float32)
        slam.odometry.publish(
            Odometry(
                pose=Pose(position=Vector3(0.0, 0.0, 0.42), orientation=Quaternion(0.0, 0.0, 0.0, 1.0)),
                twist=Twist(),
                ts=10.0,
                frame_id="map",
            )
        )
        slam.lidar_scan.publish(PointCloud2(points=floor, ts=10.0, frame_id="map"))
        cam.camera_info.publish(RuntimeCameraIntrinsics(fx=160.0, fy=160.0, cx=80.0, cy=60.0, width=160, height=120))
        cam.color_image.publish(Image(data=np.full((120, 160, 3), 90, dtype=np.uint8), format=ImageFormat.BGR, ts=10.0))
        bus.navigation_state.publish(
            NavigationState(
                ts=10.0,
                boot_id="boot-1",
                sequence=1,
                control_mode=int(NavigationControlMode.AUTONOMY),
                lifecycle_state=int(NavigationLifecycle.IDLE),
                execution_state=int(NavigationExecutionState.IDLE),
                authority="autonomy",
            )
        )

        st = pilot.run_status()
        assert st["sensors"]["has_camera"] is True
        assert st["sensors"]["pose_samples"] >= 1
        assert st["sensors"]["lidar_voxels"] > 100

        started = pilot.start_run("walk to the lobby")
        assert started["ok"] is True and started["running"] is True
        assert dispatched_evt.wait(timeout=3.0)
        assert len(nav_cmd.goals) == 1
        assert nav_cmd.goals[0]["continue_motion"] is True
        assert any(e.get("phase") == "pilot_step" for e in gw.events)

        # Native E-STOP on navigation_state immediately aborts active Pilot run!
        bus.navigation_state.publish(
            NavigationState(
                ts=10.5,
                boot_id="boot-1",
                sequence=2,
                control_mode=int(NavigationControlMode.AUTONOMY),
                lifecycle_state=int(NavigationLifecycle.IDLE),
                execution_state=int(NavigationExecutionState.IDLE),
                authority="estop",
            )
        )
        deadline = time.monotonic() + 2.0
        while pilot.run_status()["running"] and time.monotonic() < deadline:
            time.sleep(0.02)
        assert pilot.run_status()["running"] is False
        assert any(s in {"pilot_cancelled", "pilot_aborted"} for s in nav_cmd.stops)

        # Map clear wipes pose buffer and LiDAR voxel map cleanly.
        pilot.reset_for_map_clear("map_clear")
        st_after = pilot.run_status()
        assert st_after["sensors"]["pose_samples"] == 0
        assert st_after["sensors"]["lidar_voxels"] == 0
    finally:
        system.stop()


def test_gateway_pilot_routes_guards_and_mode_controller_step2_interlock(tmp_path) -> None:
    class _StubPilot:
        def __init__(self) -> None:
            self.running = False
            self.stop_reasons: list[str] = []
            self.estop_reasons: list[str] = []

        def start_run(self, instruction: str, body: dict[str, Any]) -> dict[str, Any]:
            self.running = True
            return {"ok": True, "running": True, "run_id": "pilot-1", "instruction": instruction}

        def stop_run(self, reason: str = "operator_stop") -> dict[str, Any]:
            self.running = False
            self.stop_reasons.append(reason)
            return {"ok": True, "running": False, "reason": reason}

        def cancel_all_for_estop(self, reason: str = "estop") -> None:
            self.running = False
            self.estop_reasons.append(reason)

        def run_status(self) -> dict[str, Any]:
            return {"running": self.running, "run_id": "pilot-1" if self.running else None}

    pilot = _StubPilot()

    class _FakeGw:
        def __init__(self) -> None:
            self._state_lock = threading.RLock()
            self._mode = "manual"
            self._navigation_state = None
            self._lease = ControlLease()
            self._all_modules = {"PilotModule": pilot}
            self._pilot_runtime = pilot
            self._openxnav_runtime = pilot
            self._mode_controller = SimpleNamespace(
                current_mode=lambda: SimpleNamespace(mode="teleop_avoid", switching=False)
            )
            self._compiled_env = "sim"
            self._compiled_product = "nav"
            self._compiled_product_session_id = "s1"

        def _run_control_command(self, name: str, body: Any, fn: Any, **kw: Any) -> Any:
            return fn()

    gw = _FakeGw()
    app = FastAPI()
    register_command_routes(app, gw, profile="compact")
    client = TestClient(app)

    # 1. Rejected with 409 when mode is teleop_avoid instead of nav.
    r_mode = client.post("/api/v1/agent/pilot/start", json={"instruction": "go lobby"})
    assert r_mode.status_code == 409
    assert r_mode.json()["error"] == "pilot_requires_nav_mode"

    # 2. Switch stub mode to nav -> rejected with 409 if E-STOP is latched.
    gw._mode_controller = SimpleNamespace(
        current_mode=lambda: SimpleNamespace(mode="nav", switching=False)
    )
    gw._mode = "estop"
    r_estop = client.post("/api/v1/agent/pilot/start", json={"instruction": "go lobby"})
    assert r_estop.status_code == 409
    assert r_estop.json()["error"] == "safety_stop"

    # 3. Clear E-STOP -> starts and stops cleanly via /api/v1/agent/pilot/*.
    gw._mode = "manual"
    r_ok = client.post("/api/v1/agent/pilot/start", json={"instruction": "go lobby"})
    assert r_ok.status_code == 200
    assert r_ok.json()["running"] is True
    assert client.get("/api/v1/agent/pilot/status").json()["running"] is True
    r_stop = client.post("/api/v1/agent/pilot/stop", json={"reason": "user_done"})
    assert r_stop.status_code == 200
    assert pilot.stop_reasons == ["user_done"]

    # 4. Gateway stop_motion cancels active PilotModule too.
    pilot.running = True
    cancel_active_tasks_for_estop(gw, reason="motion_stop")
    assert pilot.running is False
    assert "motion_stop" in pilot.estop_reasons

    # 5. RuntimeModeController Step-2 interlock:
    #    - 409 blocked in Step 1 (recording active) must NOT stop Pilot!
    #    - Step 2 MUST stop Pilot BEFORE nav.stop_motion!
    import json

    order: list[str] = []
    recording_active = {"flag": True}
    nav_status_path = tmp_path / "nav.status.json"

    class _FakeNav:
        def stop_motion(self, reason: str = "stop", *, request_id: str | None = None) -> bool:
            order.append(f"nav_stop:{reason}")
            nav_status_path.write_text(
                json.dumps(
                    {
                        "stamp_s": time.time(),
                        "motion_stop_evidence": {"request_id": request_id, "state": "CONFIRMED"},
                    }
                ),
                encoding="utf-8",
            )
            return True

        def slam_command(self, action: str, **kw: Any) -> dict[str, Any]:
            return {"success": True}

        def configure_mode(self, **kw: Any) -> dict[str, Any]:
            return {"accepted": True}

    def _rec_check() -> None:
        if recording_active["flag"]:
            raise ModeSwitchError("recording_in_progress", "recording active", status_code=409)

    from lingtu.mode_controller import MAP_ACTIVATION_TOKEN_SCHEMA

    ctrl = RuntimeModeController(
        env="sim",
        initial_mode="nav",
        nav_commands=_FakeNav(),
        recording_check=_rec_check,
        map_activator=lambda op, operand, timeout: {
            "schema_version": MAP_ACTIVATION_TOKEN_SCHEMA,
            "operation": op,
            "accepted": True,
        },
        pre_motion_stop=lambda reason: order.append(f"pilot_stop:{reason}"),
        environment={"LINGTU_NAV_STATUS_FILE": str(nav_status_path)},
        desired_state_path=tmp_path / "desired.json",
    )

    # Blocked in Step 1 -> pilot_stop NOT invoked.
    with pytest.raises(ModeSwitchError) as exc_info:
        ctrl.switch_mode("teleop_avoid")
    assert exc_info.value.status_code == 409
    assert order == []

    # Step 1 passes -> pilot_stop invoked strictly BEFORE nav_stop.
    recording_active["flag"] = False
    state = ctrl.switch_mode("teleop_avoid")
    assert state.mode == "teleop_avoid"
    assert len(order) >= 2
    assert order[0].startswith("pilot_stop:")
    assert order[1].startswith("nav_stop:")

    # Also verify attach_module_refs binds _pilot_runtime & _openxnav_runtime.
    gw2 = SimpleNamespace(_all_modules={})
    gw2.localization = SimpleNamespace(bind=lambda _: None)
    attach_module_refs(gw2, {"PilotModule": pilot})
    assert gw2._pilot_runtime is pilot
    assert gw2._openxnav_runtime is pilot
    assert callable(ensure_mode_controller)
    assert callable(stop_motion)

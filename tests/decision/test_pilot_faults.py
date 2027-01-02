"""L2 tests (TC-L2-01 .. TC-L2-08): async dynamics, overshoot guard, interrupts, and faults."""

from __future__ import annotations

import asyncio
import math
import threading
import time
from itertools import pairwise
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest

from decision.llm.client import FallbackLLMClient, LLMConfig, LLMError
from decision.llm.doso_gateway import DosoGatewayClient
from decision.modules.llm import LLMModule
from decision.pilot import (
    CameraIntrinsics,
    CameraView,
    LidarPixelRaycaster,
    NavPilot,
    ObservationTicket,
    PilotActionPorts,
    PilotToolExecutor,
    Pose3D,
    RollingLidarVoxelMap,
    build_camera_extrinsic,
    make_llm_client_vlm_fn,
)


def _floor_raycaster() -> LidarPixelRaycaster:
    xs, ys = np.meshgrid(np.linspace(-10.0, 40.0, 200), np.linspace(-6.0, 6.0, 49))
    vmap = RollingLidarVoxelMap(voxel_size_m=0.14)
    vmap.ingest_world_points(np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)]), robot_xyz=(0.0, 0.0, 0.42), stamp_s=0.0)
    return LidarPixelRaycaster(vmap, support_height_m=0.42)


def _view(pose: Pose3D, view_idx: int = 0, name: str = "front", yaw_off: float = 0.0) -> CameraView:
    img = np.full((120, 160, 3), 100, dtype=np.uint8)
    intr = CameraIntrinsics.from_hfov(160, 120, 90.0)
    T = build_camera_extrinsic(pose, mount_offset_body_m=(0.0, 0.0, 0.45), view_yaw_rad=yaw_off)
    return CameraView(view_idx=view_idx, name=name, image_bgr=img, intrinsics=intr, T_world_cam=T)


# TC-L2-01: High VLM latency behind-robot overshoot protection (D-03a).
def test_l2_behind_robot_overshoot_guard() -> None:
    rc = _floor_raycaster()
    dispatched: list[dict[str, Any]] = []
    # Capture pose at x=0.0; during 4s VLM reasoning robot advances to x=4.8 m at 1.2 m/s.
    cur = {"pose": Pose3D.from_xyz_rpy(4.0, 4.8, 0.0, 0.42, yaw=0.0)}
    ex = PilotToolExecutor(
        session_task_id="async-1",
        raycaster=rc,
        ports=PilotActionPorts(
            dispatch_goal=lambda **kw: (dispatched.append(kw), {"ok": True})[1],
            stop_motion=lambda r: {"ok": True},
            current_pose=lambda: cur["pose"],
        ),
    )
    cap_pose = Pose3D.from_xyz_rpy(0.0, 0.0, 0.0, 0.42, yaw=0.0)
    ticket = ObservationTicket("obs_0", 0.0, cap_pose, (_view(cap_pose), _view(cap_pose, 2, "back", math.pi)))
    ex.register_ticket(ticket)

    # Pixel v=0.72 hits ground at x ~ 2.0 m ahead of cap_pose, which is now 2.8 m BEHIND cur_pose (4.8 m)!
    out_stale = asyncio.run(ex.execute("move_pixel", {"obs_id": "obs_0", "view_idx": 0, "u": 0.5, "v": 0.72}))
    assert out_stale.ok is True
    assert out_stale.payload.get("skipped_stale_behind_robot") is True
    assert len(dispatched) == 0

    # Farther goal at x ~ 8.5 m (v=0.55) is still ahead of cur_pose (4.8 m) -> dispatches normally!
    out_ahead = asyncio.run(ex.execute("move_pixel", {"obs_id": "obs_0", "view_idx": 0, "u": 0.5, "v": 0.55}))
    assert out_ahead.ok is True
    assert out_ahead.payload.get("skipped_stale_behind_robot") is not True
    assert len(dispatched) == 1

    # Lateral doorway turn (1.8, 3.5) while robot moved to (2.0, 0.0) has large cross-track error -> must NOT skip!
    cur["pose"] = Pose3D.from_xyz_rpy(2.0, 2.0, 0.0, 0.42, yaw=0.0)
    # Left-side view (+Y) clicking floor near (x=1.8, y=3.5): use left view (yaw=+pi/2) slightly right of center.
    left_v = _view(cap_pose, 3, "left", math.pi / 2.0)
    ticket_lat = ObservationTicket("obs_lat", 0.0, cap_pose, (left_v,))
    ex.register_ticket(ticket_lat)
    out_lat = asyncio.run(ex.execute("move_pixel", {"obs_id": "obs_lat", "view_idx": 3, "u": 0.72, "v": 0.62}))
    assert out_lat.ok is True
    assert out_lat.payload.get("skipped_stale_behind_robot") is not True
    assert len(dispatched) == 2

    # Stationary intentional backward click (view_idx=2, moved=0 m) is never blocked!
    cur["pose"] = cap_pose
    out_back = asyncio.run(ex.execute("move_pixel", {"obs_id": "obs_0", "view_idx": 2, "u": 0.5, "v": 0.72}))
    assert out_back.ok is True
    assert len(dispatched) == 3


# TC-L2-01b: Frozen camera (capture_ticket -> None) brakes immediately and aborts without burning steps (VG-3).
def test_l2_frozen_camera_brakes() -> None:
    rc = _floor_raycaster()
    holds: list[tuple[str, bool]] = []
    stops: list[str] = []

    async def never_vlm(msgs: list[dict], tools: list[dict]) -> dict[str, Any]:
        raise AssertionError("VLM must not be called while camera is frozen")

    pilot = NavPilot(
        capture_ticket=lambda: None,
        vlm_turn=never_vlm,
        raycaster=rc,
        ports=PilotActionPorts(
            dispatch_goal=lambda **kw: {"ok": True},
            stop_motion=lambda r: (stops.append(r), {"ok": True})[1],
            hold_motion=lambda r, lock: (holds.append((r, lock)), {"ok": True})[1],
        ),
        max_steps=10,
        sensor_hold_delay_s=0.05,
        sensor_unavailable_timeout_s=0.20,
        min_cycle_interval_s=0.0,
    )
    res = asyncio.run(pilot.run("frozen camera test"))
    assert res.success is False
    assert res.summary == "camera_unavailable"
    assert res.steps_executed == 0
    assert ("camera_stale_hold", True) in holds
    assert "pilot_camera_unavailable" in stops


# TC-L2-02: 20-step zero-wait hot-swap continuity with single task_id.
def test_l2_zero_wait_hotswap_continuity() -> None:
    rc = _floor_raycaster()
    dispatched: list[dict[str, Any]] = []
    step_n = {"n": 0}

    def capture() -> ObservationTicket:
        n = step_n["n"]
        step_n["n"] += 1
        p = Pose3D.from_xyz_rpy(float(n), float(n) * 0.5, 0.0, 0.42, yaw=0.0)
        return ObservationTicket(f"obs_{n:03d}", float(n), p, (_view(p),))

    turn = {"k": 0}

    async def vlm(msgs: list[dict], tools: list[dict]) -> dict[str, Any]:
        k = turn["k"]
        turn["k"] += 1
        if k >= 20:
            return {"role": "assistant", "tool_calls": [{"id": f"c{k}", "type": "function", "function": {"name": "stop", "arguments": '{"success": true, "summary": "ok"}'}}]}
        return {"role": "assistant", "tool_calls": [{"id": f"c{k}", "type": "function", "function": {"name": "move_pixel", "arguments": f'{{"obs_id": "obs_{k:03d}", "view_idx": 0, "u": 0.5, "v": 0.72}}'}}]}

    pilot = NavPilot(
        capture_ticket=capture,
        vlm_turn=vlm,
        raycaster=rc,
        ports=PilotActionPorts(
            dispatch_goal=lambda **kw: (dispatched.append(kw), {"ok": True})[1],
            stop_motion=lambda r: {"ok": True},
        ),
        min_cycle_interval_s=0.0,
    )
    res = asyncio.run(pilot.run("cruise"))
    assert res.success is True and res.total_wait_s == 0.0
    assert len(dispatched) == 20
    assert len({d["task_id"] for d in dispatched}) == 1
    assert all(d["continue_motion"] is True for d in dispatched)


# TC-L2-03: wait(10.0) wakes and stops within < 100 ms on cross-thread cancel.
def test_l2_wait_interrupt_under_100ms() -> None:
    rc = _floor_raycaster()
    stops: list[str] = []
    in_wait = threading.Event()

    def capture() -> ObservationTicket:
        p = Pose3D.from_xyz_rpy(1.0, 0.0, 0.0, 0.42, yaw=0.0)
        return ObservationTicket("obs_w", 1.0, p, (_view(p),))

    def hold_motion(reason: str, lock: bool) -> dict[str, Any]:
        if lock:
            in_wait.set()
        return {"ok": True}

    async def vlm(msgs: list[dict], tools: list[dict]) -> dict[str, Any]:
        return {"role": "assistant", "tool_calls": [{"id": "cw", "type": "function", "function": {"name": "wait", "arguments": '{"seconds": 10.0, "reason": "traffic_light"}'}}]}

    pilot = NavPilot(
        capture_ticket=capture,
        vlm_turn=vlm,
        raycaster=rc,
        ports=PilotActionPorts(
            dispatch_goal=lambda **kw: {"ok": True},
            stop_motion=lambda r: (stops.append(r), {"ok": True})[1],
            hold_motion=hold_motion,
        ),
        min_cycle_interval_s=0.0,
    )
    cancel_ts = {"t": 0.0}

    def _trigger() -> None:
        assert in_wait.wait(timeout=2.0)
        time.sleep(0.03)
        cancel_ts["t"] = time.monotonic()
        pilot.request_cancel()

    th = threading.Thread(target=_trigger, daemon=True)
    th.start()
    res = asyncio.run(pilot.run("wait at crosswalk"))
    wake_ms = (time.monotonic() - cancel_ts["t"]) * 1000.0
    th.join(timeout=1.0)
    assert res.cancelled is True
    assert wake_ms < 100.0, f"expected wait interrupt < 100 ms, got {wake_ms:.1f} ms"
    assert "pilot_cancelled" in stops


# TC-L2-04: Consecutive noop / sky-miss / nav-reject fuse halts safely (D-03c).
@pytest.mark.parametrize("mode", ["noop", "sky_miss", "nav_reject"])
def test_l2_consecutive_failure_fuse(mode: str) -> None:
    rc = _floor_raycaster()
    stops: list[str] = []

    def capture() -> ObservationTicket:
        p = Pose3D.from_xyz_rpy(1.0, 0.0, 0.0, 0.42, yaw=0.0)
        return ObservationTicket("obs_f", 1.0, p, (_view(p),))

    async def vlm(msgs: list[dict], tools: list[dict]) -> dict[str, Any]:
        if mode == "noop":
            return {"role": "assistant", "content": "just chatting"}
        v_coord = 0.05 if mode == "sky_miss" else 0.72
        return {
            "role": "assistant",
            "tool_calls": [
                {"id": "cf", "type": "function", "function": {"name": "move_pixel", "arguments": f'{{"obs_id": "obs_f", "view_idx": 0, "u": 0.5, "v": {v_coord}}}'}}
            ],
        }

    pilot = NavPilot(
        capture_ticket=capture,
        vlm_turn=vlm,
        raycaster=rc,
        ports=PilotActionPorts(
            dispatch_goal=lambda **kw: {"ok": False, "accepted": False, "reason": "blocked"} if mode == "nav_reject" else {"ok": True},
            stop_motion=lambda r: (stops.append(r), {"ok": True})[1],
        ),
        max_steps=120,
        max_consecutive_failures=3,
        min_cycle_interval_s=0.0,
    )
    res = asyncio.run(pilot.run("test fuse"))
    assert res.success is False
    assert res.steps_executed == 3
    assert res.summary.startswith("consecutive_failures:")
    assert "pilot_consecutive_failures" in stops


# TC-L2-05: 60-step long-horizon async compaction bounds images and keeps valid roles.
def test_l2_long_horizon_compaction_60_steps() -> None:
    rc = _floor_raycaster()
    step_n = {"n": 0}
    max_imgs_seen = {"n": 0}

    def capture() -> ObservationTicket:
        n = step_n["n"]
        step_n["n"] += 1
        p = Pose3D.from_xyz_rpy(float(n), float(n) * 0.2, 0.0, 0.42, yaw=0.0)
        return ObservationTicket(f"obs_{n:03d}", float(n), p, (_view(p),))

    turn = {"k": 0}

    async def vlm(msgs: list[dict], tools: list[dict]) -> dict[str, Any]:
        # Verify no consecutive user turns and bounded image count on every single step.
        for a, b in pairwise(msgs):
            assert not (a.get("role") == "user" and b.get("role") == "user")
        n_imgs = sum(1 for m in msgs if isinstance(m.get("content"), list) for pt in m["content"] if pt.get("type") == "image_url")
        max_imgs_seen["n"] = max(max_imgs_seen["n"], n_imgs)
        k = turn["k"]
        turn["k"] += 1
        if k >= 59:
            return {"role": "assistant", "tool_calls": [{"id": f"c{k}", "type": "function", "function": {"name": "stop", "arguments": '{"success": true, "summary": "done60"}'}}]}
        return {"role": "assistant", "tool_calls": [{"id": f"c{k}", "type": "function", "function": {"name": "move_pixel", "arguments": f'{{"obs_id": "obs_{k:03d}", "view_idx": 0, "u": 0.5, "v": 0.72}}'}}]}

    async def slow_sum(digest: str) -> str:
        await asyncio.sleep(0.01)
        return f"Memory summary ({len(digest)}B)"

    pilot = NavPilot(
        capture_ticket=capture,
        vlm_turn=vlm,
        raycaster=rc,
        ports=PilotActionPorts(dispatch_goal=lambda **kw: {"ok": True}, stop_motion=lambda r: {"ok": True}),
        max_steps=80,
        min_cycle_interval_s=0.0,
        trigger_compaction_steps=10,
        keep_recent_steps=4,
    )
    res = asyncio.run(pilot.run("long city run", summarizer=slow_sum))
    assert res.success is True
    assert res.steps_executed == 60
    assert res.compaction_count >= 4
    assert max_imgs_seen["n"] <= 25  # 24 history cap + 1 current


# TC-L2-06: FallbackLLMClient failover on 429/502 + single-front-view retry trimming.
def test_l2_fallback_and_front_view_retry() -> None:
    class _Client:
        config = LLMConfig(backend="mock")

        def __init__(self, exc: Exception | None = None, reply: dict[str, Any] | None = None) -> None:
            self._exc = exc
            self._reply = reply or {"role": "assistant", "content": "ok"}
            self.last_usage = {"prompt_tokens": 5, "completion_tokens": 2}

        async def chat_with_tools(self, messages: list[dict], tools: list[dict], **kw: Any) -> dict[str, Any]:
            if self._exc is not None:
                raise self._exc
            return self._reply

    fb = FallbackLLMClient(
        _Client(exc=LLMError("HTTP 502 bad gateway")),  # type: ignore[arg-type]
        [_Client(reply={"role": "assistant", "content": "backup_ok"})],  # type: ignore[arg-type]
    )
    out = asyncio.run(fb.chat_with_tools([{"role": "user", "content": "go"}], []))
    assert out["content"] == "backup_ok" and fb.fallback_count == 1

    # make_llm_client_vlm_fn trims 4-view turn down to 1 front image on retry.
    seen_img_counts: list[int] = []

    class _RetryClient:
        async def chat_with_tools(self, messages: list[dict], tools: list[dict], **kw: Any) -> dict[str, Any]:
            imgs = sum(1 for p in messages[-1]["content"] if p.get("type") == "image_url")
            seen_img_counts.append(imgs)
            if len(seen_img_counts) == 1:
                raise TimeoutError("first call timed out")
            return {"role": "assistant", "content": "retried"}

    vlm_fn = make_llm_client_vlm_fn(_RetryClient(), step_timeout_s=5.0)
    four_img_msg = [
        {
            "role": "user",
            "content": [
                {"type": "text", "text": "obs"},
                *[{"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,V{i}"}} for i in range(4)],
            ],
        }
    ]
    res = asyncio.run(vlm_fn(four_img_msg, []))
    assert res["content"] == "retried"
    assert seen_img_counts == [4, 1]


# TC-L2-07: DosoGatewayClient 401 token refresh mid-run without dropping navigation.
def test_l2_doso_401_mid_navigation_recovery(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("DOSO_VOICE_GATEWAY_URL", "https://gw.example.com")
    monkeypatch.setenv("DOSO_DEVICE_ID", "robot-9")
    client = DosoGatewayClient(LLMConfig(backend="doso_gateway", model="nav_plan"))

    class _Stream:
        def __init__(self, chunk: Any) -> None:
            self._c = chunk

        def __aiter__(self):
            async def _g():
                yield self._c

            return _g()

        async def close(self) -> None:
            return None

    tok_calls = {"n": 0}
    api_calls = {"n": 0}
    monkeypatch.setattr(client, "_resolve_token", lambda: (tok_calls.__setitem__("n", tok_calls["n"] + 1), f"doso1.t.{tok_calls['n']}")[1])

    class _Err401(Exception):
        status_code = 401

    class _FakeComp:
        async def create(self, **kw: Any) -> Any:
            api_calls["n"] += 1
            if api_calls["n"] == 2:
                raise _Err401("401 expired")
            name = "move_pixel" if api_calls["n"] == 1 else "stop"
            args = '{"obs_id": "obs_0", "view_idx": 0, "u": 0.5, "v": 0.72}' if name == "move_pixel" else '{"success": true, "summary": "arrived"}'
            frag = SimpleNamespace(index=0, id=f"c{api_calls['n']}", type="function", function=SimpleNamespace(name=name, arguments=args))
            chunk = SimpleNamespace(usage=None, choices=[SimpleNamespace(delta=SimpleNamespace(content="", tool_calls=[frag]), finish_reason="tool_calls")])
            return _Stream(chunk)

    client._client = SimpleNamespace(api_key="init", chat=SimpleNamespace(completions=_FakeComp()))
    client._active_token = "init"

    rc = _floor_raycaster()
    pilot = NavPilot(
        capture_ticket=lambda: ObservationTicket("obs_0", 1.0, Pose3D.from_xyz_rpy(1.0, 0.0, 0.0, 0.42), (_view(Pose3D.from_xyz_rpy(1.0, 0.0, 0.0, 0.42)),)),
        vlm_turn=make_llm_client_vlm_fn(client, step_timeout_s=5.0),
        raycaster=rc,
        ports=PilotActionPorts(dispatch_goal=lambda **kw: {"ok": True}, stop_motion=lambda r: {"ok": True}),
        min_cycle_interval_s=0.0,
    )
    res = asyncio.run(pilot.run("walk with 401 refresh"))
    assert res.success is True
    assert api_calls["n"] == 3
    assert tok_calls["n"] >= 3


# TC-L2-08: LLMModule concurrent chat_with_tools, circuit open, and half-open recovery.
def test_l2_llm_breaker_recovery() -> None:
    mod = LLMModule(backend="mock")

    class _StubToolClient:
        def __init__(self) -> None:
            self.fail = False
            self.last_usage = {"prompt_tokens": 8, "completion_tokens": 4}

        async def chat_with_tools(self, messages: list[dict], tools: list[dict], **kw: Any) -> dict[str, Any]:
            await asyncio.sleep(0.01)
            if self.fail:
                raise TimeoutError("upstream timeout")
            return {"role": "assistant", "content": "ok"}

    stub = _StubToolClient()
    mod._client = stub
    mod._cb_threshold = 2
    mod._cb_cooldown = 0.05

    async def _run_batch() -> None:
        outs = await asyncio.gather(*[mod.chat_with_tools([{"role": "user", "content": f"q{i}"}], []) for i in range(4)])
        assert len(outs) == 4
        snap = mod.telemetry_snapshot()
        assert snap["calls"] == 4 and snap["prompt_tokens"] == 32 and snap["completion_tokens"] == 16

        stub.fail = True
        for _ in range(2):
            with pytest.raises(TimeoutError):
                await mod.chat_with_tools([{"role": "user", "content": "fail"}], [])
        assert mod.telemetry_snapshot()["circuit_breaker"] == "open"
        with pytest.raises(LLMError, match="Circuit breaker open"):
            await mod.chat_with_tools([{"role": "user", "content": "blocked"}], [])

        # Wait past cooldown -> half-open probe succeeds and closes circuit.
        await asyncio.sleep(0.07)
        assert mod.telemetry_snapshot()["circuit_breaker"] == "half-open"
        stub.fail = False
        recovered = await mod.chat_with_tools([{"role": "user", "content": "probe"}], [])
        assert recovered["content"] == "ok"
        assert mod.telemetry_snapshot()["circuit_breaker"] == "closed"

    asyncio.run(_run_batch())
    assert mod._in_flight == 0

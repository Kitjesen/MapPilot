"""Integration tests for persistent scene memory, dynamic verification window, and Agent world tools."""

from __future__ import annotations

import asyncio
import json
import math
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from decision.modules.agent_planner import AgentPlannerModule
from decision.modules.semantic_planner import SemanticPlannerModule
from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.verification import TargetVerification
from decision.tasks.agent import AgentLoop
from decision.tasks.world_tools import ToolVisualOutput
from nav.services.goals import GoalService
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import NavigationCommandKind, NavigationCommandReceipt, NavigationState
from runtime.msgs.semantic import SceneGraph, SemanticObservation
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat
from tests.decision.test_semantic_target_verification import _Commands


class _HarnessCommands(_Commands):
    def send_goal(self, x, y, z, yaw, *, task_id, request_id, acceptance_radius_m=None, continue_motion=False, **kwargs):
        del kwargs
        return super().send_goal(
            x, y, z, yaw,
            task_id=task_id,
            request_id=request_id,
            acceptance_radius_m=acceptance_radius_m,
            continue_motion=continue_motion,
        )


def _cam_matrix(rx: float = 0.0, ry: float = 0.0, rz: float = 0.87) -> np.ndarray:
    return np.array(
        [
            [0.0, 0.0, 1.0, rx],
            [-1.0, 0.0, 0.0, ry],
            [0.0, -1.0, 0.0, rz],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


@pytest.fixture
def replay_now(monkeypatch):
    # The burst was captured before replay. Encoding and SQLite I/O must not age its frames.
    now = time.time()
    clock = Mock(wraps=time)
    clock.time.return_value = now
    monkeypatch.setattr("decision.modules.semantic_planner.time", clock)
    return now


def _obs_msg(
    ts: float,
    seq: int,
    *,
    rx: float = 0.0,
    ry: float = 0.0,
    rz: float = 0.87,
    map_id: str = "map-a",
    content_epoch: int = 1,
) -> SemanticObservation:
    bgr = np.full((240, 320, 3), 110, dtype=np.uint8)
    depth = np.full((240, 320), 2.0, dtype=np.float32)
    intrinsics = CameraIntrinsics(fx=260.0, fy=260.0, cx=160.0, cy=120.0, width=320, height=240)
    pose = PoseStamped(Pose(Vector3(rx, ry, rz), Quaternion.from_yaw(0.0)), frame_id="map", ts=ts)
    return SemanticObservation(
        product_session_id="test-session",
        sequence=seq,
        source_ts=ts,
        completed_ts=ts,
        source_generation=1,
        map_id=map_id,
        content_epoch=content_epoch,
        status="negative",
        reason="test",
        image=Image(bgr, format=ImageFormat.BGR, ts=ts),
        depth=Image(depth, format=ImageFormat.DEPTH_F32, ts=ts),
        camera_info=intrinsics,
        robot_pose=pose,
        map_from_camera=_cam_matrix(rx, ry, rz),
        scene_graph=SceneGraph(objects=[], ts=ts, frame_id="map", map_id=map_id, content_epoch=content_epoch),
    )


def test_persistent_memory_and_memory_seed_and_rejection_radius():
    commands = _HarnessCommands()
    goals = GoalService(command_module="nav.commands", product_session_id="test-session")
    goals.on_system_modules({"nav.commands": commands})
    goals.setup()
    planner = SemanticPlannerModule(
        map_query=SimpleNamespace(),
        product_session_id="test-session",
        approach_distance=0.72,
        visual_search=True,
        allow_live_mapless=True,
        persist_scene_memory=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.commands": commands, "nav.goals": goals})
    planner.setup()
    planner.nav_command.subscribe(goals.goal_command._deliver)
    goals.goal_status.subscribe(planner.goal_status._deliver)
    goals.task_status.subscribe(planner.navigation_goal_status._deliver)
    try:
        nav_state = NavigationState(
            boot_id="b1",
            map_id="map-a",
            map_content_epoch=1,
            sequence=1,
            frame_id="map",
            ts=time.time(),
        )
        goals.navigation_state._deliver(nav_state)
        planner.navigation_state._deliver(nav_state)
        obs1 = _obs_msg(time.time(), 1, rx=0.0, ry=0.0)
        planner.record_view_snapshot(obs1, landmarks=[{"label": "chair", "point_norm": [500, 500], "conf": 0.9}])
        assert len(planner.world_memory.query_landmarks("chair")) == 1
        assert len(planner.world_memory.snapshots) == 1

        # New instruction in the same map context preserves persistent world memory
        planner.submit_owned_instruction("find sofa", "owner-1")
        assert len(planner.world_memory.query_landmarks("chair")) == 1
        assert len(planner.world_memory.snapshots) == 1

        # Second instruction finds remembered chair directly and queues observation approach
        planner.submit_owned_instruction("find chair", "owner-2")
        planner.observation._deliver(_obs_msg(time.time(), 2, rx=0.0, ry=0.0))
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and not commands.goals:
            time.sleep(0.02)
        assert len(commands.goals) >= 1
        assert any(oid.startswith("memory-target-") for oid in planner._object_candidates)

        # Adjacent armchair mismatch at (5.0, 0.0, 0.5) must NOT reject sofa at (5.0, 1.6, 0.5)
        planner._visual_rejected_positions.append((5.0, 0.0, 0.5))
        assert planner._visual_candidate_already_rejected((5.4, 0.0, 0.5)) is True
        assert planner._visual_candidate_already_rejected((5.0, 1.6, 0.5)) is False

        # Changing map_id clears persistent world memory
        planner.navigation_state._deliver(
            NavigationState(
                boot_id="b1",
                map_id="map-b",
                map_content_epoch=1,
                sequence=2,
                frame_id="map",
                ts=time.time(),
            )
        )
        assert planner.world_memory.nodes == []
        assert planner.world_memory.snapshots == []
    finally:
        planner.stop()
        goals.stop()


def test_dynamic_verification_window_follows_selected_standoff():
    planner = SemanticPlannerModule(
        map_query=SimpleNamespace(),
        product_session_id="test-session",
        approach_distance=0.72,
        visual_search=True,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.setup()
    try:
        obs = _obs_msg(time.time(), 1, rx=0.0, ry=0.0)
        planner._latest_observation = obs
        planner._observation_image = obs.image
        planner._current_robot_pose = obs.robot_pose
        planner._current_scene_graph = obs.scene_graph
        tgt = ObjectTarget("tv-1", "television", (2.5, 0.0, 1.45))
        planner._visual_grounded_targets["tv-1"] = tgt
        state = TargetVerification("t1", 0, "find television", tgt, obs.source_ts - 1.0, time.monotonic() + 10.0)
        planner._active_target_standoff_m = 1.82
        assert planner._verification_observation(state) is not None
    finally:
        planner.stop()


def test_agent_loop_visual_tool_attachment_is_bounded_and_safe():
    seen_messages: list[list[dict]] = []
    calls = iter([
        {"tool_calls": [{"id": "c1", "type": "function", "function": {"name": "render_topdown_map", "arguments": "{}"}}]},
        {"tool_calls": [{"id": "c2", "type": "function", "function": {"name": "inspect_view", "arguments": "{}"}}]},
        {"tool_calls": [{"id": "c3", "type": "function", "function": {"name": "inspect_view", "arguments": "{}"}}]},
        {"tool_calls": [{"id": "c4", "type": "function", "function": {"name": "done", "arguments": '{"summary":"ok","success":true}'}}]},
    ])

    class _VisionStub:
        supports_vision = True

        async def chat_with_tools(self, messages, tools=None):
            del tools
            seen_messages.append(json.loads(json.dumps(messages)))
            return next(calls)

    dummy_img = np.zeros((120, 160, 3), dtype=np.uint8)
    loop = AgentLoop(
        llm_client=_VisionStub(),
        tool_registry={},
        tool_list=[],
        context_fn=lambda: {
            "robot_x": 0.0, "robot_y": 0.0, "nav_status": "IDLE",
            "visible_objects": "none", "memory_context": "none", "camera_available": True,
        },
        tool_handlers={
            "render_topdown_map": lambda focus_room="", range_m=12.0: ToolVisualOutput('{"ok":true}', (("td", dummy_img),)),
            "inspect_view": lambda source="live", bbox_norm=None, question="": ToolVisualOutput('{"ok":true}', (("zoom", dummy_img),)),
        },
        max_steps=6,
    )
    state = asyncio.run(loop.run("inspect the room"))
    assert state.completed is True and not state.failure_reason

    tool_msgs = [m for m in state.messages if m.get("role") == "tool"]
    assert all(isinstance(m["content"], str) for m in tool_msgs)
    visual_user_msgs = [
        m for m in state.messages
        if m.get("role") == "user"
        and isinstance(m.get("content"), list)
        and any(isinstance(p, dict) and str(p.get("text", "")).startswith("[Visual tool output:") for p in m["content"])
    ]
    assert len(visual_user_msgs) <= 2

    # Non-vision LLM should NOT receive image_url parts
    non_vision_calls = iter([
        {"tool_calls": [{"id": "n1", "type": "function", "function": {"name": "render_topdown_map", "arguments": "{}"}}]},
        {"tool_calls": [{"id": "n2", "type": "function", "function": {"name": "done", "arguments": '{"summary":"ok","success":true}'}}]},
    ])

    class _TextOnlyStub:
        supports_vision = False

        async def chat_with_tools(self, messages, tools=None):
            del messages, tools
            return next(non_vision_calls)

    loop_txt = AgentLoop(
        llm_client=_TextOnlyStub(),
        tool_registry={},
        tool_list=[],
        context_fn=lambda: {
            "robot_x": 0.0, "robot_y": 0.0, "nav_status": "IDLE",
            "visible_objects": "none", "memory_context": "none", "camera_available": True,
        },
        tool_handlers={
            "render_topdown_map": lambda focus_room="", range_m=12.0: ToolVisualOutput('{"ok":true}', (("td", dummy_img),)),
        },
        max_steps=4,
    )
    st_txt = asyncio.run(loop_txt.run("text only"))
    assert st_txt.completed is True
    assert not any(
        isinstance(m.get("content"), list) for m in st_txt.messages
    )


def test_agent_planner_world_tools_and_compound_targets(monkeypatch):
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    agent = AgentPlannerModule(llm_backend="mock")
    agent.setup()

    posed_goals: list[PoseStamped] = []
    submitted_instructions: list[str] = []
    completed = {"owned": True, "terminal": True, "success": True, "state": "reached"}

    sem = SemanticPlannerModule(map_query=SimpleNamespace(), visual_search=True, allow_live_mapless=True, llm_backend="mock")
    sem.world_memory.observe_landmark("sofa", (2.5, -1.0, 0.5), conf=0.9)
    obs = _obs_msg(time.time(), 1, rx=0.0, ry=0.0)
    sem.record_view_snapshot(obs, landmarks=())

    mock_planner = SimpleNamespace(
        world_memory=sem.world_memory,
        instruction_revision=lambda: 1,
        submit_owned_pose=lambda pose, instruction, owner, **kw: posed_goals.append(pose) or completed,
        submit_owned_instruction=lambda instr, owner, **kw: submitted_instructions.append(instr) or {
            **completed, "state": "COMPLETED", "confirmed_target": {"label": instr.removeprefix("find ")},
        },
        owned_instruction_status=lambda owner: completed,
        cancel_owned_instruction=Mock(return_value=True),
    )
    agent.on_system_modules({"SemanticPlannerModule": mock_planner})
    agent.navigation_state._deliver(NavigationState(boot_id="b", map_id="m", sequence=1))
    agent.robot_pose._deliver(obs.robot_pose)
    agent.scene_graph._deliver(obs.scene_graph)
    agent.observation_image._deliver(obs.image)

    script_calls = iter([
        {"tool_calls": [{"id": "w1", "type": "function", "function": {"name": "query_world_map", "arguments": '{"query":"sofa"}'}}]},
        {"tool_calls": [{"id": "w2", "type": "function", "function": {"name": "render_topdown_map", "arguments": "{}"}}]},
        {"tool_calls": [{"id": "w3", "type": "function", "function": {"name": "inspect_view", "arguments": '{"source":"snap_01","question":"what is visible?"}'}}]},
        {"tool_calls": [{"id": "w4", "type": "function", "function": {"name": "find_object", "arguments": '{"target":"bed"}'}}]},
        {"tool_calls": [{"id": "w5", "type": "function", "function": {"name": "find_object", "arguments": '{"target":"chair"}'}}]},
        {"tool_calls": [{"id": "w6", "type": "function", "function": {"name": "done", "arguments": '{"summary":"visited bed and chair","success":true}'}}]},
    ])

    class _CompoundStub:
        supports_vision = True

        async def chat(self, messages, temperature=None, **kwargs):
            del messages, temperature, kwargs
            return "A sofa is visible."

        async def chat_with_tools(self, messages, tools=None):
            del messages, tools
            return next(script_calls)

    agent._llm_client = _CompoundStub()
    try:
        agent.run_agent_task("First find the bed, then find the chair, and report each room.")
        run = agent._active_run
        run.future.result(timeout=3.0)
        assert run.state == "done"
        assert [t["label"] for t in run.completed_targets] == ["bed", "chair"]
        assert submitted_instructions == ["find bed", "find chair"]
        assert len(run.tool_audit) >= 5

        # Test select_topdown_point routes through owned submit_owned_pose
        handlers = agent._world_tools.handlers(run, navigate_fn=lambda **kw: agent._tool_navigate_to_deg(run=run, **kw))
        topdown_out = handlers["render_topdown_map"]()
        payload = json.loads(topdown_out.text)
        u_s, v_s = payload["landmarks"][0]["map_uv_norm"]
        nav_out = json.loads(asyncio.run(handlers["select_topdown_point"](u_norm=u_s, v_norm=v_s, yaw_deg=0.0)))
        assert nav_out["success"] is True
        assert len(posed_goals) == 1
        assert math.hypot(posed_goals[0].x - 2.5, posed_goals[0].y + 1.0) < 0.08
    finally:
        agent.stop()


def test_agent_auto_world_context_dedup_and_modifiers(monkeypatch):
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    agent = AgentPlannerModule(llm_backend="mock")
    agent.setup()

    submitted_instructions: list[str] = []
    completed = {"owned": True, "terminal": True, "success": True, "state": "reached"}
    sem = SemanticPlannerModule(map_query=SimpleNamespace(), visual_search=True, allow_live_mapless=True, llm_backend="mock")

    mock_planner = SimpleNamespace(
        world_memory=sem.world_memory,
        instruction_revision=lambda: 1,
        submit_owned_pose=lambda pose, instruction, owner, **kw: completed,
        submit_owned_instruction=lambda instr, owner, **kw: submitted_instructions.append(instr) or {
            **completed, "state": "COMPLETED", "confirmed_target": {"label": instr.removeprefix("find ")},
        },
        owned_instruction_status=lambda owner: completed,
        cancel_owned_instruction=Mock(return_value=True),
    )
    agent.on_system_modules({"SemanticPlannerModule": mock_planner})
    agent.navigation_state._deliver(NavigationState(boot_id="b", map_id="m", sequence=1))
    obs = _obs_msg(time.time(), 1, rx=0.0, ry=0.0)
    agent.robot_pose._deliver(obs.robot_pose)

    prompts_seen: list[list[dict]] = []
    calls = iter([
        {"tool_calls": [{"id": "q1", "type": "function", "function": {"name": "query_world_map", "arguments": "{}"}}]},
        {"tool_calls": [{"id": "q2", "type": "function", "function": {"name": "query_world_map", "arguments": "{}"}}]},
        {"tool_calls": [{"id": "f1", "type": "function", "function": {"name": "find_object", "arguments": '{"target":"orange storage rack"}'}}]},
        {"tool_calls": [{"id": "d1", "type": "function", "function": {"name": "done", "arguments": '{"summary":"early","success":true}'}}]},
        {"tool_calls": [{"id": "f2", "type": "function", "function": {"name": "find_object", "arguments": '{"target":"tool cart"}'}}]},
        {"tool_calls": [{"id": "d2", "type": "function", "function": {"name": "done", "arguments": '{"summary":"still early","success":true}'}}]},
        {"tool_calls": [{"id": "f3", "type": "function", "function": {"name": "find_object", "arguments": '{"target":"orange storage rack"}'}}]},
        {"tool_calls": [{"id": "d3", "type": "function", "function": {"name": "done", "arguments": '{"summary":"done","success":true}'}}]},
    ])

    class _LoopStub:
        supports_vision = False

        async def chat_with_tools(self, messages, tools=None):
            del tools
            prompts_seen.append(json.loads(json.dumps(messages)))
            return next(calls)

    agent._llm_client = _LoopStub()
    try:
        agent.run_agent_task("Find the red rolling tool cart, then navigate to the orange warehouse storage rack.")
        run = agent._active_run
        run.future.result(timeout=3.0)
        assert run.state == "done"
        # Auto-injected ledger + map_revision appear on first LLM turn.
        init_sys = "\n".join(str(m.get("content", "")) for m in prompts_seen[0] if m.get("role") == "system")
        assert "[WORLD_MEMORY rev=0]" in init_sys
        assert "[CLAUSE_LEDGER]" in init_sys
        # Duplicate unchanged query_world_map returns cached unchanged marker.
        tool_msgs = [m["content"] for m in prompts_seen[2] if m.get("role") == "tool"]
        assert json.loads(tool_msgs[-1])["unchanged"] is True
        # Modifier enrichment restores "warehouse" stripped by LLM argument.
        assert submitted_instructions == ["find red rolling tool cart", "find orange warehouse storage rack"]
        assert run.summary == "done" and run.clause_ledger.all_completed()
        assert [item["label"] for item in run.completed_targets] == [
            "red rolling tool cart", "orange warehouse storage rack",
        ]
    finally:
        agent.stop()


# Attaching verification with depth or replayed identical regions on same (ts, sequence) does not inflate visits, ECROM weights, or surprise.
def test_verify_only_no_ecrom_bump() -> None:
    from decision.semantic_navigation.scene_memory import FrameObject, OnlineSceneMemory

    mem = OnlineSceneMemory()
    mem.bind_context(("b1", "map-v", 1))
    bgr = np.full((240, 320, 3), 120, dtype=np.uint8)
    depth = np.full((240, 320), 2.0, dtype=np.float32)
    k = np.array([[260.0, 0.0, 160.0], [0.0, 260.0, 120.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    cam_t = _cam_matrix(1.0, 1.0, 0.87)
    desk_reg = FrameObject(ObjectTarget("d1", "desk", (2.0, 1.0, 0.7)), 0.9, (40, 40, 180, 200), site="site_desk_v")
    mem.record_snapshot(
        bgr, 1.0, 1.0, 0.0, 0.0, labels=("desk",), ts=50.0, sequence=7,
        objects=(desk_reg.target,), regions=(desk_reg,), changed=True,
    )
    zone_id = mem._last_zone_id
    obs_before = mem.zone_prevalence(zone_id, "desk", now_ts=50.0)["observed_weight"]
    visits_before = mem._places._nodes[zone_id].visits
    ev_before = len(mem.query_events())

    replay_reg = FrameObject(ObjectTarget("d1", "desk", (2.0, 1.0, 0.7)), 0.9, (40, 40, 180, 200), site="site_desk_v")
    mem.record_snapshot(
        bgr,
        1.0,
        1.0,
        0.0,
        0.0,
        labels=("desk",),
        ts=50.0,
        sequence=7,
        objects=(replay_reg.target,),
        regions=(replay_reg,),
        verification={"verified": True, "label": "desk"},
        depth=depth,
        K=k,
        cam_to_world=cam_t,
    )
    obs_after = mem.zone_prevalence(zone_id, "desk", now_ts=50.0)["observed_weight"]
    assert obs_after == pytest.approx(obs_before)
    assert mem._places._nodes[zone_id].visits == visits_before
    assert len(mem.query_events()) == ev_before
    assert mem._splats.has_site("site_desk_v")
    assert mem.snapshots[-1].verification == {"verified": True, "label": "desk"}


# Live Scout markers ground point_to_navigate(marker=...) with distortion and reject stale markers.
def test_point_to_navigate_marker_live(monkeypatch):
    from decision.tasks.world_tools import WORLD_INTERFACE_TOOLS

    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    ptn_tool = next(t for t in WORLD_INTERFACE_TOOLS if t["function"]["name"] == "point_to_navigate")
    ptn_schema = ptn_tool["function"]["parameters"]
    assert "marker" in ptn_schema["properties"] and ptn_schema.get("required", []) == []

    planner = AgentPlannerModule(allow_live_mapless=True, llm_backend="mock", scout_enabled=True)
    planner.setup()
    nav_calls: list[dict] = []
    try:
        planner.navigation_state._deliver(NavigationState(boot_id="b", map_id="m", sequence=1))
        planner.robot_pose._deliver(
            PoseStamped(pose=Pose(Vector3(0.0, 0.0, 0.0), Quaternion(0.0, 0.0, 0.0, 1.0)), ts=100.0)
        )
        k = np.array([[130.0, 0.0, 79.5], [0.0, 130.0, 59.5], [0.0, 0.0, 1.0]], dtype=np.float64)
        depth = np.full((120, 160), 0.7, dtype=np.float32)
        depth[30:95, 100:150] = 8.0
        bgr = np.zeros((120, 160, 3), dtype=np.uint8)
        cam_t = _cam_matrix(0.0, 0.0, 0.6)
        planner._camera_distortion = np.array([0.02, -0.01, 0.0, 0.0], dtype=np.float64)
        pkt = planner.step_scout(bgr, depth, k, cam_t, ts=100.0)
        assert pkt is not None and len(pkt.markers) >= 1
        shown_m1 = planner._scout.resolve_marker(1)
        assert shown_m1 is not None

        def _nav_fn(**kw):
            nav_calls.append(kw)
            return json.dumps({"ok": True})

        handlers = planner._world_tools.handlers(SimpleNamespace(), navigate_fn=_nav_fn)
        miss = json.loads(asyncio.run(handlers["point_to_navigate"]()))
        assert miss == {"ok": False, "error": "missing_marker_or_pixel"}

        bad = json.loads(asyncio.run(handlers["point_to_navigate"](marker=99)))
        assert bad == {"ok": False, "error": "stale_scout_marker"}

        ok_res = json.loads(asyncio.run(handlers["point_to_navigate"](marker=1, reason="clear_branch")))
        assert ok_res["ok"] is True and ok_res["marker"] == 1 and "bearing_deg" in ok_res
        assert ok_res["goal_xy"] == shown_m1["goal_xy"]
        assert len(nav_calls) == 1
        assert nav_calls[0]["x"] == pytest.approx(shown_m1["goal_xy"][0])
        assert nav_calls[0]["y"] == pytest.approx(shown_m1["goal_xy"][1])

        saved_last = planner._scout.last_markers
        planner._scout.last_markers = [{"marker": 1, "u": 120, "v": 60}]
        no_goal = json.loads(asyncio.run(handlers["point_to_navigate"](marker=1)))
        assert no_goal == {"ok": False, "error": "stale_scout_marker"}
        planner._scout.last_markers = saved_last

        planner._observation_ts = 108.0
        planner._depth_rx_mono = time.monotonic()
        stale = json.loads(asyncio.run(handlers["point_to_navigate"](marker=1)))
        assert stale == {"ok": False, "error": "stale_scout_marker"}
    finally:
        planner.stop()


# Marker and pixel point_to_navigate dispatch walkable floor goal_z while respecting caller standoff_m.
def test_marker_floor_z_and_standoff(monkeypatch):
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    planner = AgentPlannerModule(allow_live_mapless=True, llm_backend="mock", scout_enabled=True)
    planner.setup()
    nav_calls: list[dict] = []
    try:
        planner.navigation_state._deliver(NavigationState(boot_id="b", map_id="m", sequence=1))
        planner.robot_pose._deliver(
            PoseStamped(pose=Pose(Vector3(0.0, 0.0, 0.0), Quaternion(0.0, 0.0, 0.0, 1.0)), ts=100.0)
        )
        k = np.array([[130.0, 0.0, 79.5], [0.0, 130.0, 59.5], [0.0, 0.0, 1.0]], dtype=np.float64)
        depth = np.full((120, 160), 0.7, dtype=np.float32)
        depth[30:95, 100:150] = 4.0
        bgr = np.zeros((120, 160, 3), dtype=np.uint8)
        pitch = -0.22
        cp, sp = math.cos(pitch), math.sin(pitch)
        cam_tilt = _cam_matrix(0.0, 0.0, 0.6) @ np.array(
            [[1.0, 0.0, 0.0, 0.0], [0.0, cp, -sp, 0.0], [0.0, sp, cp, 0.0], [0.0, 0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        planner.step_scout(bgr, depth, k, cam_tilt, ts=100.0)

        def _nav_fn(**kw):
            nav_calls.append(kw)
            return json.dumps({"ok": True})

        handlers = planner._world_tools.handlers(SimpleNamespace(), navigate_fn=_nav_fn)
        r_near = json.loads(asyncio.run(handlers["point_to_navigate"](marker=1, standoff_m=0.5)))
        r_far = json.loads(asyncio.run(handlers["point_to_navigate"](marker=1, standoff_m=1.5)))
        assert r_near["ok"] is True and r_far["ok"] is True
        assert r_near["goal_z"] == 0.0 and nav_calls[0]["z"] == 0.0
        assert r_near["hit_xyz"][2] < -0.2
        assert r_near["goal_xy"][0] > r_far["goal_xy"][0] + 0.8

        # Pixel mode also dispatches walkable robot floor z rather than ray hit z.
        r_px = json.loads(asyncio.run(handlers["point_to_navigate"](120, 70)))
        assert r_px["ok"] is True and r_px["goal_z"] == 0.0 and nav_calls[2]["z"] == 0.0

        # Mock markers lacking ray geometry reject custom standoff_m mismatches cleanly.
        planner._scout.last_markers = [{"marker": 1, "u": 120, "v": 60, "goal_xy": [2.5, 0.0], "goal_z": 0.0, "goal_yaw": 0.0}]
        bad_st = json.loads(asyncio.run(handlers["point_to_navigate"](marker=1, standoff_m=1.5)))
        assert bad_st == {"ok": False, "error": "stale_scout_marker"}
    finally:
        planner.stop()



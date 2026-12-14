"""Unit tests for stateless visual grounding and SemanticPlannerModule visual search."""

from __future__ import annotations

import json
import math
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from decision.modules.agent_planner import AgentPlannerModule
from decision.modules.llm import LLMResponse
from decision.modules.semantic_planner import SemanticPlannerModule
from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from decision.semantic_navigation.search import SearchHistory
from decision.semantic_navigation.verification import TargetVerification, VerificationSample, verification_messages
from decision.semantic_navigation.visual_grounding import (
    _VISUAL_SEARCH_SYSTEM_PROMPT,
    VisualSearchCandidate,
    annotate_view_candidates_som,
    map_affordance_to_candidate,
    parse_visual_search_decision,
    project_bbox_to_target,
    project_native_view_candidates,
    project_target_to_bbox,
    project_visual_point_to_target,
    rank_search_candidates,
    render_frontier_snapshots,
    render_topdown_minimap,
    visual_search_messages,
)
from decision.semantic_navigation.visual_policy import (
    FastVisionClient,
    HTTPVLAPolicyClient,
    VisualPolicyOutput,
)
from nav.services.goals import GoalService
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import NavigationGoalState, NavigationGoalStatus, NavigationState
from runtime.msgs.semantic import SceneGraph, SemanticObservation
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat
from tests.decision.test_semantic_target_verification import _Commands


def _cam_matrix(rx: float = 0.0, ry: float = 0.0, rz: float = 0.5) -> np.ndarray:
    """Forward +X camera optical transform (+Z_cam=+X_world, +X_cam=-Y_world, +Y_cam=-Z_world)."""
    return np.array(
        [
            [0.0, 0.0, 1.0, rx],
            [-1.0, 0.0, 0.0, ry],
            [0.0, -1.0, 0.0, rz],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


def test_project_native_candidates():
    intrinsics = CameraIntrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480)
    raw = [
        {"x": 5.0, "y": 1.2, "z": 0.5, "yaw": 0.2, "route_cost_m": 5.1, "visible_cells": 40, "score": 30.0},
        {"x": 5.0, "y": -1.2, "z": 0.5, "yaw": -0.2, "route_cost_m": 5.1, "visible_cells": 42, "score": 31.0},
        {"x": -3.0, "y": 1.0, "z": 0.5, "yaw": 2.8, "route_cost_m": 3.2, "visible_cells": 20, "score": 12.0},
    ]
    projected = project_native_view_candidates(raw, (0.0, 0.0, 0.5, 0.0), _cam_matrix(), intrinsics)
    assert [c.label for c in projected] == ["A", "B", "C"]
    # In-view candidates are ordered left-to-right; y=+1.2m projects left (lower u) than y=-1.2m.
    assert projected[0].pixel_uv is not None
    assert projected[1].pixel_uv is not None
    assert projected[0].pixel_uv[0] < projected[1].pixel_uv[0]
    assert projected[2].pixel_uv is None

    bgr = np.zeros((480, 640, 3), dtype=np.uint8)
    som = annotate_view_candidates_som(bgr, projected, step_idx=1, instruction="find box", status_text="search")
    assert som.shape == bgr.shape
    assert int(som.sum()) > 0


def test_visual_point_depth_roundtrip():
    h, w = 480, 640
    intrinsics = CameraIntrinsics(fx=520.0, fy=520.0, cx=320.0, cy=240.0, width=w, height=h)
    mat = _cam_matrix(10.0, 5.0, 0.5)
    true_world = np.array([14.8, 4.2, 0.9], dtype=np.float64)
    cam_pt = (np.linalg.inv(mat) @ np.append(true_world, 1.0))[:3]
    u_px = intrinsics.fx * cam_pt[0] / cam_pt[2] + intrinsics.cx
    v_px = intrinsics.fy * cam_pt[1] / cam_pt[2] + intrinsics.cy
    u_norm = u_px / (w - 1) * 1000.0
    v_norm = v_px / (h - 1) * 1000.0

    depth = np.full((h, w), float(cam_pt[2]), dtype=np.float32)
    depth[int(v_px) - 2 : int(v_px) + 1, int(u_px) - 2 : int(u_px) + 1] = 0.0
    grounded = project_visual_point_to_target(
        u_norm, v_norm, depth, intrinsics, mat, object_id="vis-1", label="crate",
    )
    assert grounded is not None
    target, bbox = grounded
    assert math.dist(target.position, tuple(true_world)) < 0.02
    assert bbox[2] > bbox[0] and bbox[3] > bbox[1]

    reproj = project_target_to_bbox(target.position, mat, intrinsics, half_extent_m=0.8)
    assert reproj is not None
    assert reproj[0] <= int(round(u_px)) <= reproj[2]
    assert reproj[1] <= int(round(v_px)) <= reproj[3]


def test_parse_visual_decision_variants():
    fenced = '```json\n{"target_visible": true, "object_point": [1250, -20], "candidate_id": " b ", "reason": "ok"}\n```'
    d1 = parse_visual_search_decision(fenced)
    assert d1.target_visible is True
    assert d1.object_point == (1000.0, 0.0)
    assert d1.candidate_id == "B"
    assert d1.reason == "ok"

    d_bad = parse_visual_search_decision("not json")
    assert d_bad.target_visible is False
    assert d_bad.candidate_id is None
    assert d_bad.reason == "parse_fallback"


@pytest.fixture
def visual_planner(monkeypatch):
    clock = SimpleNamespace(now=100.0, mono=10.0)
    monkeypatch.setattr("decision.modules.semantic_planner.time.time", lambda: clock.now)
    monkeypatch.setattr("decision.modules.semantic_planner.time.monotonic", lambda: clock.mono)
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)

    step_events = []
    module = SemanticPlannerModule(
        map_query=SimpleNamespace(),
        approach_distance=2.0,
        visual_search=True,
        allow_live_mapless=True,
        visual_search_timeout_s=15.0,
        visual_search_recheck_s=0.5,
        visual_search_step_callback=step_events.append,
    )
    commands = _Commands()
    queries = []

    def query(**kw):
        queries.append(kw)
        return {
            "request_id": "view-q",
            "available": True,
            "geometry_exhausted": False,
            "reason": "",
            "boot_id": kw["boot_id"],
            "map_id": kw["map_id"],
            "map_content_epoch": kw["map_content_epoch"],
            "frame_id": kw["frame_id"],
            "frame_epoch": 3,
            "reference_z": 0.4,
            "candidates": [
                {"x": 4.0, "y": 1.0, "z": 0.4, "yaw": 0.1, "route_cost_m": 4.1, "visible_cells": 30, "score": 25.0},
                {"x": 4.0, "y": -1.0, "z": 0.4, "yaw": -0.1, "route_cost_m": 4.1, "visible_cells": 25, "score": 20.0},
            ],
        }

    commands.query_semantic_views = query
    goals = GoalService(command_module="nav.commands")
    goals.on_system_modules({"nav.commands": commands})
    goals.setup()
    module.setup()
    module.on_system_modules({
        "nav.commands": commands,
        "nav.goals": goals,
        "LLMModule": SimpleNamespace(client=SimpleNamespace(supports_vision=True)),
    })
    module.nav_command.subscribe(goals.goal_command._deliver)
    goals.goal_status.subscribe(module.goal_status._deliver)
    goals.task_status.subscribe(module.navigation_goal_status._deliver)
    module.navigation_state._deliver(NavigationState(boot_id="live-nav", sequence=1, map_id="", map_content_epoch=0))

    requests, threads, timers = [], [], []
    module.llm_request.subscribe(requests.append)
    thread_cls = threading.Thread

    def spawn_thread(**kwargs):
        worker = thread_cls(**kwargs)
        threads.append(worker)
        return worker

    class FakeTimer:
        def __init__(self, interval, fn, args=()):
            self.interval, self.fn, self.args = interval, fn, args
            self.daemon = True
            self.cancelled = False
            timers.append(self)

        def start(self):
            return None

        def cancel(self):
            self.cancelled = True

        def fire(self):
            if not self.cancelled:
                self.fn(*self.args)

    monkeypatch.setattr(
        "decision.modules.semantic_planner.threading",
        SimpleNamespace(Thread=spawn_thread, Timer=FakeTimer, Event=threading.Event, RLock=threading.RLock, Lock=threading.Lock),
    )

    seq = {"obs": 0, "nav": 0}

    def observe(stamp: float, *, x: float = 0.0, depth_m: float = 6.0):
        seq["obs"] += 1
        clock.now = stamp
        intrinsics = CameraIntrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480)
        obs = SemanticObservation(
            sequence=seq["obs"],
            source_ts=stamp,
            completed_ts=stamp,
            source_generation=1,
            status="negative",
            map_id="",
            content_epoch=0,
            robot_pose=PoseStamped(Pose(Vector3(x, 0.0, 0.4), Quaternion.from_yaw(0.0)), frame_id="map", ts=stamp),
            image=Image(np.full((480, 640, 3), 64, dtype=np.uint8), format=ImageFormat.BGR, ts=stamp),
            depth=Image(np.full((480, 640), depth_m, dtype=np.float32), format=ImageFormat.DEPTH_F32, ts=stamp),
            camera_info=intrinsics,
            map_from_camera=_cam_matrix(x, 0.0, 0.5),
            scene_graph=SceneGraph(objects=[], ts=stamp, frame_id="map", map_id="", content_epoch=0),
        )
        module.observation._deliver(obs)

    def join():
        while threads:
            batch = tuple(threads)
            threads.clear()
            for w in batch:
                w.join(3.0)

    def native_event(state=NavigationGoalState.REACHED):
        task = module._active_goal
        seq["nav"] += 1
        module.navigation_goal_status._deliver(NavigationGoalStatus(
            task_id=task.task_id,
            request_id=task.request_id,
            state=int(state),
            boot_id="live-nav",
            sequence=seq["nav"],
            frame_id="map",
            ts=clock.now,
        ))

    return SimpleNamespace(
        module=module, clock=clock, commands=commands, requests=requests,
        timers=timers, step_events=step_events, observe=observe, join=join, native=native_event,
    )


def test_visual_search_midroute_grounding(visual_planner):
    h = visual_planner
    h.module.submit_owned_instruction("找到橙色集装箱", "explore-1")
    h.observe(100.1)
    h.join()
    assert len(h.requests) == 1
    req1 = h.requests[-1]
    assert req1.request_id.startswith("semantic-visual-search-")

    # Choose candidate B -> dispatches purpose="search" move to (4.0, -1.0).
    h.module.llm_response._deliver(LLMResponse(
        request_id=req1.request_id,
        model="kimi-vision",
        text=json.dumps({"target_visible": False, "object_point": None, "candidate_id": "B", "reason": "check right"}),
    ))
    h.join()
    search_task = h.module._active_goal
    assert search_task is not None and search_task.purpose == "search"
    assert h.commands.goals[-1]["continue_motion"] is True
    assert abs(search_task.pose.y - (-1.0)) < 0.05

    # Advance monotonic clock past recheck interval -> triggers midroute check.
    h.clock.mono = 12.0
    h.observe(100.2, x=1.0, depth_m=6.0)
    assert len(h.requests) == 2
    req2 = h.requests[-1]
    assert req2.request_id.startswith("semantic-visual-search-")

    # VLM spots target at image center (depth=6.0m => world x ~ 7.0m) -> cancels search goal.
    h.module.llm_response._deliver(LLMResponse(
        request_id=req2.request_id,
        model="kimi-vision",
        text=json.dumps({"target_visible": True, "object_point": [500, 500], "candidate_id": None, "reason": "orange container"}),
    ))
    assert search_task.cancel_request_id

    h.clock.now = 100.3
    h.native(NavigationGoalState.CANCELLED)
    h.observe(100.4, x=1.2, depth_m=6.0)
    h.join()
    obj_task = h.module._active_goal
    assert obj_task is not None and obj_task.purpose == "object"
    assert h.commands.goals[-1]["continue_motion"] is True
    assert obj_task.target is not None
    assert abs(obj_task.target.position[0] - 7.0) < 0.2

    # Arrive at standoff pose (~5.0m) and pass 2 fresh TargetVerification frames >= 0.5s apart.
    h.clock.now = 101.0
    h.native(NavigationGoalState.REACHED)
    h.observe(101.2, x=5.0, depth_m=2.0)
    h.join()
    assert len(h.requests) == 3
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({"target_id": obj_task.target.object_id, "verdict": "match", "reason": "orange container frame 1"}),
    ))
    h.observe(101.9, x=5.0, depth_m=2.0)
    h.join()
    assert len(h.requests) == 4
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({"target_id": obj_task.target.object_id, "verdict": "match", "reason": "orange container frame 2"}),
    ))
    status = h.module.owned_instruction_status("explore-1")
    assert status["terminal"] is True and status["success"] is True
    assert len(h.step_events) == 2


def test_visual_mismatch_resumes_search(visual_planner):
    h = visual_planner
    h.module.submit_owned_instruction("找到橙色集装箱", "explore-1")
    h.observe(100.1, x=0.0, depth_m=5.0)
    h.join()
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({"target_visible": True, "object_point": [500, 500], "candidate_id": None, "reason": "decoy box"}),
    ))
    h.join()
    obj_task = h.module._active_goal
    assert obj_task is not None and obj_task.purpose == "object"

    h.clock.now = 100.5
    h.native(NavigationGoalState.REACHED)
    h.observe(100.7, x=3.0, depth_m=2.0)
    h.join()
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({"target_id": obj_task.target.object_id, "verdict": "mismatch", "reason": "wrong object"}),
    ))
    h.join()
    assert len(h.module._visual_rejected_positions) == 1
    assert len(h.requests) == 3
    assert h.requests[-1].request_id.startswith("semantic-visual-search-")
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({"target_visible": False, "object_point": None, "candidate_id": "A", "reason": "resume search"}),
    ))
    h.join()
    assert h.module._active_goal is not None and h.module._active_goal.purpose == "search"
    status = h.module.owned_instruction_status("explore-1")
    assert status["state"] == "SEARCHING"
    assert status["terminal"] is False


def test_visual_timeout_fallback(visual_planner):
    h = visual_planner
    h.module.submit_owned_instruction("找到橙色集装箱", "explore-1")
    h.observe(100.1, x=0.0, depth_m=5.0)
    h.join()
    assert h.requests
    assert h.timers
    h.timers[-1].fire()
    h.join()
    task = h.module._active_goal
    assert task is not None and task.purpose == "search"
    assert abs(task.pose.x - 4.0) < 0.05


def test_visual_point_skips_closer_floor():
    """Bottom-edge straddling and floor-adjacent points prefer elevated box depth over closer floor."""
    h, w = 480, 640
    intrinsics = CameraIntrinsics(fx=520.0, fy=520.0, cx=320.0, cy=240.0, width=w, height=h)
    mat = _cam_matrix(0.0, 0.0, 0.45)

    # Box face at 13.0m (rows 180..254 -> z >= 0.22m on upper rows) in front of closer floor at 10.0m (rows 255..).
    depth = np.full((h, w), 10.0, dtype=np.float32)
    depth[180:255, 280:360] = 13.0

    # 1. Point straddling bottom edge hits elevated box face (13.0m), not closer 10.0m floor.
    edge = project_visual_point_to_target(
        500.0, 252.0 / (h - 1) * 1000.0, depth, intrinsics, mat, object_id="vis-edge", label="container",
    )
    assert edge is not None
    assert edge[0].position[0] > 12.5
    assert edge[0].position[2] >= 0.22

    # 2. Point slightly below base triggers upward probe and still recovers the elevated box depth.
    below = project_visual_point_to_target(
        500.0, 262.0 / (h - 1) * 1000.0, depth, intrinsics, mat, object_id="vis-below", label="container",
    )
    assert below is not None
    assert below[0].position[0] > 12.5
    assert below[0].position[2] >= 0.22

    # 3. Genuine low floor target falls back to all valid depths cleanly.
    floor_depth = np.full((h, w), 4.0, dtype=np.float32)
    ground = project_visual_point_to_target(
        500.0, 300.0 / (h - 1) * 1000.0, floor_depth, intrinsics, mat, object_id="vis-floor", label="mat",
    )
    assert ground is not None
    assert abs(ground[0].position[0] - 4.0) < 0.1


def test_uint16_depth_scale_and_range(visual_planner):
    h = visual_planner
    default_mod = SemanticPlannerModule(map_query=SimpleNamespace())
    assert default_mod._visual_search is False
    assert default_mod._allow_live_mapless is False

    intrinsics = CameraIntrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480)

    def make_u16_obs(stamp: float, depth_mm: int, scale: float, depth_range: tuple[float, float] | None):
        h.clock.now = stamp
        return SemanticObservation(
            sequence=int(stamp * 10),
            source_ts=stamp,
            completed_ts=stamp,
            source_generation=1,
            status="negative",
            map_id="",
            content_epoch=0,
            robot_pose=PoseStamped(Pose(Vector3(0.0, 0.0, 0.4), Quaternion.from_yaw(0.0)), frame_id="map", ts=stamp),
            image=Image(np.full((480, 640, 3), 64, dtype=np.uint8), format=ImageFormat.BGR, ts=stamp),
            depth=Image(np.full((480, 640), depth_mm, dtype=np.uint16), format=ImageFormat.DEPTH_U16, ts=stamp),
            depth_scale_m=scale,
            depth_range_m=depth_range,
            camera_info=intrinsics,
            map_from_camera=_cam_matrix(0.0, 0.0, 0.5),
            scene_graph=SceneGraph(objects=[], ts=stamp, frame_id="map", map_id="", content_epoch=0),
        )

    scaled = SemanticPlannerModule._extract_depth_f32(make_u16_obs(100.1, 4500, 0.001, (0.5, 8.0)))
    assert scaled is not None and scaled.dtype == np.float32 and np.allclose(scaled, 4.5)
    assert SemanticPlannerModule._extract_depth_f32(make_u16_obs(100.2, 4500, 0.0, None)) is None
    assert SemanticPlannerModule._extract_depth_f32(make_u16_obs(100.3, 4500, -0.5, None)) is None

    # 6000 mm -> 6.0 m exceeds depth_range_m=(0.5, 4.0) so grounding is suppressed.
    h.module.submit_owned_instruction("找到蓝色集装箱", "u16-range")
    h.module.observation._deliver(make_u16_obs(100.4, 6000, 0.001, (0.5, 4.0)))
    h.join()
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({"target_visible": True, "object_point": [500, 500], "candidate_id": None, "reason": "far box"}),
    ))
    h.join()
    assert not h.module._visual_grounded_targets
    assert h.module._active_goal is None or h.module._active_goal.purpose != "object"

    # Within depth_range_m=(0.5, 8.0), uint16 depth grounds at x ~ 6.0 m cleanly.
    h.module.submit_owned_instruction("找到绿色箱子", "u16-ok")
    h.module.observation._deliver(make_u16_obs(100.5, 6000, 0.001, (0.5, 8.0)))
    h.join()
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({"target_visible": True, "object_point": [500, 500], "candidate_id": None, "reason": "green box"}),
    ))
    h.join()
    assert h.module._active_goal is not None and h.module._active_goal.purpose == "object"
    assert abs(h.module._active_goal.target.position[0] - 6.0) < 0.2


def _flatten_prompt(req) -> str:
    content = req.messages[-1]["content"]
    if isinstance(content, str):
        return content
    return "\n".join(part.get("text", "") for part in content if isinstance(part, dict))


def test_visual_memory_topo_and_status(visual_planner):
    h = visual_planner
    h.module.topo_summary._deliver("Rooms: yard(A) -> dock(B)")
    h.module.submit_owned_instruction("找到蓝色集装箱", "explore-mem")

    s0 = json.loads(h.module.get_planner_status())["visual_search"]
    assert s0["enabled"] is True and s0["steps"] == 0 and s0["memory_count"] == 0 and s0["last_reason"] == ""

    h.observe(100.1)
    h.join()
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({"target_visible": False, "object_point": None, "candidate_id": "B", "reason": "brown crates near yard, check dock"}),
    ))
    h.join()
    s1 = json.loads(h.module.get_planner_status())["visual_search"]
    assert s1["steps"] == 1 and s1["memory_count"] == 1
    assert "brown crates" in s1["last_reason"]

    h.clock.mono = 20.0
    h.observe(100.5)
    h.join()
    prompt_text = _flatten_prompt(h.requests[-1])
    assert "Observed landmarks:" in prompt_text
    assert "brown crates" in prompt_text
    assert "Topology context:" in prompt_text
    assert "dock(B)" in prompt_text

    h.module.submit_owned_instruction("找到红色叉车", "explore-reset")
    s2 = json.loads(h.module.get_planner_status())["visual_search"]
    assert s2["steps"] == 0 and s2["memory_count"] == 0 and s2["last_reason"] == ""


def test_agent_find_object_visual_search(visual_planner, monkeypatch, tmp_path):
    h = visual_planner
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    agent = AgentPlannerModule(
        llm_backend="mock",
        timeout=20.0,
        conversation_db_path=str(tmp_path / "agent.db"),
    )
    responses = iter([
        {"tool_calls": [{"id": "c1", "function": {"name": "find_object", "arguments": json.dumps({"target": "blue container"})}}]},
        {"tool_calls": [{"id": "c2", "function": {"name": "done", "arguments": json.dumps({"summary": "blue container confirmed", "success": True})}}]},
    ])
    llm_calls: list[int] = []

    async def chat_with_tools(messages, **_kwargs):
        llm_calls.append(len(messages))
        return next(responses)

    agent._llm_client = SimpleNamespace(chat_with_tools=chat_with_tools)
    agent.setup()
    agent.on_system_modules({"SemanticPlannerModule": h.module})
    try:
        agent.run_agent_task("找到蓝色集装箱")
        run = agent._active_run
        assert run is not None

        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and h.module._current_instruction != "找到蓝色集装箱":
            time.sleep(0.02)
        assert h.module._current_instruction == "找到蓝色集装箱"

        h.observe(100.1, x=0.0, depth_m=5.0)
        h.join()
        assert len(h.requests) == 1
        h.module.llm_response._deliver(LLMResponse(
            request_id=h.requests[-1].request_id,
            model="kimi-vision",
            text=json.dumps({"target_visible": True, "object_point": [500, 500], "candidate_id": None, "reason": "blue container centered"}),
        ))
        h.join()
        obj_task = h.module._active_goal
        assert obj_task is not None and obj_task.purpose == "object"

        h.clock.now = 101.0
        h.native(NavigationGoalState.REACHED)
        h.observe(101.2, x=3.0, depth_m=2.0)
        h.join()
        assert len(h.requests) == 2
        h.module.llm_response._deliver(LLMResponse(
            request_id=h.requests[-1].request_id,
            model="kimi-vision",
            text=json.dumps({"target_id": obj_task.target.object_id, "verdict": "match", "reason": "blue container 1"}),
        ))
        h.observe(101.9, x=3.0, depth_m=2.0)
        h.join()
        assert len(h.requests) == 3
        h.module.llm_response._deliver(LLMResponse(
            request_id=h.requests[-1].request_id,
            model="kimi-vision",
            text=json.dumps({"target_id": obj_task.target.object_id, "verdict": "match", "reason": "blue container 2"}),
        ))
        owned_status = h.module.owned_instruction_status(run.run_id)
        assert owned_status["terminal"] is True and owned_status["success"] is True, owned_status

        # visual_planner freezes time.monotonic via clock.mono, which also drives asyncio.sleep in _submit_motion.
        for _ in range(50):
            h.clock.mono += 0.1
            if run.future.done():
                break
            time.sleep(0.02)
        run.future.result(timeout=1.0)
        assert len(llm_calls) == 2
        assert run.state == "done"
        assert run.motion_success is True
        assert run.object_confirmed is True
    finally:
        agent.stop()


def test_clamp_norm_point_scales_unit_floats():
    d_unit = parse_visual_search_decision(json.dumps({
        "target_visible": True,
        "object_point": [0.65, 0.52],
        "affordance_point": [0.4, 0.5],
        "candidate_id": None,
        "reason": "unit float point",
    }))
    assert d_unit.object_point == (650.0, 520.0)
    assert d_unit.affordance_point == (400.0, 500.0)
    assert parse_visual_search_decision('{"target_visible":true,"object_point":[650,520]}').object_point == (650.0, 520.0)
    assert parse_visual_search_decision('{"target_visible":true,"object_point":[0,0]}').object_point == (0.0, 0.0)


def test_affordance_point_maps_to_native_candidate():
    cand_a = VisualSearchCandidate("A", 4.0, 2.0, 0.4, 0.2, 4.5, 40, 20.0, 25.0, "NE", pixel_uv=(120, 240))
    cand_b = VisualSearchCandidate("B", 4.0, -2.0, 0.4, -0.2, 4.5, 35, 18.0, -25.0, "SE", pixel_uv=(520, 240))
    assert map_affordance_to_candidate((800.0, 500.0), [cand_a, cand_b], (640, 480)).label == "B"

    off_l = VisualSearchCandidate("L", 2.0, 4.0, 0.4, 1.0, 4.5, 40, 20.0, 40.0, "NE", pixel_uv=None)
    off_r = VisualSearchCandidate("R", 2.0, -4.0, 0.4, -1.0, 4.5, 40, 20.0, -40.0, "SE", pixel_uv=None)
    assert map_affordance_to_candidate((100.0, 500.0), [off_l, off_r], (640, 480)).label == "L"
    assert map_affordance_to_candidate((900.0, 500.0), [off_l, off_r], (640, 480)).label == "R"


def test_streaming_optimistic_start_and_prefetch(visual_planner):
    h = visual_planner
    h.module._streaming_visual_search = True
    h.module._visual_search_prefetch_m = 3.0
    h.module._visual_search_recheck_s = 10.0

    h.module.submit_owned_instruction("找到橙色集装箱", "stream-1")
    h.observe(100.1, x=0.0, depth_m=6.0)
    h.join()

    # Optimistic first move starts immediately before VLM Step 1 returns.
    assert h.module._search is not None and h.module._search.moves == 1
    assert h.module._active_goal is not None and h.module._active_goal.purpose == "search"
    assert abs(h.module._active_goal.pose.x - 4.0) < 0.05
    assert len(h.requests) == 1

    # Step 1 VLM picks B (4.0, -1.0) -> seamlessly replaces active search goal via continue_motion.
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({"target_visible": False, "object_point": None, "candidate_id": "B", "reason": "go right"}),
    ))
    h.join()
    goal_b = h.module._active_goal
    assert goal_b is not None and goal_b.purpose == "search"
    assert abs(goal_b.pose.y - (-1.0)) < 0.05
    assert h.commands.goals[-1]["continue_motion"] is True
    assert not goal_b.cancel_request_id

    # Move within 3.0 m prefetch threshold -> triggers lookahead prefetch VLM without braking.
    h.clock.mono = 20.0
    h.observe(100.2, x=2.0, depth_m=6.0)
    h.join()
    assert len(h.requests) == 2
    assert goal_b.task_id in h.module._search.prefetched_tasks

    # Mid-route target lock under streaming mode switches directly via continue_motion without cancelling.
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({"target_visible": True, "object_point": [500, 500], "candidate_id": None, "reason": "spotted"}),
    ))
    h.join()
    assert h.module._active_goal is not None and h.module._active_goal.purpose == "object"
    assert h.commands.goals[-1]["continue_motion"] is True
    assert not goal_b.cancel_request_id


def test_visited_goal_anti_backtrack(visual_planner):
    h = visual_planner
    h.module._streaming_visual_search = True
    search = SearchHistory("找到蓝色集装箱", 1, ("live-nav", "", 0), (1, "", 0))
    search.visited_goals.append((4.0, 1.0, 0.4, 0.0))

    cands = [
        {"x": 4.2, "y": 1.2, "z": 0.4, "yaw": 0.0},
        {"x": 8.0, "y": 1.0, "z": 0.4, "yaw": 0.0},
    ]
    filtered = h.module._filter_search_candidates(search, cands)
    assert len(filtered) == 1 and abs(filtered[0]["x"] - 8.0) < 0.01

    all_close = [
        {"x": 4.2, "y": 1.2, "z": 0.4, "yaw": 0.0},
        {"x": 5.5, "y": 1.0, "z": 0.4, "yaw": 0.0},
    ]
    fallback = h.module._filter_search_candidates(search, all_close)
    assert len(fallback) == 2 and abs(fallback[0]["x"] - 5.5) < 0.01


def test_fast_vision_trigger_and_verify(visual_planner, monkeypatch):
    h = visual_planner
    h.module._visual_search_recheck_s = 100.0
    h.module._fast_vision = SimpleNamespace(
        detect=lambda _bgr, _inst: VisualPolicyOutput(
            target_visible=True,
            object_point=(500.0, 500.0),
            affordance_point=None,
            confidence=0.84,
            score=0.295,
            prob=0.84,
            reason="blue container",
        ),
        verify_crop=lambda _bgr, _bbox, _inst: {
            "verdict": "match",
            "model": "fast-vision:clip-vit-b-32",
            "reason": "clip match",
        },
    )

    h.module.submit_owned_instruction("找到蓝色集装箱", "fv-1")
    h.observe(100.1, x=0.0, depth_m=5.0)
    h.join()
    assert len(h.requests) == 1
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({"target_visible": False, "object_point": None, "candidate_id": "B", "reason": "check right"}),
    ))
    h.join()

    # High-prob fast-vision detection wakes VLM immediately despite recheck_s=100 without bypassing VLM decision.
    h.clock.mono = 20.0
    h.observe(100.2, x=1.0, depth_m=5.0)
    h.join()
    assert len(h.requests) == 1
    assert not h.module._active_goal.cancel_request_id

    h.clock.mono = 20.35
    h.observe(100.3, x=1.3, depth_m=4.7)
    h.join()
    assert h.module._fast_vision_triggers == 2
    assert len(h.requests) == 2
    assert h.module._active_goal is not None and not h.module._active_goal.cancel_request_id

    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({"target_visible": True, "object_point": [500, 500], "candidate_id": None, "reason": "blue container"}),
    ))
    assert h.module._active_goal.cancel_request_id

    h.clock.now = 100.4
    h.native(NavigationGoalState.CANCELLED)
    h.observe(100.5, x=1.3, depth_m=4.7)
    h.join()
    obj_task = h.module._active_goal
    assert obj_task is not None and obj_task.purpose == "object"

    # Frame 1 uses VLM, Frame 2 resolves instantly via fast_vision.verify_crop without calling VLM again.
    h.clock.now = 101.0
    h.native(NavigationGoalState.REACHED)
    h.observe(101.2, x=4.0, depth_m=2.0)
    h.join()
    assert len(h.requests) == 3
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({"target_id": obj_task.target.object_id, "verdict": "match", "reason": "vlm 1"}),
    ))
    h.observe(101.9, x=4.0, depth_m=2.0)
    h.join()
    assert len(h.requests) == 3
    owned_status = h.module.owned_instruction_status("fv-1")
    assert owned_status["terminal"] is True and owned_status["success"] is True
    assert json.loads(h.module.get_planner_status())["visual_search"]["fast_vision_verify_hits"] == 1

    # Standard VLA HTTP client normalizes 0..1 Affordance/Object points cleanly.
    vla = HTTPVLAPolicyClient("http://127.0.0.1:8050")
    monkeypatch.setattr(vla, "_post_json", lambda _path, _payload: {
        "target_visible": True,
        "object_point": [0.5, 0.4],
        "affordance_point": [0.6, 0.7],
        "reason": "vla",
    })
    out = vla.predict(np.zeros((64, 64, 3), dtype=np.uint8), "find blue container")
    assert out is not None
    assert out.object_point == (500.0, 400.0)
    assert out.affordance_point == (600.0, 700.0)


def test_visual_point_min_z_rejects_bare_floor():
    """Bare floor hits below min_z are rejected for 3D targets, while elevated faces succeed."""
    h, w = 480, 640
    intrinsics = CameraIntrinsics(fx=520.0, fy=520.0, cx=320.0, cy=240.0, width=w, height=h)
    mat = _cam_matrix(0.0, 0.0, 0.45)

    # Row 320 projects onto floor (z < 0.15 m even with upward probe), row 220 hits box height (z >= 0.45 m).
    floor_depth = np.full((h, w), 4.0, dtype=np.float32)
    assert (
        project_visual_point_to_target(
            500.0, 320.0 / (h - 1) * 1000.0, floor_depth, intrinsics, mat,
            object_id="vis-floor-rej", label="container", min_z=0.15,
        )
        is None
    )

    elevated = project_visual_point_to_target(
        500.0, 220.0 / (h - 1) * 1000.0, floor_depth, intrinsics, mat,
        object_id="vis-box-ok", label="container", min_z=0.15,
    )
    assert elevated is not None
    assert elevated[0].position[2] >= 0.15
    assert SemanticPlannerModule._target_min_z("找到蓝色集装箱") == 0.15
    assert SemanticPlannerModule._target_min_z("find floor mat") is None


def test_up_probe_rejects_far_horizon_jump():
    """Upward probe above floor pixels ignores elevated points >4 m behind the clicked patch."""
    h, w = 480, 640
    intrinsics = CameraIntrinsics(fx=520.0, fy=520.0, cx=320.0, cy=240.0, width=w, height=h)
    mat = _cam_matrix(0.0, 0.0, 0.45)

    # Clicked patch at row 276 sees floor at 5.0 m (z < 0.15 m), while rows <= 264 jump to 18.0 m corridor.
    depth = np.full((h, w), 5.0, dtype=np.float32)
    depth[:265, :] = 18.0
    assert (
        project_visual_point_to_target(
            500.0, 276.0 / (h - 1) * 1000.0, depth, intrinsics, mat,
            object_id="vis-jump", label="container", min_z=0.15,
        )
        is None
    )


def test_verification_rejects_empty_air_target(visual_planner):
    """Empty-air phantom target (no depth surface near expected standoff distance) rejects via depth-check."""
    h = visual_planner
    h.module.submit_owned_instruction("找到蓝色集装箱", "depth-ver-1")
    h.observe(100.1, x=0.0, depth_m=5.0)
    h.join()
    assert len(h.requests) == 1
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({"target_visible": True, "object_point": [500, 500], "candidate_id": None, "reason": "phantom"}),
    ))
    h.join()
    obj_task = h.module._active_goal
    assert obj_task is not None and obj_task.purpose == "object"

    # At standoff x=3.0 (expected target x=5.0 -> 2.0 m), scene depth is 15.0 m empty corridor.
    h.clock.now = 101.0
    h.native(NavigationGoalState.REACHED)
    h.observe(101.2, x=3.0, depth_m=15.0)
    h.join()
    h.join()
    ver = h.module._object_verifications[obj_task.target.object_id]
    assert ver["state"] == "mismatch"
    assert ver["evidence"][-1]["model"] == "depth-check"
    assert len(h.module._visual_rejected_positions) == 1
    for _ in range(50):
        h.join()
        if len(h.requests) >= 2:
            break
        time.sleep(0.02)
    assert len(h.requests) == 2
    assert h.requests[-1].request_id.startswith("semantic-visual-search-")


def test_prefetch_skips_rear_reversal(visual_planner):
    """Prefetch ignores rear (>85 deg) candidates so active forward legs are never interrupted mid-obstacle."""
    h = visual_planner
    h.module._streaming_visual_search = True
    h.module._visual_search_prefetch_m = 3.0
    h.module._visual_search_recheck_s = 100.0
    calls = {"n": 0}

    def query(**kw):
        calls["n"] += 1
        cands = (
            [{"x": 4.0, "y": 1.0, "z": 0.4, "yaw": 0.0, "route_cost_m": 4.1, "visible_cells": 30, "score": 25.0}]
            if calls["n"] == 1
            else [{"x": -4.0, "y": 0.0, "z": 0.4, "yaw": 3.1, "route_cost_m": 6.0, "visible_cells": 40, "score": 50.0}]
        )
        return {
            "request_id": "view-q",
            "available": True,
            "geometry_exhausted": False,
            "reason": "",
            "boot_id": kw["boot_id"],
            "map_id": kw["map_id"],
            "map_content_epoch": kw["map_content_epoch"],
            "frame_id": kw["frame_id"],
            "frame_epoch": 3,
            "reference_z": 0.4,
            "candidates": cands,
        }

    h.commands.query_semantic_views = query
    h.module.submit_owned_instruction("找到蓝色集装箱", "prefetch-fwd")
    h.observe(100.1, x=0.0, depth_m=5.0)
    h.join()
    assert len(h.requests) == 1
    assert h.module._active_goal is not None and abs(h.module._active_goal.pose.x - 4.0) < 0.05
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({"target_visible": False, "object_point": None, "candidate_id": "A", "reason": "go fwd"}),
    ))
    h.join()

    h.clock.mono = 20.0
    h.observe(100.2, x=2.0, depth_m=5.0)
    h.join()
    assert calls["n"] == 2
    assert len(h.requests) == 1
    assert abs(h.module._active_goal.pose.x - 4.0) < 0.05


# Verify visual search requests reasoning_effort='none' and verification requests 'low'.
def test_visual_search_verify_effort(visual_planner):
    h = visual_planner
    h.module.submit_owned_instruction("找到蓝色集装箱", "effort-1")
    h.observe(100.1, x=0.0, depth_m=5.0)
    h.join()
    assert len(h.requests) == 1
    assert h.requests[0].reasoning_effort == "none"

    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[0].request_id,
        model="kimi-vision",
        text=json.dumps({"target_visible": True, "object_point": [500, 500], "candidate_id": None, "reason": "blue container"}),
    ))
    h.join()
    h.clock.now = 101.0
    h.native(NavigationGoalState.REACHED)
    h.observe(101.2, x=3.0, depth_m=2.0)
    h.join()
    assert len(h.requests) == 2
    assert h.requests[1].request_id.startswith("semantic-verification-")
    assert h.requests[1].reasoning_effort == "low"


# Ensure prompts contain zero scene-specific prop names.
def test_general_prompts_no_scene_props():
    target = ObjectTarget("obj-1", "target", (2.0, 0.0, 0.5))
    sample = VerificationSample(100.0, target.position, (0.0, 0.0, 0.4), (10, 10, 80, 80), np.zeros((100, 100, 3), dtype=np.uint8))
    ver_prompt = verification_messages("find target", target, sample)[0]["content"]
    banned = ("container", "turret", "guardrail", "barrel", "crate", "machinery")
    for text in (_VISUAL_SEARCH_SYSTEM_PROMPT.lower(), ver_prompt.lower()):
        for word in banned:
            assert word not in text


# Verify heading-up minimap rendering and dual-view message assembly.
def test_topdown_minimap_and_dual_view():
    cands = [
        VisualSearchCandidate("A", 6.0, 1.0, 0.4, 0.2, 6.2, 40, 22.0, 10.0, "NE", pixel_uv=(250, 240)),
        VisualSearchCandidate("B", -3.0, -4.0, 0.4, -2.2, 5.0, 30, 18.0, -125.0, "SW", pixel_uv=None),
    ]
    minimap = render_topdown_minimap(
        (0.0, 0.0, 0.4, 0.0),
        cands,
        views=[{"x": 0.0, "y": 0.0, "yaw": 0.0, "range_m": 8.0, "horizontal_fov_rad": 1.1}],
        visited_goals=[(0.0, 0.0, 0.4, 0.0)],
        rejected_targets=[(2.0, 1.0, 0.4)],
        demoted_targets=[(-1.0, 2.0, 0.4)],
    )
    assert minimap.shape == (320, 320, 3) and int(minimap.sum()) > 0
    msgs = visual_search_messages(
        "find the water bottle",
        np.zeros((480, 640, 3), dtype=np.uint8),
        cands,
        (0.0, 0.0, 0.4, 0.0),
        demoted_targets=[(-1.0, 2.0, 0.4)],
        topdown_bgr=minimap,
    )
    img_details = [p["image_url"]["detail"] for p in msgs[1]["content"] if p.get("type") == "image_url"]
    assert img_details == ["low", "high"]


# Verify ApexNav-style semantic-vs-geometric weighting and medium-confidence steering.
def test_dual_track_frontier_ranking(visual_planner):
    cand_a = VisualSearchCandidate("A", 5.0, 2.0, 0.4, 0.3, 8.0, 20, 12.0, 25.0, "NE", pixel_uv=(120, 240))
    cand_b = VisualSearchCandidate("B", 4.0, -2.0, 0.4, -0.3, 4.0, 50, 45.0, -15.0, "SE", pixel_uv=(520, 240))

    strong = parse_visual_search_decision(json.dumps({
        "scene": "hallway doorway",
        "target_visible": False,
        "confidence": "low",
        "candidate_scores": {"A": 9.0, "B": 2.0},
        "candidate_id": "A",
        "reason": "doorway A leads to kitchen",
    }))
    assert rank_search_candidates([cand_a, cand_b], strong)[0].label == "A"

    weak = parse_visual_search_decision(json.dumps({
        "target_visible": False,
        "confidence": "low",
        "candidate_scores": {"A": 5.5, "B": 5.0},
        "candidate_id": "A",
        "reason": "uniform unknown corridor",
    }))
    assert rank_search_candidates([cand_a, cand_b], weak)[0].label == "B"

    h = visual_planner
    h.module.submit_owned_instruction("find bottle", "med-steer")
    h.observe(100.1, x=0.0, depth_m=6.0)
    h.join()
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({
            "target_visible": True,
            "confidence": "medium",
            "object_point": [500, 480],
            "candidate_scores": {"A": 4, "B": 8},
            "candidate_id": "B",
            "reason": "distant ambiguous silhouette",
        }),
    ))
    h.join()
    assert h.module._active_goal is not None and h.module._active_goal.purpose == "search"


# Verify CLOSER fast-reposition after 2 uncertain frames and reversible azimuth recovery.
def test_closer_fast_reposition_and_demotion(visual_planner):
    h = visual_planner
    h.module.submit_owned_instruction("find chair", "closer-1")
    h.observe(100.1, x=0.0, depth_m=5.0)
    h.join()
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({
            "scene": "office area",
            "target_visible": True,
            "confidence": "high",
            "object_point": [500, 500],
            "reason": "red chair ahead",
        }),
    ))
    h.join()
    obj = h.module._active_goal.target
    assert obj is not None

    h.clock.now = 101.0
    h.native(NavigationGoalState.REACHED)
    for t in (101.2, 101.8):
        h.observe(t, x=3.0, depth_m=2.0)
        h.join()
        h.module.llm_response._deliver(LLMResponse(
            request_id=h.requests[-1].request_id,
            model="kimi-vision",
            text=json.dumps({"target_id": obj.object_id, "verdict": "uncertain", "reason": "flat partial view"}),
        ))
    assert h.module._verification.state == "repositioning"

    same_angle = PoseStamped(Pose(Vector3(3.0, 0.0, 0.4), Quaternion.from_yaw(0.0)), frame_id="map", ts=102.0)
    fresh_angle = PoseStamped(Pose(Vector3(5.0, -2.5, 0.4), Quaternion.from_yaw(1.57)), frame_id="map", ts=102.0)
    h.module._finish_target_verification(h.module._verification, "uncertain", "inconclusive")
    assert h.module._visual_candidate_already_rejected(obj.position, same_angle) is True
    assert h.module._visual_candidate_already_rejected(obj.position, fresh_angle) is False
    h.clock.mono += 26.0
    assert h.module._visual_candidate_already_rejected(obj.position, same_angle) is False


# Verify 3D-Mem keyframe deduplication ignores nearly identical poses.
def test_keyframe_history_spatial_dedup(visual_planner):
    h = visual_planner
    h.module.submit_owned_instruction("find bottle", "kf-dedup")
    for idx, (mono, stamp, x_pos) in enumerate([(10.0, 100.1, 0.0), (12.0, 100.2, 0.4), (15.0, 100.3, 3.8)], 1):
        h.clock.mono = mono
        h.observe(stamp, x=x_pos, depth_m=5.0)
        h.join()
        h.module.llm_response._deliver(LLMResponse(
            request_id=h.requests[-1].request_id,
            model="kimi-vision",
            text=json.dumps({"scene": f"step-{idx}", "target_visible": False, "candidate_id": "A", "reason": "scan"}),
        ))
        h.join()
    assert [step_id for step_id, _, _ in h.module._visual_search_history] == [1, 3]


# Verify stale streaming prefetch never falls back to a secondary backup candidate.
def test_stale_prefetch_skips_backup(visual_planner):
    h = visual_planner
    h.module._streaming_visual_search = True
    h.module._visual_search_recheck_s = 100.0
    h.module.submit_owned_instruction("找到蓝色集装箱", "prefetch-stale")
    h.observe(100.1, x=0.0, depth_m=5.0)
    h.join()
    assert len(h.requests) == 1
    assert len(h.commands.goals) == 1
    assert h.module._active_goal is not None and abs(h.module._active_goal.pose.y - 1.0) < 0.05

    h.observe(100.5, x=4.0, depth_m=5.0)
    h.native(NavigationGoalState.REACHED)
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[0].request_id,
        model="kimi-vision",
        text=json.dumps({"target_visible": False, "candidate_id": "A", "candidate_scores": {"A": 9, "B": 3}, "reason": "go A"}),
    ))
    h.join()
    assert len(h.commands.goals) == 1
    assert h.module._search.pending is False


# Verify high ceiling/sky pixels are rejected when max_z is set.
def test_visual_point_rejects_ceiling():
    intrinsics = CameraIntrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480)
    depth_f32 = np.full((480, 640), 7.0, dtype=np.float32)
    mat = _cam_matrix(rz=0.5)

    assert project_visual_point_to_target(
        500.0,
        50.0,
        depth_f32,
        intrinsics,
        mat,
        object_id="ceil-reject",
        label="blue box",
        max_z=2.6,
    ) is None

    unbounded = project_visual_point_to_target(
        500.0,
        50.0,
        depth_f32,
        intrinsics,
        mat,
        object_id="ceil-allow",
        label="ceiling lamp",
        max_z=None,
    )
    assert unbounded is not None
    assert unbounded[0].position[2] > 2.8
    assert SemanticPlannerModule._target_max_z("find the blue chair") == 2.6
    assert SemanticPlannerModule._target_max_z("ceiling lamp") is None


# Verify ApexNav multi-view fast-vision consensus locks target after 2 distinct views.
def test_fast_vision_multiview_locks_target(visual_planner):
    h = visual_planner
    h.module._streaming_visual_search = True
    h.module._visual_search_recheck_s = 100.0
    h.module.submit_owned_instruction("find the bed", "fv-multi")
    h.observe(100.1, x=0.0, depth_m=5.0)
    h.join()
    assert len(h.requests) == 1

    # Single hit only wakes VLM early without cancelling search goal.
    hit_obs_1 = h.module._latest_observation
    out_1 = VisualPolicyOutput(
        target_visible=True,
        object_point=(500.0, 500.0),
        affordance_point=None,
        confidence=0.82,
        score=0.29,
        prob=0.82,
        reason="bed view 1",
    )
    assert h.module.ingest_fast_vision_hit(hit_obs_1, out_1, allow_lock=True) is False
    assert h.module._active_goal is not None and h.module._active_goal.purpose == "search"

    # Second spatially consistent hit from a shifted viewpoint (>= 0.45m) locks target for VLM verification.
    h.clock.mono = 21.0
    h.observe(100.4, x=0.6, depth_m=4.4)
    hit_obs_2 = h.module._latest_observation
    assert h.module.ingest_fast_vision_hit(hit_obs_2, out_1, allow_lock=True) is True
    h.join()
    obj_task = h.module._active_goal
    assert obj_task is not None and obj_task.purpose == "object"
    assert abs(obj_task.target.position[0] - 5.0) < 0.2


# Verify VLM timeout fallback follows local semantic_value when geometric scores tie.
def test_semantic_value_timeout_fallback():
    from decision.semantic_navigation.visual_grounding import VisualSearchDecision

    cand_low = VisualSearchCandidate("A", 4.0, 1.0, 0.4, 0.2, 4.0, 30, 10.0, 10.0, "E", None, 0.15)
    cand_high = VisualSearchCandidate("B", 4.0, -1.0, 0.4, -0.2, 4.0, 30, 10.0, -10.0, "E", None, 0.85)
    ranked = rank_search_candidates([cand_low, cand_high], VisualSearchDecision(False, None, None, "vlm_timeout"))
    assert [c.label for c in ranked] == ["B", "A"]


# Verify close-approach ring (<0.95m) falls back to secondary +0.30m standoff when inner ring is blocked.
def test_close_approach_fallback_ring(visual_planner):
    h = visual_planner
    h.module._approach_dist = 0.65

    def ring_preview(x, y, z):
        if math.hypot(float(x) - 5.0, float(y) - 0.0) < 0.80:
            return {"feasible": False, "start_valid": True, "frame_id": "map", "path": []}
        return {
            "feasible": True,
            "start_valid": True,
            "frame_id": "map",
            "path": [{"x": 0.0, "y": 0.0, "z": float(z)}, {"x": float(x), "y": float(y), "z": float(z)}],
        }

    h.commands.preview_plan = ring_preview
    h.module.submit_owned_instruction("find the bed", "close-approach")
    h.observe(100.1, x=0.0, depth_m=5.0)
    h.join()
    assert len(h.requests) == 1

    req = h.requests[-1]
    h.module.llm_response._deliver(LLMResponse(
        request_id=req.request_id,
        model="kimi-vision",
        text=json.dumps({
            "scene": "bedroom",
            "target_visible": True,
            "confidence": "high",
            "object_point": [500, 500],
            "candidate_id": None,
            "reason": "bed visible ahead",
        }),
    ))
    h.join()

    goal = h.module._active_goal
    assert goal is not None and goal.purpose == "object"
    assert abs(math.hypot(goal.pose.x - 5.0, goal.pose.y - 0.0) - 0.95) < 0.05


# Verify non-streaming visited-goal anti-backtrack and off-screen medium-confidence grounding.
def test_medium_offscreen_ground_and_nonstream_backtrack(visual_planner):
    h = visual_planner

    def rear_query(**kw):
        return {
            "request_id": "view-rear",
            "available": True,
            "geometry_exhausted": False,
            "reason": "",
            "boot_id": kw["boot_id"],
            "map_id": kw["map_id"],
            "map_content_epoch": kw["map_content_epoch"],
            "frame_id": kw["frame_id"],
            "frame_epoch": 3,
            "reference_z": 0.4,
            "candidates": [
                {"x": -4.0, "y": 0.0, "z": 0.4, "yaw": math.pi, "route_cost_m": 4.0, "visible_cells": 30, "score": 25.0},
            ],
        }

    h.commands.query_semantic_views = rear_query
    h.module.submit_owned_instruction("find the houseplant", "med-offscreen")
    h.observe(100.1, x=0.0, depth_m=4.0)
    h.join()
    assert len(h.requests) == 1
    search = h.module._search
    assert search is not None and len(search.visited_goals) == 1

    kept = h.module._filter_search_candidates(search, [
        {"x": 1.0, "y": 0.0, "z": 0.4, "yaw": 0.0},
        {"x": 3.0, "y": 0.0, "z": 0.4, "yaw": 0.0},
    ])
    assert [c["x"] for c in kept] == [3.0]

    fallback = h.module._filter_search_candidates(search, [
        {"x": 0.9, "y": 0.0, "z": 0.4, "yaw": 0.0},
        {"x": 1.4, "y": 0.0, "z": 0.4, "yaw": 0.0},
    ])
    assert [c["x"] for c in fallback] == [1.4, 0.9]

    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({
            "scene": "living room",
            "target_visible": True,
            "confidence": "medium",
            "object_point": [500, 500],
            "candidate_id": "A",
            "reason": "potted plant visible straight ahead while A is behind",
        }),
    ))
    h.join()

    goal = h.module._active_goal
    assert goal is not None and goal.purpose == "object"
    assert abs(goal.target.position[0] - 4.0) < 0.2


# Verify bbox projection selects foreground cluster over distant back-wall depth leakage.
def test_foreground_bbox_depth_ignores_wall():
    intrinsics = CameraIntrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480)
    depth = np.full((480, 640), 6.0, dtype=np.float32)
    depth[195:285, 290:350] = 1.8

    grounded = project_bbox_to_target(
        (240, 160, 400, 320),
        depth,
        intrinsics,
        _cam_matrix(0.0, 0.0, 0.5),
        object_id="fg-plant",
        label="houseplant",
        min_z=0.1,
        max_z=2.5,
    )
    assert grounded is not None
    assert abs(grounded[0].position[0] - 1.8) < 0.25


# Verify frontier snapshot collage picks matching forward views and attaches high-detail prompt image.
def test_frontier_snapshots_collage_matches_best_view():
    cands = [
        VisualSearchCandidate("A", 4.0, 2.0, 0.5, 0.4, 4.5, 30, 50.0, 20.0, "NE", pixel_uv=None, semantic_value=0.72),
        VisualSearchCandidate("B", -4.0, -2.0, 0.5, -2.6, 5.0, 25, 35.0, -145.0, "SW", pixel_uv=None, semantic_value=0.31),
    ]
    snaps = [
        {"bgr": np.full((240, 320, 3), 90, dtype=np.uint8), "x": 1.6, "y": 0.9, "yaw": math.atan2(1.1, 2.4), "note": "doorway"},
        {"bgr": np.full((240, 320, 3), 40, dtype=np.uint8), "x": 0.0, "y": 0.0, "yaw": -2.5, "note": "kitchen"},
    ]
    collage = render_frontier_snapshots(cands, snaps)
    assert collage is not None
    assert collage.shape == (180, 480, 3) and int(collage.sum()) > 0

    minimap = render_topdown_minimap((0.0, 0.0, 0.4, 0.0), cands)
    msgs = visual_search_messages(
        "find the toilet",
        np.full((480, 640, 3), 50, dtype=np.uint8),
        cands,
        (0.0, 0.0, 0.4, 0.0),
        topdown_bgr=minimap,
        frontier_collage_bgr=collage,
    )
    details = [p["image_url"]["detail"] for p in msgs[1]["content"] if p.get("type") == "image_url"]
    assert details == ["low", "high", "high"]


# Verify online 3D landmark clustering, multi-hit room gating, and priors.
def test_online_scene_memory_rooms_and_priors(tmp_path: Path):
    mem = OnlineSceneMemory()
    mem.observe_landmark("refrigerator", (6.0, 2.0, 0.8), 0.85)
    mem.observe_landmark("stove", (6.4, 2.2, 0.8), 0.80)
    mem.observe_landmark("bed", (-4.0, -2.0, 0.5), 0.90)
    mem.observe_landmark("doorway", (-2.5, -1.5, 1.2), 0.75)

    # Single-hit observations stay provisional and never vote room types.
    assert mem.infer_zone_room(6.0, 2.0)[0] == "unknown"
    assert mem.query_landmarks("bed")[0]["provisional"] is True

    # Multi-hit observations confirm landmarks and enable room priors + persistence.
    mem.observe_landmark("refrigerator", (6.05, 2.05, 0.8), 0.87)
    mem.observe_landmark("bed", (-4.05, -2.0, 0.5), 0.91)
    assert mem.infer_zone_room(6.0, 2.0)[0] == "kitchen"
    assert mem.infer_zone_room(-4.0, -2.0)[0] == "bedroom"
    assert mem.frontier_room_prior(6.0, 2.0, "find the toilet") < 0.0
    assert mem.frontier_room_prior(-2.5, -1.5, "find the toilet") > 0.0
    saved = mem.save_json(tmp_path / "rooms.json")
    loaded = OnlineSceneMemory.load_json(saved)
    assert [n.label for n in loaded.nodes if n.label != "doorway"] == ["refrigerator", "bed"]

    summary = mem.summarize_for_prompt(
        (0.0, 0.0),
        [
            VisualSearchCandidate("A", -2.5, -1.5, 0.4, -2.5, 2.9, 20, 40.0, -145.0, "SW"),
            VisualSearchCandidate("B", 6.0, 2.0, 0.4, 0.3, 6.3, 20, 30.0, 18.0, "NE"),
        ],
    )
    assert "kitchen" in summary and "doorway" in summary


def test_project_point_rejects_sparse_d435i_outliers():
    h, w = 480, 640
    intrinsics = CameraIntrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=w, height=h)
    mat = _cam_matrix(0.0, 0.0, 0.5)

    # Sparse speckles (6 pixels in 37x37 patch < 5%) must be rejected under d435i voiding.
    sparse_depth = np.zeros((h, w), dtype=np.float32)
    for dy, dx in ((-4, -4), (-2, 1), (0, 0), (3, -2), (6, 5), (-7, 6)):
        sparse_depth[240 + dy, 320 + dx] = 4.2
    assert project_visual_point_to_target(
        500.0, 500.0, sparse_depth, intrinsics, mat, object_id="vis-sparse", label="tool cart",
    ) is None

    # Dense 12x12 valid patch (>= 5% coverage) still projects cleanly.
    dense_depth = np.zeros((h, w), dtype=np.float32)
    dense_depth[234:246, 314:326] = 4.2
    grounded = project_visual_point_to_target(
        500.0, 500.0, dense_depth, intrinsics, mat, object_id="vis-dense", label="tool cart",
    )
    assert grounded is not None
    assert abs(grounded[0].position[0] - 4.2) < 0.05


def test_off_fov_visual_verification_triggers_reobserve(visual_planner):
    h = visual_planner
    statuses: list[str] = []
    h.module.planner_status.subscribe(statuses.append)

    h.module.submit_owned_instruction("find the tool cart", "off-fov-1")
    h.observe(100.1, x=0.0, depth_m=5.0)
    h.join()
    req = h.requests[-1]
    h.module.llm_response._deliver(LLMResponse(
        request_id=req.request_id,
        model="kimi-vision",
        text=json.dumps({
            "scene": "factory",
            "target_visible": True,
            "confidence": "high",
            "object_point": [500, 500],
            "candidate_id": None,
            "reason": "red tool cart ahead",
        }),
    ))
    h.join()
    assert h.module._active_goal is not None and h.module._active_goal.purpose == "object"

    h.native(NavigationGoalState.REACHED)
    state = h.module._verification
    assert state is not None and state.state == "waiting"

    h.clock.now = 102.0
    rear_cam = np.array(
        [
            [0.0, 0.0, -1.0, 3.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, -1.0, 0.0, 0.5],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    intrinsics = CameraIntrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480)
    h.module.observation._deliver(SemanticObservation(
        sequence=2,
        source_ts=102.0,
        completed_ts=102.0,
        source_generation=1,
        status="negative",
        map_id="",
        content_epoch=0,
        robot_pose=PoseStamped(Pose(Vector3(3.0, 0.0, 0.4), Quaternion.from_yaw(math.pi)), frame_id="map", ts=102.0),
        image=Image(np.full((480, 640, 3), 64, dtype=np.uint8), format=ImageFormat.BGR, ts=102.0),
        depth=Image(np.full((480, 640), 4.0, dtype=np.float32), format=ImageFormat.DEPTH_F32, ts=102.0),
        camera_info=intrinsics,
        map_from_camera=rear_cam,
        scene_graph=SceneGraph(objects=[], ts=102.0, frame_id="map", map_id="", content_epoch=0),
    ))
    assert "REOBSERVING_TARGET" in statuses
    h.join()
    assert h.module._active_goal is not None and abs(h.module._active_goal.pose.x - 3.85) < 0.1


def test_visual_search_uses_uniform_history_snapshots(visual_planner):
    h = visual_planner
    mem = h.module._scene_memory
    img = np.full((240, 320, 3), 80, dtype=np.uint8)
    for step, x_pos in enumerate((0.0, 1.2, 2.4, 3.6, 4.8, 6.0), 1):
        mem.record_snapshot(img, x_pos, 0.0, 0.4, 0.0, labels=(f"lm{step}",), ts=100.0 + step)
    mem.mark_branch_rejected(1, "north_blocked")

    h.module.submit_owned_instruction("find chair", "hist-1")
    h.observe(110.0, x=8.0, depth_m=5.0)
    h.join()
    assert len(h.requests) == 1
    user_texts = [p["text"] for p in h.requests[0].messages[1]["content"] if p.get("type") == "text"]
    joined = "\n".join(user_texts)
    assert "snap_01" in joined
    assert "rejected=north_blocked" in joined


def test_search_exhausted_terminates_and_spatial_dedup(visual_planner):
    h = visual_planner
    h.module.submit_owned_instruction("find houseplant", "dedup-1")
    h.observe(100.1, x=0.0, depth_m=5.0)
    h.join()

    # Duplicate visual detections within 0.85m reuse candidate slot rather than exhausting budget.
    for x_off in (5.0, 5.4):
        oid = f"visual-target-{x_off}"
        tgt = ObjectTarget(oid, "houseplant", (x_off, 0.0, 0.4))
        h.module._visual_grounded_targets["visual-target-1"] = ObjectTarget("visual-target-1", "houseplant", (5.0, 0.0, 0.4))
        assert h.module._duplicate_visual_target_id(tgt.position) == "visual-target-1"

    # Visual search permits up to 6 candidates, then marks instruction terminal FAILED on exhaustion.
    for i in range(6):
        h.module._object_candidates[f"cand-{i}"] = "mismatch"
    h.module._visual_grounded_targets["cand-extra"] = ObjectTarget("cand-extra", "houseplant", (9.0, 0.0, 0.4))
    h.observe(100.2, x=0.0, depth_m=5.0)
    h.module._queue_observation_goal("find houseplant", "cand-extra")
    status = h.module.owned_instruction_status("dedup-1")
    assert status["terminal"] is True and status["state"] == "TARGET_SEARCH_EXHAUSTED"


def test_unprojected_visual_hit_downgraded(visual_planner):
    h = visual_planner
    h.module.submit_owned_instruction("find television", "unproj-1")
    h.observe(100.1, x=0.0, depth_m=50.0)
    h.join()
    assert len(h.requests) == 1

    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({
            "scene": "hallway",
            "target_visible": True,
            "confidence": "high",
            "object_point": [500, 500],
            "candidate_id": "A",
            "reason": "distant glare looks like tv",
        }),
    ))
    h.join()
    assert h.step_events[-1]["target"] is None
    assert h.step_events[-1]["decision"].target_visible is False
    assert h.step_events[-1]["decision"].confidence == "low"
    assert "[unprojected_3d]" in h.step_events[-1]["decision"].reason


def test_contrastive_prompts_and_no_outdoor_pollution():
    from scripts.fast_vision_server import _INDUSTRIAL_LANDMARK_CLASSES, _build_clip_prompts

    assert "shipping container" not in _INDUSTRIAL_LANDMARK_CLASSES
    assert "cargo container" not in _INDUSTRIAL_LANDMARK_CLASSES

    pos, neg, _classes = _build_clip_prompts("find the orange warehouse storage rack")
    assert any("orange warehouse storage rack" in p for p in pos)
    assert any("tool cart" in n for n in neg)

    mem = OnlineSceneMemory()
    mem.observe_landmark("tool cart", (58.0, 44.0, 0.5), conf=0.9)
    mem.observe_landmark("tool cart", (58.1, 44.0, 0.5), conf=0.9)
    mem.observe_landmark("workbench", (55.0, 30.0, 0.9), conf=0.9)
    mem.observe_landmark("workbench", (55.1, 30.1, 0.9), conf=0.9)
    assert mem.infer_zone_room(58.0, 44.0)[0] != "exterior_yard"

    sample = VerificationSample(100.0, (58.0, 44.0, 0.49), (57.0, 43.0, 0.4), (10, 10, 90, 90), np.zeros((100, 100, 3), dtype=np.uint8))
    state = TargetVerification("t1", 0, "find orange warehouse storage rack", ObjectTarget("v1", "storage rack", sample.position), 100.0, 120.0)
    msgs = SemanticPlannerModule._augment_verification_messages(
        verification_messages(state.instruction, state.target, sample),
        state,
        sample,
    )
    sys_txt = msgs[0]["content"].lower()
    assert "rolling drawer cart" in sys_txt
    assert "multi-tier" in sys_txt
    meta = json.loads(msgs[1]["content"][0]["text"])
    assert meta["metric_hints"]["target_z_m"] == pytest.approx(0.49, abs=0.01)


def test_mismatch_resumes_native_search_when_scene_stale(visual_planner):
    h = visual_planner
    h.module.submit_owned_instruction("find the sofa", "ep08-1")
    h.observe(100.1, x=0.0, depth_m=5.0)
    h.join()
    h.module.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="kimi-vision",
        text=json.dumps({"target_visible": True, "confidence": "high", "object_point": [500, 500], "candidate_id": None, "reason": "armchair"}),
    ))
    h.join()
    obj_task = h.module._active_goal
    assert obj_task is not None and obj_task.purpose == "object"

    # Arrive and send VLM verification mismatch after scene graph timestamp becomes >0.75s stale.
    h.clock.now = 101.0
    h.native(NavigationGoalState.REACHED)
    h.observe(101.2, x=4.0, depth_m=2.0)
    h.join()
    req_ver = h.requests[-1]
    h.clock.now = 104.5
    h.module.llm_response._deliver(LLMResponse(
        request_id=req_ver.request_id,
        model="kimi-vision",
        text=json.dumps({"target_id": obj_task.target.object_id, "verdict": "mismatch", "reason": "armchair not sofa"}),
    ))
    h.join()
    status = h.module.owned_instruction_status("ep08-1")
    assert status["state"] != "TARGET_MISMATCH"
    assert status["terminal"] is False
    assert (h.module._search is not None and h.module._search.pending is False) or status["state"] == "SEARCHING"


def test_fast_vision_client_timeout_backoff_and_localhost_proxy():
    local_fv = FastVisionClient("http://127.0.0.1:18765")
    remote_fv = FastVisionClient("http://10.0.0.5:18765")
    assert local_fv._timeout_s == pytest.approx(8.0)
    assert local_fv._opener is not None
    assert remote_fv._opener is None
    t0 = time.monotonic()
    local_fv._trip_backoff()
    assert 0.5 <= (local_fv._backoff_until_s - t0) <= 1.2


def test_fast_vision_local_verify_only_and_approach_failure_resume(visual_planner, monkeypatch):
    """Verify fast_vision_verify_only skips midroute check, local Shot1/2 avoids LLM, and FAILED resumes search."""
    h = visual_planner
    mod = h.module
    mod._fast_vision_verify_only = True
    called_detect = []

    class _LocalVerifyStub:
        def detect(self, bgr, inst):
            called_detect.append(inst)
            return None

        def verify_crop(self, bgr, bbox, inst):
            return {
                "verdict": "match",
                "prob": 0.94,
                "margin": 0.05,
                "model": "fast-vision:siglip2-vit-b-16",
                "reason": "clear match",
            }

    mod._fast_vision = _LocalVerifyStub()
    mod.submit_owned_instruction("find dining table", "fv-local-1")
    h.observe(100.1, x=0.0, depth_m=5.0)
    h.join()
    # Dispatch search move, then verify midroute does NOT launch _run_fast_vision_check.
    mod.llm_response._deliver(LLMResponse(
        request_id=h.requests[-1].request_id,
        model="fast-vision:siglip2",
        text=json.dumps({"target_visible": False, "candidate_id": "A", "reason": "go A"}),
    ))
    h.join()
    h.observe(102.0, x=0.5, depth_m=5.0)
    h.join()
    assert called_detect == []

    # Simulate visual-grounded target whose approach fails -> demotes target and resumes frontier search.
    tgt = ObjectTarget("vis-blocked", "dining table", (4.0, 0.0, 0.5))
    mod._visual_grounded_targets[tgt.object_id] = tgt
    mod._queue_observation_goal("find dining table", tgt.object_id)
    h.native(NavigationGoalState.CANCELLED)
    h.observe(102.5, x=0.5, depth_m=5.0)
    h.join()
    h.native(NavigationGoalState.FAILED)
    h.join()
    assert mod._object_candidates[tgt.object_id] == "path_blocked"
    owned = mod.owned_instruction_status("fv-local-1")
    assert owned["terminal"] is False

    # Now test is_fast_vision_local two-shot verify via FastVisionClient with 0 extra LLM requests.
    mod2_llm = mod._backends.llm_module
    mod2_llm.client = SimpleNamespace(supports_vision=True, is_fast_vision_local=True)
    mod._verification_min_interval_s = 0.0
    tgt2 = ObjectTarget("vis-ok", "dining table", (6.5, 0.0, 0.5))
    mod._visual_grounded_targets[tgt2.object_id] = tgt2
    req_count_before = len(h.requests)
    mod._queue_observation_goal("find dining table", tgt2.object_id)
    h.join()
    h.native(NavigationGoalState.REACHED)
    h.observe(110.0, x=5.6, depth_m=1.0)
    h.join()
    h.observe(110.5, x=5.6, depth_m=1.0)
    h.join()
    owned_done = mod.owned_instruction_status("fv-local-1")
    assert owned_done["terminal"] is True and owned_done["success"] is True
    assert len(h.requests) == req_count_before
    assert mod._fast_vision_verify_hits == 2


def test_observation_dispatch_and_status_no_deadlock(visual_planner):
    """Concurrent owned_instruction_status polling and terminal verification dispatch must not deadlock."""
    import threading
    from types import SimpleNamespace

    from decision.semantic_navigation.observation import ObjectTarget
    from decision.semantic_navigation.verification import TargetVerification

    h = visual_planner
    mod = h.module
    mod.submit_owned_instruction("find television", "deadlock-test")
    h.observe(100.1, x=0.0, depth_m=5.0)
    h.join()

    tgt1 = ObjectTarget("vis-1", "television", (4.0, 0.0, 1.0))
    tgt2 = ObjectTarget("vis-2", "television", (5.0, 1.5, 1.0))
    mod._visual_grounded_targets[tgt1.object_id] = tgt1
    mod._visual_grounded_targets[tgt2.object_id] = tgt2
    prev = TargetVerification("t1", mod._symbolic_llm_instruction_epoch, "find television", tgt1, 99.0, 200.0, state="mismatch")
    mod._verification = prev

    pose = mod._current_robot_pose
    assert pose is not None
    req = SimpleNamespace(
        instruction="find television",
        instruction_epoch=mod._symbolic_llm_instruction_epoch,
        target=tgt2,
        robot_pose=pose,
        verification_task_id="t1",
    )
    mod._pending_observation = req

    errors: list[Exception] = []
    stop_flag = threading.Event()

    def _poll_status() -> None:
        try:
            while not stop_flag.is_set():
                mod.owned_instruction_status("deadlock-test")
        except Exception as exc:
            errors.append(exc)

    def _dispatch_obs() -> None:
        try:
            for _ in range(25):
                mod._pending_observation = req
                mod._select_observation_goal(req, lambda *_a: {
                    "feasible": True, "start_valid": True, "frame_id": "map",
                    "path": [{"x": 0.0, "y": 0.0, "z": 0.0}, {"x": 3.0, "y": 0.0, "z": 0.0}],
                })
        except Exception as exc:
            errors.append(exc)

    t1 = threading.Thread(target=_poll_status, daemon=True)
    t2 = threading.Thread(target=_dispatch_obs, daemon=True)
    t1.start()
    t2.start()
    t2.join(timeout=2.0)
    stop_flag.set()
    t1.join(timeout=2.0)
    assert not t2.is_alive() and not t1.is_alive()
    assert not errors





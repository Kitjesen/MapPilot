"""Tests for Navigent P0 depth IQR gating, ExecutionCritic, and SemanticPlanner wiring."""

from __future__ import annotations

import json
import math
import threading
from types import SimpleNamespace

import numpy as np

from decision.modules.llm import LLMResponse
from decision.modules.semantic_planner import SemanticPlannerModule
from decision.semantic_navigation.execution_critic import ExecutionCritic
from decision.semantic_navigation.visual_grounding import project_visual_point_to_target
from nav.services.goals import GoalService
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import NavigationCommandKind, NavigationCommandReceipt, NavigationState
from runtime.msgs.semantic import SceneGraph, SemanticObservation
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat


def _cam_matrix(rx: float = 0.0, ry: float = 0.0, rz: float = 0.5) -> np.ndarray:
    return np.array(
        [
            [0.0, 0.0, 1.0, rx],
            [-1.0, 0.0, 0.0, ry],
            [0.0, -1.0, 0.0, rz],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


def test_point_depth_iqr_rejects_bleed():
    """Scattered doorway-bleed depth is rejected, while solid foreground isolates cleanly."""
    h, w = 480, 640
    intrinsics = CameraIntrinsics(fx=520.0, fy=520.0, cx=320.0, cy=240.0, width=w, height=h)
    mat = _cam_matrix(0.0, 0.0, 0.5)

    # Uniform surface at 3.0m succeeds.
    clean = np.full((h, w), 3.0, dtype=np.float32)
    res_clean = project_visual_point_to_target(500.0, 500.0, clean, intrinsics, mat, object_id="c1", label="wall")
    assert res_clean is not None
    assert abs(res_clean[0].position[0] - 3.0) < 0.05

    # Mixed doorway-bleed gradient spanning 2.0m..8.5m without any coherent foreground cluster fails.
    scattered = np.full((h, w), 8.5, dtype=np.float32)
    cy, cx = 240, 320
    ramp = np.linspace(2.0, 8.5, 17, dtype=np.float32)
    scattered[cy - 8 : cy + 9, cx - 8 : cx + 9] = np.broadcast_to(ramp, (17, 17))
    assert project_visual_point_to_target(
        500.0, 500.0, scattered, intrinsics, mat, object_id="c2", label="doorway", max_depth_iqr_m=0.6,
    ) is None

    # Coherent foreground cluster (>=20% of patch, >=5 pixels at 2.4m) in front of 9.0m background isolates 2.4m.
    fg_bg = np.full((h, w), 9.0, dtype=np.float32)
    fg_bg[cy - 4 : cy + 5, cx - 4 : cx + 5] = 2.4  # 9x9 = 81 of 289 patch pixels (~28%)
    res_fg = project_visual_point_to_target(
        500.0, 500.0, fg_bg, intrinsics, mat, object_id="c3", label="chair", max_depth_iqr_m=0.6,
    )
    assert res_fg is not None
    assert abs(res_fg[0].position[0] - 2.4) < 0.1


def test_critic_entrance_passed():
    """Passing a same-floor doorway alerts once; another-floor doorway is ignored."""
    critic = ExecutionCritic()
    doorways = [
        ("d_same", (2.0, 0.4, 0.5), True),
        ("d_upstairs", (2.0, -0.4, 3.5), True),
    ]
    critic.update_entrances(doorways, (0.0, 0.0, 0.5, 0.0))
    assert critic.step((0.0, 0.0, 0.5, 0.0)) == []
    assert critic.step((1.5, 0.0, 0.5, 0.0)) == []

    alerts = critic.step((2.8, 0.0, 0.5, 0.0))
    assert [a.kind for a in alerts] == ["entrance_passed"]
    assert alerts[0].entity_id == "d_same"
    # Does not re-fire for the already-alerted doorway.
    assert critic.step((3.5, 0.0, 0.5, 0.0)) == []


def test_critic_target_receding():
    """Receding from a bound target or walking past it triggers one-shot target alerts."""
    critic = ExecutionCritic()
    critic.bind_target("p1", "sofa", (3.0, 0.0, 0.5), (0.0, 0.0, 0.5, 0.0))
    assert critic.step((0.0, 0.0, 0.5, 0.0)) == []
    assert critic.step((0.6, 0.0, 0.5, 0.0)) == []  # approaching

    alerts = critic.step((0.0, 0.0, 0.5, 0.0))  # moved back 0.6m > 0.35m
    assert [a.kind for a in alerts] == ["target_receding"]

    critic.bind_target("p2", "table", (2.0, 0.3, 0.5), (0.0, 0.0, 0.5, 0.0))
    assert critic.step((1.2, 0.0, 0.5, 0.0)) == []
    alerts2 = critic.step((2.6, 0.0, 0.5, 0.0))
    assert [a.kind for a in alerts2] == ["target_passed"]


def test_critic_stair_progress():
    """Climb critic flags opposite vertical motion and flat stalls only for stair instructions."""
    critic = ExecutionCritic()
    assert critic.step((0.0, 0.0, 0.5, 0.0), instruction="go upstairs") == []
    contra = critic.step((0.4, 0.0, 0.4, 0.0), instruction="go upstairs")
    assert [a.kind for a in contra] == ["climb_contradicted"]

    critic.reset()
    critic.step((0.0, 0.0, 0.5, 0.0), instruction="climb up the stairs")
    assert critic.step((0.3, 0.0, 0.5, 0.0), instruction="climb up the stairs") == []
    assert critic.step((0.6, 0.0, 0.5, 0.0), instruction="climb up the stairs") == []
    stalled = critic.step((0.9, 0.0, 0.5, 0.0), instruction="climb up the stairs")
    assert [a.kind for a in stalled] == ["climb_stalled"]

    critic.reset()
    critic.step((0.0, 0.0, 0.5, 0.0), instruction="find the chair")
    assert critic.step((0.4, 0.0, 0.3, 0.0), instruction="find the chair") == []


def test_critic_loop_detection():
    """Revisiting an earlier pose with unchanged landmark progress triggers loop_suspected."""
    critic = ExecutionCritic()
    poses = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (1.0, 0.0), (0.2, 0.0)]
    alerts = []
    for x, y in poses:
        alerts.extend(critic.step((x, y, 0.5, 0.0), progress_count=2))
    assert [a.kind for a in alerts] == ["loop_suspected"]

    critic.reset()
    alerts_progressed = []
    for idx, (x, y) in enumerate(poses):
        alerts_progressed.extend(critic.step((x, y, 0.5, 0.0), progress_count=2 + idx))
    assert alerts_progressed == []


def test_midroute_critic_wakes_vlm(monkeypatch):
    """Passing a recorded doorway midroute wakes VLM before recheck_s and injects alert text."""
    clock = SimpleNamespace(now=100.0, mono=10.0)
    monkeypatch.setattr("decision.modules.semantic_planner.time.time", lambda: clock.now)
    monkeypatch.setattr("decision.modules.semantic_planner.time.monotonic", lambda: clock.mono)
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)

    class _FakeTimer:
        def __init__(self, interval, fn, args=()):
            self.daemon = True
        def start(self):
            return None
        def cancel(self):
            return None

    threads: list[threading.Thread] = []
    orig_thread = threading.Thread
    monkeypatch.setattr(
        "decision.modules.semantic_planner.threading",
        SimpleNamespace(
            Thread=lambda **kw: threads.append(orig_thread(**kw)) or threads[-1],
            Timer=_FakeTimer,
            Event=threading.Event,
            RLock=threading.RLock,
            Lock=threading.Lock,
        ),
    )

    class _FakeCommands:
        def preview_plan(self, x, y, z):
            return {"feasible": True, "start_valid": True, "frame_id": "map", "path": [{"x": x, "y": y, "z": z}]}

        def send_goal(self, x, y, z, yaw, *, task_id, request_id, acceptance_radius_m=None, continue_motion=False):
            return NavigationCommandReceipt(
                accepted=True, kind=NavigationCommandKind.GOAL,
                task_id=task_id, request_id=request_id, reason="", endpoint_timestamp_s=100.0,
            )

        def query_semantic_views(self, **kw):
            return {
                "request_id": "vq", "available": True, "geometry_exhausted": False, "reason": "",
                "boot_id": kw["boot_id"], "map_id": kw["map_id"], "map_content_epoch": kw["map_content_epoch"],
                "frame_id": kw["frame_id"], "frame_epoch": 1, "reference_z": 0.4,
                "candidates": [{"x": 5.0, "y": -0.5, "z": 0.4, "yaw": 0.0, "route_cost_m": 5.0, "visible_cells": 30, "score": 25.0}],
            }

    cmds = _FakeCommands()
    goals = GoalService(command_module="nav.commands")
    goals.on_system_modules({"nav.commands": cmds})
    goals.setup()
    module = SemanticPlannerModule(
        map_query=SimpleNamespace(), approach_distance=2.0,
        visual_search=True, allow_live_mapless=True,
        visual_search_recheck_s=10.0,
    )
    module.setup()
    module.on_system_modules({
        "nav.commands": cmds, "nav.goals": goals,
        "LLMModule": SimpleNamespace(client=SimpleNamespace(supports_vision=True)),
    })
    module.nav_command.subscribe(goals.goal_command._deliver)
    goals.goal_status.subscribe(module.goal_status._deliver)
    goals.task_status.subscribe(module.navigation_goal_status._deliver)
    requests = []
    module.llm_request.subscribe(requests.append)
    module.navigation_state._deliver(NavigationState(boot_id="live-nav", sequence=1, map_id="", map_content_epoch=0))

    seq = {"obs": 0}
    intrinsics = CameraIntrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480)

    def observe(stamp: float, x: float):
        seq["obs"] += 1
        clock.now = stamp
        module.observation._deliver(SemanticObservation(
            sequence=seq["obs"], source_ts=stamp, completed_ts=stamp, source_generation=1,
            status="negative", map_id="", content_epoch=0,
            robot_pose=PoseStamped(Pose(Vector3(x, 0.0, 0.5), Quaternion.from_yaw(0.0)), frame_id="map", ts=stamp),
            image=Image(np.full((480, 640, 3), 64, dtype=np.uint8), format=ImageFormat.BGR, ts=stamp),
            depth=Image(np.full((480, 640), 5.0, dtype=np.float32), format=ImageFormat.DEPTH_F32, ts=stamp),
            camera_info=intrinsics,
            map_from_camera=_cam_matrix(x, 0.0, 0.5),
            scene_graph=SceneGraph(objects=[], ts=stamp, frame_id="map", map_id="", content_epoch=0),
        ))

    def join():
        for t in tuple(threads):
            t.join(3.0)
        threads.clear()

    try:
        module._scene_memory.observe_landmark("doorway", (2.0, 0.4, 0.5), 0.9)
        module.submit_owned_instruction("find the chair", "exp-1")
        observe(100.1, 0.0)
        join()
        assert len(requests) == 1

        module.llm_response._deliver(LLMResponse(
            request_id=requests[-1].request_id, model="kimi-vision",
            text=json.dumps({"target_visible": False, "object_point": None, "candidate_id": "A", "reason": "go forward"}),
        ))
        join()
        assert module._active_goal is not None and module._active_goal.purpose == "search"

        # Advance only 2.0s (< visual_search_recheck_s=10.0s) and walk past doorway at x=2.0.
        clock.mono = 12.0
        observe(100.2, 1.2)
        assert len(requests) == 1
        observe(100.3, 2.8)
        assert len(requests) == 2

        user_parts = requests[-1].messages[1]["content"]
        prompt_text = "\n".join(p["text"] for p in user_parts if p.get("type") == "text")
        assert "Execution alerts:" in prompt_text
        assert "entrance_passed" in prompt_text
        critic_stats = module.health()["semantic_planner"]["execution_critic"]
        assert critic_stats.get("entrance_passed", 0) >= 1
    finally:
        module.stop()
        goals.stop()


def test_pose_tick_escalates_critic_to_route_review(monkeypatch):
    """Pose ticks invoke ExecutionCritic and escalate severe geometric alerts to RouteReview backtrack."""
    clock = SimpleNamespace(now=100.0, mono=10.0)
    monkeypatch.setattr("decision.modules.semantic_planner.time.time", lambda: clock.now)
    monkeypatch.setattr("decision.modules.semantic_planner.time.monotonic", lambda: clock.mono)
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)

    threads: list[threading.Thread] = []
    orig_thread = threading.Thread
    monkeypatch.setattr(
        "decision.modules.semantic_planner.threading",
        SimpleNamespace(
            Thread=lambda **kw: threads.append(orig_thread(**kw)) or threads[-1],
            Timer=threading.Timer,
            Event=threading.Event,
            RLock=threading.RLock,
            Lock=threading.Lock,
        ),
    )

    module = SemanticPlannerModule(map_query=SimpleNamespace(), allow_live_mapless=True)
    dispatched: list[tuple[float, float, str]] = []
    module._dispatch_navigation_goal = lambda pose, *, instruction="", purpose="goal", **kw: dispatched.append((pose.x, pose.y, purpose))
    module._current_instruction = "find chair"
    module._scene_memory.record_pose(0.0, 0.0, 0.5, 0.0, snapshot_id="snap_01")
    module._scene_memory.record_pose(3.2, 0.0, 0.5, 0.0, snapshot_id="snap_02")

    # Walk a loop > 3.5m from node 1 (3.2, 0.0) and back with unchanged landmark progress -> backtracks to node 0.
    for idx, (x, y) in enumerate(((3.2, 0.0), (4.4, 0.0), (5.5, 0.0), (4.4, 0.0), (3.3, 0.0)), 1):
        clock.now = 100.0 + idx * 0.1
        clock.mono = 20.0 + idx
        module._on_robot_pose(
            PoseStamped(Pose(Vector3(x, y, 0.5), Quaternion.from_yaw(0.0)), frame_id="map", ts=clock.now)
        )
    while threads:
        batch = tuple(threads)
        threads.clear()
        for t in batch:
            t.join(3.0)

    health = module.health()["semantic_planner"]
    assert health["execution_critic"].get("loop_suspected", 0) >= 1
    assert health["route_reviews"] >= 1
    assert dispatched and dispatched[-1] == (0.0, 0.0, "search")
    assert module._scene_memory.get_visited_node(0).rejected_branches == ["loop_suspected"]


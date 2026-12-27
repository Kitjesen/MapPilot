"""Unit tests for room_prior, ScoutNav Look-Act 429 fallback, Orbbec projection, and explore hooks."""

from __future__ import annotations

import json
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from decision.modules.agent_planner import AgentPlannerModule, AgentRun
from decision.modules.llm import LLMResponse
from decision.modules.semantic_planner import SemanticPlannerModule
from decision.semantic_navigation.execution_critic import CriticAlert
from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.search import SearchHistory
from decision.semantic_navigation.verification import TargetVerification, VerificationSample
from decision.semantic_navigation.visual_policy import VisualPolicyOutput
from nav.services.goals import GoalService
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import NavigationGoalState, NavigationGoalStatus, NavigationState
from runtime.msgs.semantic import SceneGraph, SemanticObservation
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat
from tests.decision.test_semantic_target_verification import _Commands


def _cam_matrix(rx: float = 0.0, ry: float = 0.0, rz: float = 0.5, yaw: float = 0.0) -> np.ndarray:
    """Horizontal camera optical transform at world pose ``(rx, ry, rz, yaw)``."""
    c, s = float(np.cos(yaw)), float(np.sin(yaw))
    return np.array(
        [
            [s, 0.0, c, rx],
            [-c, 0.0, s, ry],
            [0.0, -1.0, 0.0, rz],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


@pytest.fixture
def explore_harness(monkeypatch):
    clock = SimpleNamespace(now=200.0, mono=20.0)
    monkeypatch.setattr("decision.modules.semantic_planner.time.time", lambda: clock.now)
    monkeypatch.setattr("decision.modules.semantic_planner.time.monotonic", lambda: clock.mono)
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)

    step_events: list[dict] = []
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
    candidate_pool = [
        {"x": 4.0, "y": 1.0, "z": 0.4, "yaw": 0.2, "route_cost_m": 4.1, "visible_cells": 30, "score": 25.0},
        {"x": 4.0, "y": -1.0, "z": 0.4, "yaw": -0.2, "route_cost_m": 4.1, "visible_cells": 30, "score": 25.0},
    ]

    def query(**kw):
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
            "candidates": [dict(c) for c in candidate_pool],
        }

    commands.query_semantic_views = query
    goals = GoalService(command_module="nav.commands")
    goals.on_system_modules({"nav.commands": commands})
    goals.setup()

    llm_stub = SimpleNamespace(
        client=SimpleNamespace(supports_vision=True),
        _cb_threshold=5,
        _consecutive_failures=0,
        _circuit_open_until=0.0,
    )
    module.setup()
    module.on_system_modules({
        "nav.commands": commands,
        "nav.goals": goals,
        "LLMModule": llm_stub,
    })
    module.nav_command.subscribe(goals.goal_command._deliver)
    goals.goal_status.subscribe(module.goal_status._deliver)
    goals.task_status.subscribe(module.navigation_goal_status._deliver)
    module.navigation_state._deliver(NavigationState(boot_id="live-nav", sequence=1, map_id="", map_content_epoch=0))

    requests, threads = [], []
    module.llm_request.subscribe(requests.append)
    orig_thread = threading.Thread

    def spawn_thread(**kwargs):
        worker = orig_thread(**kwargs)
        threads.append(worker)
        return worker

    class FakeTimer:
        def __init__(self, interval, fn, args=()):
            self.interval, self.fn, self.args = interval, fn, args
            self.daemon = True
            self.cancelled = False

        def start(self):
            return None

        def cancel(self):
            self.cancelled = True

    monkeypatch.setattr(
        "decision.modules.semantic_planner.threading",
        SimpleNamespace(
            Thread=spawn_thread,
            Timer=FakeTimer,
            Event=threading.Event,
            RLock=threading.RLock,
            Lock=threading.Lock,
        ),
    )

    seq = {"obs": 0, "nav": 0}

    def observe(stamp: float, *, x: float = 0.0, y: float = 0.0, yaw: float = 0.0, depth_m: float = 6.0):
        seq["obs"] += 1
        clock.now = stamp
        intr = CameraIntrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480)
        obs = SemanticObservation(
            sequence=seq["obs"],
            source_ts=stamp,
            completed_ts=stamp,
            source_generation=1,
            status="negative",
            map_id="",
            content_epoch=0,
            robot_pose=PoseStamped(Pose(Vector3(x, y, 0.4), Quaternion.from_yaw(yaw)), frame_id="map", ts=stamp),
            image=Image(np.full((480, 640, 3), 64, dtype=np.uint8), format=ImageFormat.BGR, ts=stamp),
            depth=Image(np.full((480, 640), depth_m, dtype=np.float32), format=ImageFormat.DEPTH_F32, ts=stamp),
            camera_info=intr,
            map_from_camera=_cam_matrix(x, y, 0.5, yaw=yaw),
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
        module=module,
        clock=clock,
        commands=commands,
        llm=llm_stub,
        requests=requests,
        step_events=step_events,
        candidate_pool=candidate_pool,
        observe=observe,
        join=join,
        native=native_event,
    )


def test_room_prior_and_memory_produce_nonzero_semantic_values(explore_harness):
    h = explore_harness
    mod = h.module
    room_prior_calls: list[str] = []

    class _FastVisionStub:
        def room_prior(self, instruction: str) -> dict[str, float]:
            room_prior_calls.append(instruction)
            return {"kitchen": 0.24, "office": -0.20}

        def detect(self, bgr, instruction: str):
            return None

    mod._fast_vision = _FastVisionStub()

    # Seed confirmed room landmarks > 6m apart so (4, 5) is kitchen and (4, -5) is office.
    h.candidate_pool[:] = [
        {"x": 4.0, "y": 5.0, "z": 0.4, "yaw": 0.6, "route_cost_m": 6.4, "visible_cells": 30, "score": 25.0},
        {"x": 4.0, "y": -5.0, "z": 0.4, "yaw": -0.6, "route_cost_m": 6.4, "visible_cells": 30, "score": 25.0},
    ]
    mem = mod.world_memory
    for _ in range(2):
        mem.observe_landmark("refrigerator", (4.0, 5.0, 0.8), 0.90)
        mem.observe_landmark("monitor", (4.0, -5.0, 0.8), 0.90)
    mem._prevalence.record_observation("zone:kitchen", "kitchen", ["refrigerator"], ts=190.0, coverage=1.0)

    mod.submit_owned_instruction("find espresso tamper", "rp-1")
    h.observe(200.1, x=0.0, depth_m=6.0)
    h.join()

    assert room_prior_calls == ["find espresso tamper"]
    assert len(h.requests) == 1
    cands = mod._visual_search_pending["projected"]
    assert len(cands) == 2
    assert all(c.semantic_value > 0.0 for c in cands)
    by_y = {round(c.y, 1): c.semantic_value for c in cands}
    assert by_y[5.0] > by_y[-5.0]

    # Seed a PlaceForest zone without landmarks so real OnlineSceneMemory.place_at() dict path is hit.
    mem.reset()
    mem._places.upsert_zone("kitchen", (4.0, 5.0), [], ts=198.0, snapshot_id="snap_p1")
    mem._places.upsert_zone("office", (4.0, -5.0), [], ts=198.0, snapshot_id="snap_p2")
    assert isinstance(mem.place_at(4.0, 5.0), dict)
    orig_frp = mem.frontier_room_prior
    mem.frontier_room_prior = lambda *_a, **_kw: 0.0
    try:
        search = SearchHistory("find espresso tamper", 1, ("live-nav", "", 0), ("map", 0))
        scored_places = mod._score_candidates_with_priors(search, h.candidate_pool, obs=mod._latest_observation)
        by_py = {round(float(r["y"]), 1): float(r["semantic_value"]) for r in scored_places}
        assert by_py[5.0] > by_py[-5.0] > 0.0
    finally:
        mem.frontier_room_prior = orig_frp

    # Completely empty memory must still produce positive non-zero frontier semantic values.
    mem.reset()
    search = SearchHistory("find purple wrench", 1, ("live-nav", "", 0), ("map", 0))
    scored = mod._score_candidates_with_priors(search, h.candidate_pool, obs=mod._latest_observation)
    assert all(float(row["semantic_value"]) > 0.0 for row in scored)


def test_ecrom_metanav_and_place_forest_shift_candidate_ranking(explore_harness):
    h = explore_harness
    mod = h.module
    mod._ensure_frontier_state()
    mem = mod.world_memory

    # Record a cleared search zone near (4, 1) and a positive place match near (4, -1).
    mem._places.upsert_zone("kitchen", (4.0, -1.0), ["espresso", "cup"], ts=195.0, snapshot_id="snap_02")
    mem._prevalence.record_observation("zone_a", "office", [], ts=195.0, coverage=2.0, cleared_labels=["cup"])
    mod._metacognition.add_taboo((4.0, 1.0), ts=198.0, kind="stagnation_taboo", reason="blocked_corner")

    search = SearchHistory("find cup", 1, ("live-nav", "", 0), ("map", 0))
    ranked = mod._score_candidates_with_priors(search, h.candidate_pool, obs=mod._latest_observation)
    assert ranked[0]["y"] == pytest.approx(-1.0)
    assert float(ranked[0]["semantic_value"]) > float(ranked[1]["semantic_value"]) > 0.0


def test_scoutnav_429_and_circuit_breaker_local_fallback(explore_harness):
    h = explore_harness
    mod = h.module

    class _ScoutFastVisionStub:
        def __init__(self) -> None:
            self.detect_calls = 0
            self.verify_calls = 0

        def room_prior(self, instruction: str) -> dict[str, float]:
            return {"kitchen": 0.20, "office": -0.15}

        def detect_and_value(self, bgr, instruction: str):
            self.detect_calls += 1
            if self.detect_calls <= 1:
                return None, (0.90, 0.45, 0.12)
            out = VisualPolicyOutput(
                target_visible=True,
                object_point=(500.0, 500.0),
                affordance_point=None,
                confidence=0.96,
                score=0.28,
                prob=0.96,
                bbox=(280, 200, 360, 280),
                reason="local yolo hit",
            )
            return out, (0.88, 0.92, 0.20)

        def verify_crop(self, bgr, bbox, instruction: str):
            self.verify_calls += 1
            return {
                "verdict": "match",
                "prob": 0.95,
                "margin": 0.08,
                "model": "fast-vision:local-clip",
                "reason": "local match",
            }

    fv_stub = _ScoutFastVisionStub()
    mod._fast_vision = fv_stub

    # Part A: initial cloud VLM returns 429 -> instant local ScoutNav fallback + cooldown.
    mod.submit_owned_instruction("find kettle", "scout-429")
    h.observe(200.1, x=0.0, depth_m=5.0)
    h.join()
    assert len(h.requests) == 1
    req1 = h.requests[-1]

    mod.llm_response._deliver(LLMResponse(
        request_id=req1.request_id,
        model="kimi-vision",
        text="",
        error="HTTP 429 Too Many Requests: rate quota exhausted",
    ))
    h.join()
    assert any(ev["model"] == "scout-local:fast-vision" for ev in h.step_events)
    assert mod._active_goal is not None and mod._active_goal.purpose == "search"
    assert mod.get_explore_diagnostics()["vlm_throttled"] is True

    # While 429 cooldown is active, midroute ticks do not fire cloud LLM requests.
    req_count_before = len(h.requests)
    h.clock.mono = 21.0
    h.observe(201.0, x=0.8, depth_m=2.8)
    h.join()
    assert len(h.requests) == req_count_before

    # Part B: open LLMModule circuit breaker from start -> zero cloud requests, FastVision locks & confirms locally.
    mod._vlm_quota_until = 0.0
    h.llm._circuit_open_until = h.clock.mono + 60.0
    h.llm._consecutive_failures = 5
    mod.submit_owned_instruction("find kettle", "scout-cb")
    h.observe(205.0, x=0.0, depth_m=2.5)
    h.join()
    assert len(h.requests) == req_count_before
    # Second view confirms locally without touching cloud VLM.
    if mod._active_goal is not None and mod._active_goal.purpose == "object":
        h.native(NavigationGoalState.REACHED)
        h.observe(206.0, x=0.6, depth_m=1.9)
        h.join()
        h.observe(206.6, x=0.6, depth_m=1.9)
        h.join()
        owned = mod.owned_instruction_status("scout-cb")
        assert owned["terminal"] is True and owned["success"] is True
        assert fv_stub.verify_calls >= 1
    assert len(h.requests) == req_count_before


def test_orbbec_glass_noise_projection_and_verification_hardening(explore_harness):
    h = explore_harness
    mod = h.module
    mod.submit_owned_instruction("find fire extinguisher", "glass-1")
    h.observe(200.1, x=0.0, depth_m=5.0)
    h.join()

    # Case 1: glass dropout + 8 stray spikes inside large bbox -> rejected, no false wall hit.
    glass_depth = np.zeros((480, 640), dtype=np.float32)
    for dy, dx in ((0, 0), (3, 4), (-2, 5), (10, -8)):
        glass_depth[240 + dy, 320 + dx] = 0.42
        glass_depth[260 + dy, 340 + dx] = 8.90
    intr = CameraIntrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480)
    bad_obs = SemanticObservation(
        sequence=99,
        source_ts=201.0,
        completed_ts=201.0,
        source_generation=1,
        status="negative",
        map_id="",
        content_epoch=0,
        robot_pose=PoseStamped(Pose(Vector3(0.0, 0.0, 0.4), Quaternion.from_yaw(0.0)), frame_id="map", ts=201.0),
        image=Image(np.full((480, 640, 3), 80, dtype=np.uint8), format=ImageFormat.BGR, ts=201.0),
        depth=Image(glass_depth, format=ImageFormat.DEPTH_F32, ts=201.0),
        camera_info=intr,
        map_from_camera=_cam_matrix(0.0, 0.0, 0.5),
        scene_graph=SceneGraph(objects=[], ts=201.0, frame_id="map", map_id="", content_epoch=0),
    )
    out_glass = VisualPolicyOutput(
        target_visible=True,
        object_point=(500.0, 500.0),
        affordance_point=None,
        confidence=0.95,
        score=0.25,
        prob=0.95,
        bbox=(160, 120, 480, 360),
        reason="glass glint",
    )
    assert mod.ingest_fast_vision_hit(bad_obs, out_glass, allow_lock=True) is False

    # Case 2: solid foreground object (2.2m) inside bbox mixed with rear wall (8.0m) + 3 glass glints (0.28m).
    mixed_depth = np.full((480, 640), 8.0, dtype=np.float32)
    mixed_depth[210:270, 290:350] = 2.2
    mixed_depth[205:208, 285:288] = 0.28
    clean = mod._project_bbox_clean(
        (275, 200, 365, 280),
        bad_obs,
        mixed_depth,
        1.0,
        object_id="fg-1",
        label="fire extinguisher",
        min_d=0.25,
        max_d=10.0,
        min_z=0.1,
        max_z=2.6,
    )
    assert clean is not None
    assert abs(clean[0].position[0] - 2.2) < 0.25

    # Case 3: Verification _patch_depth_p25 rejects sparse <3% glass glitches inside large ROI.
    assert mod._patch_depth_p25(glass_depth, 1.0, (100, 100, 540, 380), margin_div=4, min_valid=8, fallback_full=True) is None
    # Foreground cluster mismatch catches rear wall behind missing object.
    ctx = (2.0, mixed_depth, 1.0)
    sample = VerificationSample(
        timestamp=201.0,
        position=(2.0, 0.0, 0.5),
        robot_position=(0.0, 0.0, 0.4),
        bbox=(400, 200, 560, 320),
        bgr=np.zeros((480, 640, 3), dtype=np.uint8),
    )
    assert mod._visual_target_depth_mismatch(ctx, sample) is not None


def test_explore_scripts_defaults_visual_fx_and_cycles_hooks(tmp_path: Path, monkeypatch):
    import sim.scripts.mujoco.rgbd_follow_acceptance as follow_acc
    import sim.scripts.mujoco.rgbd_visual_explore_acceptance as explore_acc
    import sim.scripts.mujoco.rgbd_visual_explore_worker as explore_worker
    from sim.scripts.mujoco.rgbd_depth_noise import DEPTH_NOISE_PROFILES

    assert "orbbec_355" in DEPTH_NOISE_PROFILES
    assert "default=\"orbbec_355\"" in Path(follow_acc.__file__).read_text(encoding="utf-8")
    assert "default=\"orbbec_355\"" in Path(explore_acc.__file__).read_text(encoding="utf-8")
    worker_src = Path(explore_worker.__file__).read_text(encoding="utf-8")
    assert "LINGTU_EXPLORE_DEPTH_NOISE" in worker_src and "orbbec_355" in worker_src
    assert "render_with_glass_mask" in worker_src

    # Verify visual FX does not mutate clean input frame.
    rgb = np.full((64, 64, 3), 120, dtype=np.uint8)
    depth = np.full((64, 64), 3.0, dtype=np.float32)
    fx_bgr = explore_worker._apply_panel_visual_fx(rgb, depth)
    assert fx_bgr.shape == rgb.shape and fx_bgr.dtype == np.uint8
    assert int(rgb[0, 0, 0]) == 120

    # Verify assess() populates explore_timeline and discovered_targets.
    phase_dir = tmp_path / "native" / "motion"
    phase_dir.mkdir(parents=True)
    (phase_dir / "motion.jsonl").write_text(
        json.dumps({"x": 6.0, "y": 21.9, "z": 0.6, "yaw": 0.0, "driving": True, "sim_time_s": 5.0}) + "\n",
        encoding="utf-8",
    )
    (phase_dir / "rgbd-explore-report.json").write_text(
        json.dumps({
            "instruction": "找到橙色集装箱",
            "found_verified": True,
            "vlm_calls": 3,
            "frontiers_extracted_total": 6,
            "target_3d_estimate": [6.5, 22.2, 0.5],
            "steps": [{"step": 1, "sim_time_s": 2.5, "candidate_id": "A", "target_3d": [6.5, 22.2, 0.5], "reason": "ok"}],
        }),
        encoding="utf-8",
    )
    ev = explore_acc.assess(phase_dir, target_preset="orange_container")
    assert ev["ok"] is True
    assert len(ev["explore_timeline"]) == 1
    assert len(ev["discovered_targets"]) == 1

    # Verify Cycles explore pipeline executes export -> render -> compose cleanly.
    calls: list[list[str]] = []
    fake_blender = tmp_path / "blender.exe"
    fake_blender.write_text("", encoding="utf-8")

    def fake_run(cmd, **kw):
        calls.append(list(cmd))
        return subprocess.CompletedProcess(cmd, 0)

    monkeypatch.setattr(explore_acc.subprocess, "run", fake_run)
    res = explore_acc._run_cycles_explore_pipeline(
        tmp_path, samples=16, fps=24, cycles_mode="video", blender_bin=str(fake_blender),
    )
    assert res["ok"] is True
    assert len(calls) == 3
    assert "export_cycles_bundle.py" in calls[0][1] and "--mode" in calls[0] and "explore" in calls[0]
    assert "render_cycles_office.py" in calls[1][3]
    assert "compose_cycles_video.py" in calls[2][1]


def test_agent_planner_429_falls_back_to_local_scout():
    class _FakePlanner:
        def __init__(self) -> None:
            self.submitted: list[tuple[str, str]] = []

        def submit_owned_instruction(self, instruction: str, owner_id: str, **kw):
            self.submitted.append((instruction, owner_id))
            return {
                "owned": True,
                "terminal": True,
                "success": True,
                "state": "TARGET_CONFIRMED",
                "confirmed_target": {"label": "kettle", "position": [2.0, 0.0, 0.5], "robot_position": [1.0, 0.0, 0.4]},
            }

        def owned_instruction_status(self, owner_id: str):
            return {"terminal": True, "success": True}

        def cancel_owned_instruction(self, owner_id: str, reason: str):
            return True

    agent = AgentPlannerModule.__new__(AgentPlannerModule)
    agent._run_lock = threading.RLock()
    agent._closed = False
    agent._run_seq = 1
    planner = _FakePlanner()
    agent._backends = SimpleNamespace(get=lambda name: planner if name == "SemanticPlannerModule" else None)
    agent._llm_client = SimpleNamespace()
    agent.planner_status = SimpleNamespace(publish=lambda _s: None)
    agent._chat = lambda *a, **kw: None
    agent._motion_was_superseded = lambda _r: False

    run = AgentRun(
        run_id="run-429",
        instruction="find kettle",
        requires_execution_evidence=True,
        requires_object_confirmation=True,
        object_query_instruction="find kettle",
    )
    agent._active_run = run

    async def fake_loop(_instr: str, *, run: AgentRun | None = None):
        return SimpleNamespace(completed=False, failure_reason="429 rate limit exceeded", summary="")

    agent._run_agent_loop = fake_loop
    import asyncio
    asyncio.run(agent._execute_run(run))
    assert planner.submitted == [("find kettle", "run-429")]
    assert run.state == "done" and run.object_confirmed is True


def test_negative_sweep_cross_room_drive_and_memory_diagnostics(explore_harness, tmp_path: Path, monkeypatch):
    import sim.scripts.mujoco.rgbd_visual_explore_acceptance as explore_acc

    h = explore_harness
    mod = h.module
    mod._persist_scene_memory = True
    mem = mod.world_memory

    # Seed swept lobby room (0, 0) + doorway toward unvisited corridor/kitchen (6, 4).
    for _ in range(2):
        mem.observe_landmark("sofa", (0.0, 0.0, 0.5), 0.90)
        mem.observe_landmark("doorway", (5.5, 3.8, 1.0), 0.85)
        mem.observe_landmark("refrigerator", (6.5, 4.2, 0.8), 0.90)
    mem.record_pose(0.0, 0.0, 0.4, 0.0, snapshot_id="snap_lobby")

    mod.submit_owned_instruction("find fire extinguisher", "sweep-1")
    h.observe(200.1, x=0.0, y=0.0, depth_m=5.0)
    h.join()

    # Empty room sweep records negative ECROM clearance for the missing target.
    h.clock.mono += 2.0
    obs = mod._latest_observation
    assert mod._record_negative_sweep(obs, ["sofa"], has_depth=True) is True
    zone_id = getattr(mem, "_last_zone_id", "") or mem._zone_key_for_pose(0.0, 0.0, "living_room")
    eff_ts = float(getattr(obs, "source_ts", 0.0) or 0.0) or 201.0
    prev = mem.zone_prevalence(zone_id, "fire extinguisher", now_ts=eff_ts)
    assert prev["clear_weight"] > 0.0

    # Cross-room boost + ECROM suppression ranks unvisited doorway/kitchen above revisited lobby.
    cands = [
        {"x": 0.2, "y": 0.3, "z": 0.4, "yaw": 0.0, "route_cost_m": 2.0, "visible_cells": 25, "score": 25.0},
        {"x": 6.2, "y": 4.0, "z": 0.4, "yaw": 0.5, "route_cost_m": 6.0, "visible_cells": 25, "score": 25.0},
    ]
    ranked = mod._score_candidates_with_priors(mod._search, cands, obs=obs, robot=mod._current_robot_pose)
    assert ranked[0]["x"] == pytest.approx(6.2)
    assert float(ranked[0]["semantic_value"]) > float(ranked[1]["semantic_value"]) > 0.0

    diag = mod.get_explore_diagnostics()
    assert "memory_diagnostics" in diag
    assert diag["memory_diagnostics"]["ecrom_observations"] >= 1

    # Verify Cycles pipeline forwards explicit --r35-rig and acceptance helper finds nav lib/rig cleanly.
    fake_blender = tmp_path / "blender.exe"
    fake_rig = tmp_path / "thunder_r35_rig.blend"
    fake_blender.write_text("", encoding="utf-8")
    fake_rig.write_text("", encoding="utf-8")
    seen_cmds: list[list[str]] = []

    def fake_run(cmd, **kw):
        seen_cmds.append(list(cmd))
        return subprocess.CompletedProcess(cmd, 0)

    monkeypatch.setattr(explore_acc.subprocess, "run", fake_run)
    res = explore_acc._run_cycles_explore_pipeline(
        tmp_path, samples=8, fps=20, cycles_mode="stills",
        blender_bin=str(fake_blender), r35_rig=str(fake_rig),
    )
    assert res["ok"] is True and len(seen_cmds) == 2
    assert "--r35-rig" in seen_cmds[1] and str(fake_rig.resolve()) in seen_cmds[1]
    assert "360.0" in Path(explore_acc.__file__).read_text(encoding="utf-8")


# MetaNav skip_waypoint must mark search.interrupting so cancellation advances instead of SEARCH_CANCELLED.
def test_metanav_skip_resumes(explore_harness, monkeypatch):
    h = explore_harness
    mod = h.module
    statuses: list[str] = []
    mod.planner_status.subscribe(statuses.append)
    h.llm._circuit_open_until = 999.0

    mod.submit_owned_instruction("find traffic cone", "skip-1")
    h.observe(200.1, x=0.0, y=0.0, depth_m=5.0)
    h.join()

    assert len(h.commands.goals) == 1
    first_goal = mod._active_goal
    assert first_goal is not None and first_goal.purpose == "search"
    first_xy = (round(float(first_goal.pose.x), 2), round(float(first_goal.pose.y), 2))

    trigger_skip = {"once": True}

    def fake_meta_step(**_kw):
        if trigger_skip["once"]:
            trigger_skip["once"] = False
            return SimpleNamespace(
                should_intervene=True,
                action="skip_waypoint",
                reason="obstacle_deadlock",
                target_xy=None,
            )
        return SimpleNamespace(should_intervene=False, action="", reason="", target_xy=None)

    monkeypatch.setattr(mod._metacognition, "step", fake_meta_step)
    next_pose = PoseStamped(Pose(Vector3(0.05, 0.0, 0.4), Quaternion.from_yaw(0.0)), frame_id="map", ts=200.5)
    mod._step_execution_critic(next_pose, instruction="find traffic cone")

    assert mod._search is not None and mod._search.interrupting is True
    assert len(mod._search.rejected) == 1
    assert first_goal.cancel_request_id != ""

    h.native(NavigationGoalState.CANCELLED)
    assert "SEARCH_CANCELLED" not in statuses
    assert mod._current_instruction == "find traffic cone"
    assert mod._search.interrupting is False
    assert "SEARCH_WAITING_FOR_OBSERVATION" in statuses

    h.clock.mono += 2.0
    h.observe(201.1, x=0.2, y=0.0, depth_m=5.0)
    h.join()

    assert len(h.commands.goals) == 2
    next_goal = mod._active_goal
    assert next_goal is not None and next_goal.purpose == "search" and not next_goal.terminal
    next_xy = (round(float(next_goal.pose.x), 2), round(float(next_goal.pose.y), 2))
    assert next_xy != first_xy


# Sequential GOAT goal tracking, absent-target FPR evaluation, and 1.5m office standoff default.
def test_goat_absent_and_standoff(tmp_path: Path, monkeypatch):
    import sim.scripts.mujoco.rgbd_visual_explore_acceptance as explore_acc
    import sim.scripts.mujoco.rgbd_visual_explore_worker as explore_worker

    assert "absent" in explore_acc.ALL_TARGET_PRESETS
    assert explore_worker._parse_sequence_arg("find a; find b", "UNUSED_ENV", sep=";") == ["find a", "find b"]

    absent_dir = tmp_path / "absent_ok"
    absent_dir.mkdir()
    (absent_dir / "motion.jsonl").write_text(
        json.dumps({"x": 4.0, "y": 4.5, "driving": True, "sim_time_s": 5.0}) + "\n",
        encoding="utf-8",
    )
    (absent_dir / "rgbd-explore-report.json").write_text(
        json.dumps({"found_verified": False, "accepted_goals": 3, "vlm_calls": 4, "phase": "SEARCH_COVERAGE_EXHAUSTED"}),
        encoding="utf-8",
    )
    res_absent_ok = explore_acc.assess(absent_dir, target_preset="absent", world_preset="office_floor_3000m2")
    assert res_absent_ok["ok"] is True and res_absent_ok["false_positive"] is False

    (absent_dir / "rgbd-explore-report.json").write_text(
        json.dumps({"found_verified": True, "accepted_goals": 2, "vlm_calls": 3, "phase": "COMPLETED"}),
        encoding="utf-8",
    )
    res_absent_fp = explore_acc.assess(absent_dir, target_preset="absent", world_preset="office_floor_3000m2")
    assert res_absent_fp["ok"] is False and res_absent_fp["false_positive"] is True
    assert "absent_target_false_positive" in res_absent_fp["blockers"]

    bp_lo, bp_hi = explore_acc._TARGET_PRESETS["office_backpack"][0][1:]
    tc_lo, tc_hi = explore_acc._TARGET_PRESETS["office_traffic_cone"][0][1:]
    bp_xy = [0.5 * (bp_lo[0] + bp_hi[0]) - 0.8, 0.5 * (bp_lo[1] + bp_hi[1])]
    tc_xy = [0.5 * (tc_lo[0] + tc_hi[0]) - 0.8, 0.5 * (tc_lo[1] + tc_hi[1])]

    state = {"vlm_calls": 6, "steps": [1, 2, 3], "goat_goals": []}
    explore_worker._record_goat_goal_outcome(
        state,
        {"index": 0, "instruction": "find backpack", "target_preset": "office_backpack",
         "start_sim_time_s": 1.0, "start_wall_s": 0.0, "start_path_m": 0.0,
         "start_recollect": 0, "start_vlm_calls": 0, "start_steps": 0},
        found_verified=True, final_xy=tuple(bp_xy), total_path_m=14.2, sim_time_s=45.0,
        end_recollect=0, last_reason="scout_local", target_pos=[*bp_xy, 0.2],
    )
    explore_worker._record_goat_goal_outcome(
        state,
        {"index": 1, "instruction": "find traffic cone", "target_preset": "office_traffic_cone",
         "start_sim_time_s": 46.0, "start_wall_s": 0.0, "start_path_m": 14.2,
         "start_recollect": 0, "start_vlm_calls": 6, "start_steps": 3},
        found_verified=True, final_xy=tuple(tc_xy), total_path_m=19.8, sim_time_s=62.0,
        end_recollect=1, last_reason="memory_recollect_hit", target_pos=[*tc_xy, 0.3],
    )

    goat_dir = tmp_path / "goat"
    goat_dir.mkdir()
    (goat_dir / "motion.jsonl").write_text(
        "\n".join([
            json.dumps({"x": bp_xy[0], "y": bp_xy[1], "driving": True, "sim_time_s": 45.0}),
            json.dumps({"x": tc_xy[0], "y": tc_xy[1], "driving": True, "sim_time_s": 62.0}),
        ]) + "\n",
        encoding="utf-8",
    )
    (goat_dir / "rgbd-explore-report.json").write_text(
        json.dumps({"found_verified": True, "accepted_goals": 4, "vlm_calls": 6, "frontiers_extracted_total": 8,
                    "goat_goals": state["goat_goals"]}),
        encoding="utf-8",
    )
    res_goat = explore_acc.assess(
        goat_dir, target_preset="office_backpack", world_preset="office_floor_3000m2",
        target_presets=("office_backpack", "office_traffic_cone"),
    )
    assert res_goat["ok"] is True and len(res_goat["goat_goals"]) == 2
    assert res_goat["goat_goals"][0]["memory_recall_used"] is False
    assert res_goat["goat_goals"][1]["memory_recall_used"] is True
    assert res_goat["goat_goals"][1]["final_distance_to_target_surface_m"] <= 1.5

    captured: dict[str, object] = {}

    def fake_native_run(ns):
        manifest_file = Path(ns.manifest)
        captured["manifest"] = json.loads(manifest_file.read_text(encoding="utf-8"))
        captured["env_instrs"] = explore_acc.os.environ.get("LINGTU_EXPLORE_INSTRUCTIONS")
        captured["env_presets"] = explore_acc.os.environ.get("LINGTU_EXPLORE_TARGET_PRESETS")
        pdir = Path(ns.out_dir) / "motion"
        pdir.mkdir(parents=True, exist_ok=True)
        (pdir / "motion.jsonl").write_text(
            json.dumps({"x": bp_xy[0], "y": bp_xy[1], "driving": True, "sim_time_s": 5.0}) + "\n",
            encoding="utf-8",
        )
        (pdir / "rgbd-explore-report.json").write_text(
            json.dumps({"found_verified": False, "accepted_goals": 2, "vlm_calls": 2, "phase": "EXHAUSTED"}),
            encoding="utf-8",
        )
        return {"ok": True, "blockers": [], "phases": {"motion": {}}}

    monkeypatch.setattr(explore_acc.native, "run", fake_native_run)
    monkeypatch.setattr(explore_acc, "compile_run_plan", lambda *_a, **_kw: None)
    monkeypatch.setattr(sys, "argv", [
        "prog",
        "--out-dir", str(tmp_path / "cli_out"),
        "--world-preset", "office_floor_3000m2",
        "--no-fast-vision",
        "--instructions", "find backpack; find cone",
        "--target-presets", "absent",
    ])
    assert explore_acc.main() == 0
    assert captured["manifest"]["rgbd_visual_explore_approach_distance"] == pytest.approx(1.5)
    assert json.loads(str(captured["env_instrs"])) == ["find backpack", "find cone"]
    assert json.loads(str(captured["env_presets"])) == ["absent"]


# Active GSMem memory recall CLIP-verifies cached crops to queue approach directly without frontier search.
def test_gsmem_recall_fast_path(explore_harness, monkeypatch):
    h = explore_harness
    mod = h.module
    mod._persist_scene_memory = True
    mem = mod.world_memory

    search_queries: list[str] = []
    orig_query = h.commands.query_semantic_views

    def spy_query(**kw):
        search_queries.append("query")
        return orig_query(**kw)

    h.commands.query_semantic_views = spy_query

    crop = np.full((96, 96, 3), 120, dtype=np.uint8)
    recollect_calls: list[str] = []

    def fake_recollect(instr: str, **_kw):
        recollect_calls.append(instr)
        if "bicycle" in instr:
            return [{
                "site": "zone:cafe_pantry",
                "room": "cafe_pantry",
                "xyz": [9.0, 2.0, 0.3],
                "view_pose": [7.5, 2.0, 0.4, 0.0],
                "bgr_crop": crop,
                "source": "visited_room_snapshot",
                "label": "bicycle",
                "snapshot_id": "snap_9",
                "coverage_ratio": 1.0,
                "score": 0.65,
            }]
        return [{
            "site": "splat:cone_1",  # Intentionally absent from mem._nodes to cover has_site safety.
            "room": "eng_bullpen",
            "xyz": [8.0, 2.5, 0.3],
            "view_pose": [6.6, 2.5, 0.4, 0.0],
            "bgr_crop": crop,
            "source": "local_splat_memory",
            "label": "traffic cone",
            "snapshot_id": "",
            "coverage_ratio": 0.45,
            "score": 0.95,
        }]

    monkeypatch.setattr(mem, "recollect_candidates_for_query", fake_recollect)

    verify_batch_calls: list[str] = []

    class _RecallFV:
        def room_prior(self, _instr: str):
            return {"eng_bullpen": 0.2}

        def detect(self, _bgr, _instr: str):
            return None

        def verify_crops(self, crops_bgr, instr: str, **_kw):
            verify_batch_calls.append(instr)
            assert len(crops_bgr) == 1
            if "bicycle" in instr:
                return [{"index": 0, "verdict": "mismatch", "matched": False, "prob": 0.12, "margin": -0.09, "score": 0.10}]
            return [{"index": 0, "verdict": "match", "matched": True, "prob": 0.94, "margin": 0.09, "score": 0.30}]

    mod._fast_vision = _RecallFV()

    # Negative/absent target: CLIP rejects recalled room crop and falls back to normal search without FP.
    mod.submit_owned_instruction("find red bicycle", "g-abs")
    h.observe(200.1, x=0.0, y=0.0, depth_m=5.0)
    h.join()
    assert verify_batch_calls == ["find red bicycle"]
    assert mod.get_explore_diagnostics()["memory_recollection_hits"] == 0
    assert len(search_queries) >= 1

    # Positive GOAT Goal 2: GSMem match dispatches direct object approach without running frontier search.
    search_queries.clear()
    h.commands.goals.clear()
    mod.submit_owned_instruction("find traffic cone", "g-hit")
    h.observe(202.1, x=0.0, y=0.0, depth_m=5.0)
    h.join()

    assert len(recollect_calls) == 2
    assert verify_batch_calls[-1] == "find traffic cone"
    assert search_queries == []
    assert len(h.commands.goals) == 1
    assert mod._active_goal is not None and mod._active_goal.purpose == "object"
    assert mod._active_goal.target is not None
    assert mod._active_goal.target.position == (8.0, 2.5, 0.3)
    assert round(float(mod._active_goal.pose.x), 2) == pytest.approx(6.6)
    assert mod.get_explore_diagnostics()["memory_recollection_hits"] == 1


# Occluded/sub-box/glass failure triggers up to 1 NBV sidestep before rejecting the candidate.
def test_nbv_verification_escape(explore_harness, monkeypatch):
    h = explore_harness
    mod = h.module
    mod._approach_dist = 1.45
    h.llm._circuit_open_until = 999.0

    # Seed adjacent chair obstacle in front of candidate to force NBV lateral sidestep.
    mem = mod.world_memory
    mem.observe_landmark("chair", (4.25, 0.0, 0.5), 0.90)

    # Simulate arrival at first close-up viewpoint (3.55, 0.0) facing +X.
    mod.submit_owned_instruction("find traffic cone", "nbv-1")
    target = ObjectTarget("recollect-target-1-0", "traffic cone", (5.0, 0.0, 0.4), site="")
    mod._visual_grounded_targets[target.object_id] = target
    mod._current_robot_pose = PoseStamped(Pose(Vector3(3.55, 0.0, 0.4), Quaternion.from_yaw(0.0)), frame_id="map", ts=200.0)
    mod._latest_sg = "{}"
    mod._current_scene_graph = SceneGraph(objects=[], ts=200.0, frame_id="map", map_id="", content_epoch=0)
    mod._queue_observation_goal("find traffic cone", target.object_id)
    h.observe(200.1, x=3.55, y=0.0, depth_m=1.45)
    h.join()
    assert mod._active_goal is not None and mod._active_goal.purpose == "object"
    h.native(NavigationGoalState.REACHED)
    assert mod._verification is not None and mod._verification.state == "waiting"

    verify_mode = {"stage": "subbox_bg"}

    class _NbvFV:
        def detect(self, _bgr, _instr: str):
            return None

        def verify_crop(self, _bgr, _bbox, _instr: str):
            if verify_mode["stage"] == "subbox_bg":
                return {
                    "verdict": "mismatch",
                    "prob": 0.48,
                    "margin": -0.02,
                    "model": "fast-vision:clip-vit-b-32",
                    "reason": "low_margin occlusion",
                }
            return {
                "verdict": "match",
                "prob": 0.95,
                "margin": 0.09,
                "model": "fast-vision:clip-vit-b-32",
                "reason": "clear view",
            }

    mod._fast_vision = _NbvFV()
    h.observe(201.0, x=3.55, y=0.0, depth_m=1.45)
    h.join()

    # Scheduled 1 NBV sidestep off y=0 instead of rejecting on first occluded view.
    assert mod._nbv_retries == 1
    assert mod.get_explore_diagnostics()["nbv_retries"] == 1
    assert mod._verification is not None and mod._verification.state == "repositioning"
    assert mod._active_goal is not None and abs(float(mod._active_goal.pose.y)) > 0.4

    # Arrive at NBV viewpoint facing target; 2 clear views confirm target without extra NBV hops.
    nbv_x = float(mod._active_goal.pose.x)
    nbv_y = float(mod._active_goal.pose.y)
    nbv_yaw = float(mod._active_goal.pose.yaw)
    verify_mode["stage"] = "clear"
    h.native(NavigationGoalState.REACHED)
    h.observe(202.0, x=nbv_x, y=nbv_y, yaw=nbv_yaw, depth_m=1.45)
    h.join()
    h.observe(203.0, x=nbv_x, y=nbv_y, yaw=nbv_yaw, depth_m=1.45)
    h.join()
    assert mod._verification.state == "confirmed"
    assert mod._nbv_retries == 1

    # Verify NBV retry is strictly capped at 1 per candidate (second occlusion rejects cleanly).
    target2 = ObjectTarget("recollect-target-2-0", "traffic cone", (5.0, 0.0, 0.4), site="")
    mod._visual_rejected_positions.clear()
    mod._visual_demoted_targets.clear()
    mod.submit_owned_instruction("find traffic cone", "nbv-cap")
    mod._visual_grounded_targets[target2.object_id] = target2
    mod._current_robot_pose = PoseStamped(Pose(Vector3(3.55, 0.0, 0.4), Quaternion.from_yaw(0.0)), frame_id="map", ts=203.9)
    mod._latest_sg = "{}"
    mod._current_scene_graph = SceneGraph(objects=[], ts=203.9, frame_id="map", map_id="", content_epoch=0)
    mod._queue_observation_goal("find traffic cone", target2.object_id)
    h.observe(204.0, x=3.55, y=0.0, depth_m=1.45)
    h.join()
    h.native(NavigationGoalState.REACHED)
    verify_mode["stage"] = "subbox_bg"
    h.observe(205.0, x=3.55, y=0.0, depth_m=1.45)
    h.join()
    assert mod._nbv_retries == 2
    assert mod._verification.state == "repositioning"
    nbv2_x = float(mod._active_goal.pose.x)
    nbv2_y = float(mod._active_goal.pose.y)
    nbv2_yaw = float(mod._active_goal.pose.yaw)
    h.native(NavigationGoalState.REACHED)
    h.observe(206.0, x=nbv2_x, y=nbv2_y, yaw=nbv2_yaw, depth_m=1.45)
    h.join()
    assert mod._object_verifications[target2.object_id]["state"] == "mismatch"
    assert target2.position in mod._visual_rejected_positions
    assert mod._nbv_retries == 2


# Sequential GOAT goal submission resets search state while preserving persistent WorldMemory.
def test_sequential_goal_memory(explore_harness):
    h = explore_harness
    mod = h.module
    mod._persist_scene_memory = True
    mem = mod.world_memory

    mem.observe_landmark("desk", (3.0, 1.0, 0.75), 0.90)
    mem.observe_landmark("desk", (3.0, 1.0, 0.75), 0.92)
    h.observe(200.0, x=0.0, y=0.0, depth_m=5.0)
    mod.record_view_snapshot(mod._latest_observation)
    nodes_before = len(mem.nodes)
    snaps_before = len(mem.snapshots)

    mod.submit_owned_instruction("find backpack", "seq-1")
    mod._ensure_frontier_state()
    mod._nbv_retried_targets.add("fake-cand")
    mod.submit_owned_instruction("find traffic cone", "seq-2")

    assert mod._search is None
    assert mod._object_candidates == {}
    assert mod._nbv_retried_targets == set()
    assert len(mem.nodes) == nodes_before and nodes_before >= 1
    assert len(mem.snapshots) == snaps_before and snaps_before >= 1
    diag = mod.get_explore_diagnostics()
    assert "memory_recollection_hits" in diag and "nbv_retries" in diag


# Through-glass coarse/high-dropout matches never trigger COMPLETED before or after 1 NBV retry.
def test_glass_dropout_blocks_completion(explore_harness):
    h = explore_harness
    mod = h.module
    mod._approach_dist = 1.5
    h.llm._circuit_open_until = 999.0

    class _GlassFV:
        def detect(self, _bgr, _instr: str):
            return None

        def verify_crop(self, _bgr, _bbox, _instr: str):
            return {
                "verdict": "match",
                "prob": 0.99,
                "margin": 0.12,
                "bbox_area_frac": 0.84,
                "coarse_match": True,
                "model": "fast-vision:clip-vit-b-32",
                "reason": "clip match(sub)",
            }

    mod._fast_vision = _GlassFV()
    mod.submit_owned_instruction("find the orange traffic cone", "glass-1")
    target = ObjectTarget("glass-cand-1", "traffic cone", (5.0, 0.0, 0.4), site="")
    mod._visual_grounded_targets[target.object_id] = target
    h.observe(200.0, x=3.55, y=0.0, depth_m=1.45)
    mod._queue_observation_goal("find the orange traffic cone", target.object_id)
    h.join()
    assert mod._active_goal is not None and mod._active_goal.purpose == "object"
    h.native(NavigationGoalState.REACHED)

    glass_mask = np.ones((480, 640), dtype=np.uint8)
    h.clock.now = 201.0
    mod.set_observation_glass_mask(99, glass_mask)
    obs1 = SemanticObservation(
        sequence=99,
        source_ts=201.0,
        completed_ts=201.0,
        source_generation=1,
        status="negative",
        map_id="",
        content_epoch=0,
        robot_pose=PoseStamped(Pose(Vector3(3.55, 0.0, 0.4), Quaternion.from_yaw(0.0)), frame_id="map", ts=201.0),
        image=Image(np.full((480, 640, 3), 64, dtype=np.uint8), format=ImageFormat.BGR, ts=201.0),
        depth=Image(np.full((480, 640), np.nan, dtype=np.float32), format=ImageFormat.DEPTH_F32, ts=201.0),
        camera_info=CameraIntrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480),
        map_from_camera=_cam_matrix(3.55, 0.0, 0.5, yaw=0.0),
        scene_graph=SceneGraph(objects=[], ts=201.0, frame_id="map", map_id="", content_epoch=0),
    )
    mod.observation._deliver(obs1)
    h.join()

    # Shot 1 schedules 1 NBV sidestep instead of completing through glass.
    assert mod._nbv_retries == 1
    assert mod._verification is not None and mod._verification.state == "repositioning"

    nbv_pose = mod._active_goal.pose
    h.native(NavigationGoalState.REACHED)
    h.clock.now = 202.0
    mod.set_observation_glass_mask(100, glass_mask)
    obs2 = SemanticObservation(
        sequence=100,
        source_ts=202.0,
        completed_ts=202.0,
        source_generation=1,
        status="negative",
        map_id="",
        content_epoch=0,
        robot_pose=PoseStamped(Pose(Vector3(float(nbv_pose.x), float(nbv_pose.y), 0.4), Quaternion.from_yaw(float(nbv_pose.yaw))), frame_id="map", ts=202.0),
        image=Image(np.full((480, 640, 3), 64, dtype=np.uint8), format=ImageFormat.BGR, ts=202.0),
        depth=Image(np.full((480, 640), np.nan, dtype=np.float32), format=ImageFormat.DEPTH_F32, ts=202.0),
        camera_info=CameraIntrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480),
        map_from_camera=_cam_matrix(float(nbv_pose.x), float(nbv_pose.y), 0.5, yaw=float(nbv_pose.yaw)),
        scene_graph=SceneGraph(objects=[], ts=202.0, frame_id="map", map_id="", content_epoch=0),
    )
    mod.observation._deliver(obs2)
    h.join()

    # Shot 2 also sees glass -> classified uncertain/glass_dropout, never COMPLETED.
    ver_rec = mod._object_verifications[target.object_id]
    assert ver_rec["state"] == "uncertain"
    assert "glass_dropout" in ver_rec["reason"]
    assert mod._nbv_retries == 1


# Single-goal completion_robot_xy prevents post-completion drift and acceptance forwards --per-goal-timeout-s.
def test_drift_guard_and_goat_timeout(tmp_path: Path, monkeypatch):
    from sim.scripts.mujoco import rgbd_visual_explore_acceptance as explore_acc
    from sim.scripts.mujoco import rgbd_visual_explore_worker as explore_worker

    ext_lo, ext_hi = explore_acc._TARGET_PRESETS["office_fire_extinguisher"][0][1:]
    ext_xy = [0.5 * (ext_lo[0] + ext_hi[0]), 0.5 * (ext_lo[1] + ext_hi[1])]
    drift_dir = tmp_path / "ext_drift"
    drift_dir.mkdir()
    (drift_dir / "motion.jsonl").write_text(
        "\n".join([
            json.dumps({"x": ext_xy[0] + 1.5, "y": ext_xy[1], "driving": True, "sim_time_s": 15.8}),
            json.dumps({"x": ext_xy[0] + 2.3, "y": ext_xy[1], "driving": True, "sim_time_s": 179.0}),
        ]) + "\n",
        encoding="utf-8",
    )
    (drift_dir / "rgbd-explore-report.json").write_text(
        json.dumps({
            "found_verified": True,
            "accepted_goals": 1,
            "vlm_calls": 4,
            "frontiers_extracted_total": 4,
            "completion_robot_xy": [round(ext_xy[0] + 1.5, 3), round(ext_xy[1], 3)],
            "completion_sim_time_s": 15.8,
        }),
        encoding="utf-8",
    )
    res_drift = explore_acc.assess(drift_dir, target_preset="office_fire_extinguisher", world_preset="office_floor_3000m2")
    assert res_drift["final_distance_to_target_surface_m"] <= 1.5

    # GOAT outcome honors timeout phase override and post-reset fast_vision_calls delta.
    state: dict[str, object] = {"vlm_calls": 10, "steps": [1, 2], "phase": "SEARCH_QUERYING_VIEWS", "goat_goals": []}
    meta = {
        "index": 1,
        "instruction": "find cone",
        "target_preset": "office_traffic_cone",
        "start_sim_time_s": 120.0,
        "goal_sim_budget_s": 120.0,
        "goal_timeout_triggered": True,
        "start_wall_s": time.monotonic() - 10.0,
        "start_path_m": 20.0,
        "start_recollect": 0,
        "start_fv_calls": 0,
        "start_vlm_calls": 8,
        "start_steps": 1,
    }
    entry = explore_worker._record_goat_goal_outcome(
        state,
        meta,
        found_verified=False,
        final_xy=(10.0, 20.0),
        total_path_m=32.5,
        sim_time_s=240.0,
        end_recollect=0,
        last_reason="scout_local",
        target_pos=None,
        end_fv_calls=47,
        phase_override="GOAL_TIMEOUT",
    )
    assert entry is not None and entry["phase"] == "GOAL_TIMEOUT" and entry["fast_vision_calls"] == 47
    assert entry["goal_timeout_triggered"] is True

    captured: dict[str, object] = {}

    def fake_native_run(ns):
        captured["per_goal"] = explore_acc.os.environ.get("LINGTU_EXPLORE_PER_GOAL_TIMEOUT_S")
        captured["dur"] = explore_acc.os.environ.get("LINGTU_EXPLORE_DURATION_S")
        pdir = Path(ns.out_dir) / "motion"
        pdir.mkdir(parents=True, exist_ok=True)
        (pdir / "motion.jsonl").write_text(json.dumps({"x": ext_xy[0], "y": ext_xy[1], "driving": True, "sim_time_s": 5.0}) + "\n", encoding="utf-8")
        (pdir / "rgbd-explore-report.json").write_text(json.dumps({"found_verified": False, "accepted_goals": 1, "vlm_calls": 2, "phase": "EXHAUSTED"}), encoding="utf-8")
        return {"ok": True, "blockers": [], "phases": {"motion": {}}}

    monkeypatch.setattr(explore_acc.native, "run", fake_native_run)
    monkeypatch.setattr(explore_acc, "compile_run_plan", lambda *_a, **_kw: None)
    monkeypatch.setattr(sys, "argv", [
        "prog",
        "--out-dir", str(tmp_path / "goat_cli"),
        "--world-preset", "office_floor_3000m2",
        "--no-fast-vision",
        "--instructions", "find cone; find backpack",
        "--target-presets", "absent",
        "--duration-s", "260",
        "--per-goal-timeout-s", "130",
    ])
    assert explore_acc.main() == 0
    assert captured["per_goal"] == "130.0" and captured["dur"] == "260.0"


# RouteReview backtrack previews reachability and async/sync search goal rejections keep search alive.
def test_nonfatal_search_rejection_and_backtrack(explore_harness, monkeypatch):
    from decision.semantic_navigation.route_review import RouteReviewVerdict

    h = explore_harness
    mod = h.module
    mod._visual_search = True
    mod.submit_owned_instruction("find backpack", "rej-search")
    h.observe(200.0, x=0.0, y=0.0, depth_m=5.0)
    h.join()

    # Infeasible backtrack node falls back to expand_search instead of dispatching rejected goal.
    mod.world_memory.record_pose(1.0, 0.0, 0.4, 0.0)
    node_id = mod.world_memory.current_node_id
    monkeypatch.setattr(h.commands, "preview_plan", lambda x, *_a: {"feasible": x > 2.0, "start_valid": True, "frame_id": "map", "path": [{"x": x, "y": 0.0}] if x > 2.0 else []})
    verdict = RouteReviewVerdict(
        decision="backtrack", evidence="loop",
        snapshot_ids=(), return_node_id=node_id, next_check="backtrack", prediction_errors=("loop",),
    )
    mod._dispatch_route_review(verdict, from_nav_failure=False)
    h.join()
    assert mod._current_instruction == "find backpack"

    # Simulated async NAVIGATION_REJECTED on a search goal recovers cleanly on next frame.
    task = mod._active_goal
    assert task is not None and task.purpose == "search"
    mod.goal_status._deliver({
        "action": "goto",
        "task_id": task.task_id,
        "request_id": task.request_id,
        "accepted": False,
        "reason": "segment_target_not_traversable",
    })
    assert task.state == "rejected"
    h.observe(201.0, x=0.2, y=0.0, depth_m=5.0)
    h.join()
    assert mod._current_instruction == "find backpack"
    assert not mod.owned_instruction_status("rej-search")["terminal"]


# Close-range furniture recovery verifies in-place without demotion inflation, and expanded GSMem sends recall_mode=True.
def test_close_range_recovery_and_expanded_recall(explore_harness, monkeypatch):
    h = explore_harness
    mod = h.module
    mod._approach_dist = 1.5
    h.llm._circuit_open_until = 999.0

    # Expanded recollection sends max_views=8, room_priors, and recall_mode=True, preferring tight detections.
    mem = mod.world_memory
    crop = np.full((96, 96, 3), 120, dtype=np.uint8)
    seen_recollect: list[dict] = []
    seen_verify: list[dict] = []

    def fake_recollect(instr: str, **kw):
        seen_recollect.append({"instr": instr, **kw})
        return [
            {"site": "s0", "room": "lounge", "xyz": [9.0, 0.0, 0.4], "view_pose": [7.5, 0.0, 0.4, 0.0], "bgr_crop": crop, "source": "local_splat_memory", "score": 0.9},
            {"site": "s1", "room": "office", "xyz": [12.0, 0.0, 0.4], "view_pose": [10.5, 0.0, 0.4, 0.0], "bgr_crop": crop, "source": "visited_room_snapshot", "score": 0.7},
        ]

    monkeypatch.setattr(mem, "recollect_candidates_for_query", fake_recollect)

    class _ExpandedFV:
        def room_prior(self, _instr: str):
            return {"office": 0.25}

        def detect(self, _bgr, _instr: str):
            return None

        def verify_crops(self, crops_bgr, instr: str, **kw):
            seen_verify.append({"count": len(crops_bgr), **kw})
            return [
                {"index": 0, "verdict": "match", "matched": True, "prob": 0.95, "margin": 0.08, "score": 0.30, "coarse_match": True},
                {"index": 1, "verdict": "match", "matched": True, "prob": 0.91, "margin": 0.07, "score": 0.25, "coarse_match": False},
            ]

        def verify_crop(self, _bgr, _bbox, _instr: str):
            return {"verdict": "match", "prob": 0.96, "margin": 0.09, "model": "fast-vision:local-clip", "reason": "tight match", "coarse_match": False}

    mod._fast_vision = _ExpandedFV()
    mod.submit_owned_instruction("find backpack", "exp-1")
    h.observe(200.0, x=0.0, y=0.0, depth_m=5.0)
    h.join()

    assert seen_recollect and seen_recollect[0]["max_views"] == 8 and seen_recollect[0]["room_priors"] == {"office": 0.25}
    assert seen_verify and seen_verify[0]["recall_mode"] is True
    assert mod._active_goal is not None and mod._active_goal.target is not None
    assert mod._active_goal.target.position == (12.0, 0.0, 0.4)

    # Close-range recovery_retries_exhausted inside 2.2m verifies in place without incrementing demoted_targets.
    monkeypatch.setattr(mem, "recollect_candidates_for_query", lambda *_a, **_kw: [])
    mod.submit_owned_instruction("find backpack", "close-2")
    target = ObjectTarget("close-bp", "backpack", (1.2, 0.0, 0.4), site="")
    mod._visual_grounded_targets[target.object_id] = target
    h.observe(201.0, x=0.0, y=0.0, yaw=0.0, depth_m=1.2)
    h.join()
    assert mod._active_goal is not None and mod._active_goal.purpose == "object"
    assert mod._active_goal.target is not None and mod._active_goal.target.object_id == target.object_id
    mod.navigation_goal_status._deliver(NavigationGoalStatus(
        task_id=mod._active_goal.task_id,
        request_id=mod._active_goal.request_id,
        state=int(NavigationGoalState.FAILED),
        reason="recovery_retries_exhausted",
        boot_id="live-nav",
        sequence=99,
        frame_id="map",
        ts=201.1,
    ))
    h.observe(202.0, x=0.0, y=0.0, yaw=0.0, depth_m=1.2)
    h.join()
    h.observe(203.0, x=0.0, y=0.0, yaw=0.0, depth_m=1.2)
    h.join()
    assert mod._object_verifications[target.object_id]["state"] == "confirmed"
    assert len(mod._visual_demoted_targets) == 0


# Slow ParentSensorDiagnostics disk I/O must not block AsyncFifoPublisher or main loop.
def test_async_diag_nonblocking_flush(tmp_path: Path, monkeypatch):
    import io
    import threading

    from sim.scripts.mujoco import native_dds_sensors as bridge

    diag_path = tmp_path / "parent_diag.json"
    diag = bridge.ParentSensorDiagnostics(diag_path, period_s=0.05)

    entered_io = threading.Event()
    release_io = threading.Event()
    reasons_written: list[str] = []
    orig_write = bridge._write_atomic_json_object

    def gated_write(path: Path, payload: dict):
        reasons_written.append(str(payload.get("reason") or ""))
        if payload.get("reason") == "periodic":
            entered_io.set()
            assert release_io.wait(timeout=3.0)
        return orig_write(path, payload)

    monkeypatch.setattr(bridge, "_write_atomic_json_object", gated_write)
    diag._next_publish_monotonic_ns = 0
    assert diag.maybe_publish_async() is True
    assert entered_io.wait(timeout=1.5)

    # While periodic disk write is stalled, publisher still drains batches without blocking on _lock.
    pub = bridge.AsyncFifoPublisher(io.BytesIO(), parent_diagnostics=diag, oldest_s=0.5)
    batch = bridge.AsyncPublisherBatch()
    bridge._write_record(
        None,
        bridge._RECORD_IMU,
        100,
        1,
        b"imu-pkt",
        1,
        async_batch=batch,
        diagnostic_record_type="imu",
    )
    pub.enqueue(batch)
    pub.request_stop("done")
    assert pub.join(timeout_s=1.0) is True
    pub.raise_if_failed()
    assert pub.stats()["written_batch_sequence"] == 1
    assert pub.stats()["current_batches"] == 0

    release_io.set()
    assert diag.force_publish("final") is True
    assert reasons_written[-1] == "final"
    saved = json.loads(diag_path.read_text(encoding="utf-8"))
    assert saved["reason"] == "final"
    assert saved["record_types"]["imu"]["pipe_write_success"] == 1
    assert saved["flush"]["success"] == 1


# FastVision queries tolerate None values_lcr, count non-backoff calls, and coalesce midroute scouts.
def test_fast_vision_lcr_none_and_calls(explore_harness, monkeypatch):
    import threading
    from types import SimpleNamespace

    from decision.semantic_navigation.search import SearchHistory

    h = explore_harness
    mod = h.module
    h.llm._circuit_open_until = 999.0

    gate_enter = threading.Event()
    gate_release = threading.Event()
    gate_release.set()
    calls = {"n": 0, "max_concurrent": 0, "active": 0}
    lock = threading.Lock()

    class _NoneLcrFV:
        def room_prior(self, _instr: str):
            return {"office": 0.4}

        def detect_and_value(self, _bgr, _instr: str):
            with lock:
                calls["n"] += 1
                calls["active"] += 1
                calls["max_concurrent"] = max(calls["max_concurrent"], calls["active"])
                cur_n = calls["n"]
            gate_enter.set()
            gate_release.wait(timeout=2.0)
            with lock:
                calls["active"] -= 1
            if cur_n == 1:
                out = SimpleNamespace(target_visible=False, landmarks=(), object_point=None, bbox=None, prob=0.1)
                return out, None
            out = SimpleNamespace(target_visible=False, landmarks=(), object_point=None, bbox=None, prob=0.2)
            return out, (0.2, 0.8, 0.4)

    mod._fast_vision = _NoneLcrFV()
    mod.submit_owned_instruction("find cone", "fv-lcr")
    h.observe(200.0, x=0.0, y=0.0, depth_m=5.0)
    h.join()
    obs = mod._latest_observation
    search = mod._search or SearchHistory(
        instruction="find cone",
        instruction_epoch=mod._symbolic_llm_instruction_epoch,
        navigation_context=mod._navigation_context or ("sim", "", 0),
        observation_boundary=mod._observation_boundary or (1, "", 0),
    )
    mod._search = search
    bgr = np.zeros((48, 64, 3), dtype=np.uint8)
    with mod._fast_vision_lock:
        mod._fast_vision_calls = 0
        mod._total_fast_vision_calls = 0
    calls.update({"n": 0, "max_concurrent": 0, "active": 0})

    # None lcr must not crash or drop count; values_lcr remains updated on valid tuple.
    out1, lcr1 = mod._query_fast_vision(bgr, "find cone", search=search)
    assert out1 is not None and lcr1 is None
    assert mod._fast_vision_calls == 1 and mod._total_fast_vision_calls == 1

    out2, lcr2 = mod._query_fast_vision(bgr, "find cone", search=search)
    assert out2 is not None and lcr2 == (0.2, 0.8, 0.4)
    assert mod._fast_vision_calls == 2 and mod._total_fast_vision_calls == 2

    # Concurrent midroute scout triggers coalesce behind _local_scout_pending instead of piling up.
    gate_enter.clear()
    gate_release.clear()
    robot = PoseStamped(Pose(Vector3(0.0, 0.0, 0.4), Quaternion.from_yaw(0.0)), frame_id="map", ts=200.0)
    mod._active_goal = SimpleNamespace(purpose="search", terminal=False, task_id="t-scout", pose=robot)
    search.pending = False
    mod._visual_search_last_check_s = 0.0
    mod._local_scout._last_think_s = 0.0
    with mod._fast_vision_lock:
        mod._local_scout_pending = True
    t1 = threading.Thread(
        target=mod._run_local_scout_fallback,
        args=(search, SimpleNamespace(), obs, robot, [], [], False),
        kwargs={"midroute": True, "prefetch": False, "trigger_reason": "vlm_throttled:init", "clear_pending": True},
        daemon=True,
    )
    t1.start()
    assert gate_enter.wait(timeout=1.5)
    assert mod._local_scout_pending is True
    mod._maybe_trigger_midroute_visual_check()
    gate_release.set()
    t1.join(timeout=2.0)
    assert mod._local_scout_pending is False
    assert calls["max_concurrent"] == 1


# Offline 429 verification retries transient None responses and promotes close Orbbec solid matches.
def test_offline_close_verify_and_retry(explore_harness):
    h = explore_harness
    mod = h.module
    mod._approach_dist = 1.5
    h.llm._circuit_open_until = 999.0

    responses = iter([
        None,
        {"verdict": "match", "prob": 0.94, "margin": 0.09, "bbox_area_frac": 0.72, "coarse_match": False, "model": "fast-vision:clip-vit-b-32", "reason": "close match"},
        {"verdict": "match", "prob": 0.95, "margin": 0.10, "bbox_area_frac": 0.70, "coarse_match": False, "model": "fast-vision:clip-vit-b-32", "reason": "close match"},
    ])

    class _RetryFV:
        def detect(self, _bgr, _instr: str):
            return None

        def verify_crop(self, _bgr, _bbox, _instr: str):
            return next(responses)

    mod._fast_vision = _RetryFV()
    mod.submit_owned_instruction("find the backpack", "off-verify")
    target = ObjectTarget("bp-close", "backpack", (1.2, 0.0, 0.4), site="")
    mod._visual_grounded_targets[target.object_id] = target
    h.observe(200.0, x=0.0, y=0.0, depth_m=1.2)
    mod._queue_observation_goal("find the backpack", target.object_id)
    h.join()
    h.native(NavigationGoalState.REACHED)

    # Simulate 20% Orbbec hole noise (<=0.24 valid close threshold, not glass) across frames.
    def _obs_orbbec(seq: int, ts: float):
        depth = np.full((480, 640), 1.2, dtype=np.float32)
        depth[::5, :] = np.nan
        h.clock.now = ts
        return SemanticObservation(
            sequence=seq,
            source_ts=ts,
            completed_ts=ts,
            source_generation=1,
            status="negative",
            map_id="",
            content_epoch=0,
            robot_pose=PoseStamped(Pose(Vector3(0.0, 0.0, 0.4), Quaternion.from_yaw(0.0)), frame_id="map", ts=ts),
            image=Image(np.full((480, 640, 3), 80, dtype=np.uint8), format=ImageFormat.BGR, ts=ts),
            depth=Image(depth, format=ImageFormat.DEPTH_F32, ts=ts),
            camera_info=CameraIntrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480),
            map_from_camera=_cam_matrix(0.0, 0.0, 0.5, yaw=0.0),
            scene_graph=SceneGraph(objects=[], ts=ts, frame_id="map", map_id="", content_epoch=0),
        )

    for seq, ts in ((201, 201.0), (202, 202.0), (203, 203.0)):
        mod.observation._deliver(_obs_orbbec(seq, ts))
        h.join()

    assert mod._object_verifications[target.object_id]["state"] == "confirmed"
    assert mod._fast_vision_calls == 3
    assert mod.owned_instruction_status("off-verify")["state"] == "COMPLETED"


# Worker done marker writes atomically and preserves FastVision/Scout stats after CANCELLED reset.
def test_worker_done_marker_and_peak_fv(tmp_path: Path):
    from sim.scripts.mujoco import rgbd_visual_explore_worker as explore_worker

    state: dict[str, object] = {"found_verified": True, "phase": "COMPLETED", "last_active_vs": None}
    explore_worker._write_done_marker(tmp_path, state)
    done_payload = json.loads((tmp_path / "rgbd-explore.done").read_text(encoding="utf-8"))
    assert done_payload["done"] is True and done_payload["found_verified"] is True
    assert not (tmp_path / "rgbd-explore.stop").exists()

    class _WipedPlanner:
        _fast_vision_calls = 0
        _total_fast_vision_calls = 19

        def get_explore_diagnostics(self):
            return {"scout": {"steps": 0, "local_fallbacks": 0}, "memory_diagnostics": {"place_nodes": 3}}

    planner = _WipedPlanner()
    assert explore_worker._read_fv_calls(planner) == 19
    state["last_active_scout"] = {"steps": 14, "local_fallbacks": 6}
    state["last_active_vs"] = {"steps": 14, "fast_vision_calls": 15, "last_reason": "scout_local"}
    ed, md = explore_worker._snapshot_explore_diagnostics(planner, state)
    assert ed["scout"]["steps"] == 14 and md["place_nodes"] == 3
    merged = explore_worker._merge_visual_search_snapshot(
        state, {"steps": 0, "fast_vision_calls": 0, "last_reason": ""}, explore_worker._read_fv_calls(planner),
    )
    assert merged is not None and merged["steps"] == 14 and merged["fast_vision_calls"] == 19


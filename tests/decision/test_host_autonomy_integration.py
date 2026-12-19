"""End-to-end Host wiring and perception-to-memory integration tests."""

from __future__ import annotations

import asyncio
import json
import math
import threading
import time
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock

import cv2
import numpy as np
import pytest

from decision.frontiers.scorer import FREE_CELL, UNKNOWN_CELL, Frontier, FrontierScorer
from decision.modules.agent_planner import AgentPlannerModule
from decision.modules.semantic_planner import SemanticPlannerModule
from decision.semantic_navigation.agentic_harness import LocalNavigationScout
from decision.semantic_navigation.execution import GoalExecution
from decision.semantic_navigation.guide_controller import GuideAnchor, GuideState, GuideWaypoint
from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.scene_memory import FrameObject
from decision.semantic_navigation.search import SearchHistory
from decision.tasks.agent import AgentLoop
from decision.tasks.world_tools import ToolVisualOutput
from gateway.routes.mode import _reset_modules_for_map_clear
from lingtu.mode_controller import RuntimeModeController
from memory.modules.temporal import TemporalMemoryModule
from perception import module as perception_module
from perception.frames import FrameSynchronizer
from perception.module import PerceptionModule
from perception.pipeline import PerceptionSettings
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import NavigationGoalState, NavigationGoalStatus, NavigationLifecycle, NavigationState
from runtime.msgs.semantic import Detection3D, Region, SceneGraph, SemanticObservation
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat
from tests.lingtu.test_mode_controller import _FakeMapActivator, _FakeNavCommands


async def _wait_cmd(
    cmds: list[dict[str, object]],
    task: asyncio.Task[Any],
    timeout: float = 2.0,
) -> None:
    async def _poll() -> None:
        while not cmds:
            if task.done():
                raise AssertionError(f"task ended before nav command: {task.result()}")
            await asyncio.sleep(0.02)

    await asyncio.wait_for(_poll(), timeout=timeout)


def _tilted_cam_pose(rx: float = 0.0, ry: float = 0.0, rz: float = 0.45) -> np.ndarray:
    """Build 20-deg pitched-down optical camera->map matrix distinct from default heuristic."""
    pitch = math.radians(20.0)
    cp, sp = math.cos(pitch), math.sin(pitch)
    # Optical +X right (-Y body), +Y down (pitched forward+down), +Z forward (pitched down).
    right = np.array([0.0, -1.0, 0.0], dtype=np.float64)
    down = np.array([-sp, 0.0, -cp], dtype=np.float64)
    fwd = np.array([cp, 0.0, -sp], dtype=np.float64)
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = np.stack([right, down, fwd], axis=1)
    mat[:3, 3] = [rx + 0.42, ry, rz + 0.11]
    return mat


def _u16_obs(
    ts: float,
    seq: int,
    *,
    rx: float = 0.0,
    ry: float = 0.0,
    session_id: str = "host-int",
    map_id: str = "office",
    epoch: int = 1,
    detections: tuple[Detection3D, ...] = (),
    regions: list[Region] | None = None,
    box: tuple[int, int, int, int] = (140, 100, 180, 140),
    bgr_override: np.ndarray | None = None,
    source_gen: int = 1,
    status: str | None = None,
) -> SemanticObservation:
    rng = np.random.default_rng(17)
    if bgr_override is not None:
        bgr = bgr_override.copy()
    else:
        bgr = rng.integers(30, 100, size=(240, 320, 3), dtype=np.uint8)
        x0, y0, x1, y1 = box
        bgr[y0:y1, x0:x1] = (25, 45, 220)
        cv2.rectangle(bgr, (20, 20), (300, 220), (120, 150, 90), 2)

    depth_u16 = np.full((240, 320), 4500, dtype=np.uint16)
    x0, y0, x1, y1 = box
    depth_u16[y0:y1, x0:x1] = 2000

    intrinsics = CameraIntrinsics(
        fx=260.0,
        fy=260.0,
        cx=160.0,
        cy=120.0,
        width=320,
        height=240,
        depth_scale=0.001,
        dist_k1=0.04,
        dist_k2=-0.01,
    )
    pose = PoseStamped(Pose(Vector3(rx, ry, 0.0), Quaternion.from_yaw(0.0)), frame_id="map", ts=ts)
    sg = SceneGraph(
        objects=list(detections),
        regions=list(regions or ()),
        ts=ts,
        frame_id="map",
        map_id=map_id,
        content_epoch=epoch,
    )
    return SemanticObservation(
        product_session_id=session_id,
        sequence=seq,
        source_ts=ts,
        completed_ts=ts,
        source_generation=source_gen,
        map_id=map_id,
        content_epoch=epoch,
        status=status or ("positive" if detections else "negative"),
        reason="ok",
        image=Image(bgr, format=ImageFormat.BGR, ts=ts),
        depth=Image(depth_u16, format=ImageFormat.DEPTH_U16, ts=ts),
        depth_scale_m=0.001,
        camera_info=intrinsics,
        robot_pose=pose,
        map_from_camera=_tilted_cam_pose(rx, ry, 0.45),
        detections=detections,
        scene_graph=sg,
    )


class _StubPerceptionPipe:
    def __init__(self) -> None:
        self.reset_count = 0

    def setup(self) -> None:
        return None

    def reset_spatial_context(self) -> None:
        self.reset_count += 1

    def close(self) -> None:
        return None

    def health(self) -> dict[str, object]:
        return {"detector_ready": True}


# u16 depth + calibrated K/D/T populate cropped LocalSplatMemory without double-count and power WorldTools.
def test_u16_splat_world_tools(tmp_path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    temporal = TemporalMemoryModule(save_dir=str(tmp_path))
    temporal.setup()
    temporal.start()
    planner = SemanticPlannerModule(
        product_session_id="host-int",
        visual_search=True,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"TemporalMemoryModule": temporal})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=True, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "TemporalMemoryModule": temporal})
    agent.setup()

    try:
        nav = NavigationState(boot_id="boot-1", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)

        ts = time.time()
        box = [140, 100, 180, 140]
        cam_pose = _tilted_cam_pose(0.0, 0.0, 0.45)
        cup_world = (cam_pose[:3, :3] @ np.array([0.0, 0.0, 2.0])) + cam_pose[:3, 3]
        det = Detection3D(
            id="cup-1",
            label="cup",
            confidence=0.92,
            position=Vector3(float(cup_world[0]), float(cup_world[1]), float(cup_world[2])),
            bbox_2d=box,
            ts=ts,
        )
        reg = Region(name="office", object_ids=["cup-1"], center=Vector3(0.0, 0.0, 0.0))
        obs = _u16_obs(ts, 1, detections=(det,), regions=[reg], box=tuple(box))
        planner.observation._deliver(obs)
        agent.observation._deliver(obs)

        mem = planner.world_memory
        assert len(mem.snapshots) == 1
        snap = mem.snapshots[0]
        cup_region = next(r for r in snap.regions if r.target.label == "cup")
        assert cup_region.site
        surfels = mem._splats._sites.get(cup_region.site)
        assert surfels is not None and len(surfels.xyz) > 0
        # Cropped ingestion keeps all surfels near the 2.0m cup box, excluding 4.5m background corners.
        dists_from_cam = np.linalg.norm(surfels.xyz - cam_pose[:3, 3], axis=1)
        assert float(np.max(dists_from_cam)) < 2.35

        # Merging verification on the same (ts, sequence) must not double-count places or prevalence.
        place_before = mem._places.place_at(0.0, 0.0)
        assert place_before is not None and place_before.visits == 1
        prev_before = mem.zone_prevalence(place_before.place_id, "cup", now_ts=obs.source_ts)["observed_weight"]
        mem.record_snapshot(
            obs.image.to_bgr().data,
            obs.robot_pose.x,
            obs.robot_pose.y,
            obs.robot_pose.z,
            0.0,
            ts=obs.source_ts,
            sequence=obs.sequence,
            verification={"task_id": "t-ver", "target": "cup"},
        )
        assert mem._places.place_at(0.0, 0.0).visits == 1
        assert mem.zone_prevalence(place_before.place_id, "cup", now_ts=obs.source_ts)["observed_weight"] == prev_before
        assert mem.snapshots[0].verification == {"task_id": "t-ver", "target": "cup"}

        # AgentPlannerModule normalized DEPTH_U16 once into float32 meters + calibrated camera geometry.
        assert agent._observation_depth is not None
        assert agent._observation_depth.dtype == np.float32
        assert float(agent._observation_depth[120, 160]) == pytest.approx(2.0, abs=1e-4)
        assert agent._camera_distortion is not None
        assert np.allclose(agent._observation_map_from_camera, cam_pose)

        run = agent._new_run("inspect cup")
        handlers = agent._world_tools.handlers(run, navigate_fn=Mock(return_value="ok"))
        depth_res = json.loads(asyncio.run(handlers["query_pixel_depth"](160.0, 120.0)))
        assert depth_res["ok"] is True
        assert depth_res["depth_m"] == pytest.approx(2.0, abs=0.05)
        assert np.allclose(depth_res["world_xyz"], cup_world, atol=0.12)

        # Repeated _agent_context() calls advance Scout ts monotonically even when _observation_ts is static.
        ts1 = agent._agent_context()["ts"]
        ts2 = agent._agent_context()["ts"]
        assert ts2 > ts1

        # Trailing legacy robot_pose with same ts after observation delivery does not double-step escort.
        step_mock = Mock(return_value={"alerts": ()})
        agent._guide.state = GuideState(
            trip_id="dedup-1",
            destination="desk",
            mode="escort",
            narration=False,
            stage="guiding",
            anchor=GuideAnchor(kind="place", label="desk", target_xyz=(1.0, 1.0, 0.0), arrival_yaw=0.0),
            waypoints=[GuideWaypoint(x=1.0, y=1.0, z=0.0, yaw=0.0, label="desk")],
        )
        monkeypatch.setattr(agent._guide, "step_escort", step_mock)
        agent.robot_pose._deliver(obs.robot_pose)
        assert step_mock.call_count == 0

        recol = handlers["recollect_memory_view"](cup_region.site)
        assert isinstance(recol, ToolVisualOutput) and len(recol.images) == 1
        fresh = json.loads(handlers["query_place_freshness"](place_or_room=place_before.place_id, query_concept="cup"))
        assert fresh["ok"] is True and fresh["visits"] == 1
    finally:
        agent.stop()
        planner.stop()
        temporal.stop()


# Shared MetacognitiveMonitor propagates nav failures to FrontierScorer/Agent and PlaceForest freshness respects taboo/TSP.
def test_shared_meta_frontier_rank(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    planner = SemanticPlannerModule(
        product_session_id="host-meta",
        visual_search=True,
        scene_graph_max_age_s=0.0,
        persist_scene_memory=False,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=True, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    try:
        nav = NavigationState(boot_id="boot-meta", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        assert agent._metacognition is planner.world_memory.metacognition
        assert agent._guide.metacognition is planner.world_memory.metacognition

        now = time.time()
        planner.world_memory._places.upsert_zone("office", (5.0, 3.0), ("desk",), ts=now - 10.0)
        planner.world_memory._places.upsert_zone("office", (5.0, -3.0), ("desk",), ts=now - 7200.0)

        # Simulate a failed native goal leg on SemanticPlannerModule at (1.0, 0.0).
        fail_pose = PoseStamped(Pose(Vector3(1.0, 0.0, 0.0)), frame_id="map", ts=now)
        task = GoalExecution(
            task_id="sem-fail-1",
            request_id="req-fail-1",
            instruction_epoch=planner._symbolic_llm_instruction_epoch,
            instruction="find cup",
            purpose="object",
            pose=fail_pose,
        )
        planner._navigation_goals[task.task_id] = task
        planner._active_goal = task
        planner.navigation_goal_status._deliver(
            NavigationGoalStatus(
                ts=now,
                frame_id="map",
                boot_id="boot-meta",
                sequence=2,
                task_id="sem-fail-1",
                request_id="req-fail-1",
                state=int(NavigationGoalState.FAILED),
                reason="motion_blocked",
            )
        )

        run = agent._new_run("find cup")
        block_text = agent._world_tools.world_state_block(run)["block"]
        assert "[TABOO_ZONES]" in block_text
        assert "(1.0,0.0)" in block_text

        scorer = FrontierScorer(tsp_reorder=True)
        grid = np.full((120, 120), FREE_CELL, dtype=np.int8)
        grid[:, 100:] = UNKNOWN_CELL
        scorer.update_costmap(grid, resolution=0.2, origin_x=-2.0, origin_y=-12.0)
        sym_dist = math.hypot(5.0, 3.0)
        scorer._frontiers = [
            Frontier(frontier_id=1, cells=[(60, 15)], center=np.array([60.0, 15.0]), center_world=np.array([1.0, 0.0]), size=25, distance=1.0),
            Frontier(frontier_id=2, cells=[(75, 35)], center=np.array([75.0, 35.0]), center_world=np.array([5.0, 3.0]), size=25, distance=sym_dist),
            Frontier(frontier_id=3, cells=[(45, 35)], center=np.array([45.0, 35.0]), center_world=np.array([5.0, -3.0]), size=25, distance=sym_dist),
        ]
        ranked = scorer.score_frontiers(
            "find cup",
            np.array([0.0, 0.0, 0.0]),
            scene_memory=planner.world_memory,
            now_ts=now,
        )
        assert ranked[-1].frontier_id == 1
        assert "taboo_zone" in ranked[-1].memory_reason
        idx_stale = next(i for i, f in enumerate(ranked) if f.frontier_id == 3)
        idx_fresh = next(i for i, f in enumerate(ranked) if f.frontier_id == 2)
        assert idx_stale < idx_fresh
        assert "stale_zone_revisit" in ranked[idx_stale].memory_reason
    finally:
        agent.stop()
        planner.stop()


# ScoutNav skips cruise, wakes on urgent_sig & tight min_clearance<0.45, and SQLite restart detects object_missing.
def test_scout_wake_and_restart_missing(tmp_path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)

    k = np.array([[260.0, 0.0, 160.0], [0.0, 260.0, 120.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    corridor = np.full((240, 320), 4.0, dtype=np.float32)
    corridor[:, :85] = 0.65
    corridor[:, 235:] = 0.65
    wall_close = np.full((240, 320), 0.35, dtype=np.float32)

    ticks = [
        {"robot_x": 0.0, "robot_y": 0.0, "robot_yaw": 0.0, "visible_objects": "none", "nav_status": "EXECUTING",
         "memory_context": "none", "camera_available": False, "depth_image": corridor, "camera_intrinsics": k,
         "cam_to_world": _tilted_cam_pose(0.0, 0.0, 0.45), "ts": 10.0},
        {"robot_x": 0.5, "robot_y": 0.0, "robot_yaw": 0.0, "visible_objects": "none", "nav_status": "EXECUTING",
         "memory_context": "none", "camera_available": False, "depth_image": corridor, "camera_intrinsics": k,
         "cam_to_world": _tilted_cam_pose(0.5, 0.0, 0.45), "ts": 10.4},
        {"robot_x": 1.0, "robot_y": 0.0, "robot_yaw": 0.0, "visible_objects": "none", "nav_status": "EXECUTING",
         "memory_context": "none", "camera_available": False, "depth_image": corridor, "camera_intrinsics": k,
         "cam_to_world": _tilted_cam_pose(1.0, 0.0, 0.45), "ts": 10.8},
        {"robot_x": 1.5, "robot_y": 0.0, "robot_yaw": 0.0, "visible_objects": "cup", "nav_status": "EXECUTING",
         "memory_context": "none", "camera_available": False, "depth_image": corridor, "camera_intrinsics": k,
         "cam_to_world": _tilted_cam_pose(1.5, 0.0, 0.45), "ts": 11.2},
        {"robot_x": 2.0, "robot_y": 0.0, "robot_yaw": 0.0, "visible_objects": "cup", "nav_status": "EXECUTING",
         "memory_context": "none", "camera_available": False, "depth_image": wall_close, "camera_intrinsics": k,
         "cam_to_world": _tilted_cam_pose(2.0, 0.0, 0.45), "ts": 12.2},
    ]
    it = iter(ticks)
    prompts: list[list[dict]] = []

    class _ScoutStubLLM:
        async def chat_with_tools(self, messages, tools=None):
            del tools
            prompts.append(list(messages))
            if len(prompts) < 3:
                return {"content": "continue"}
            return {"tool_calls": [{"id": "d1", "type": "function", "function": {"name": "done", "arguments": '{"summary":"stopped","success":true}'}}]}

    loop = AgentLoop(
        llm_client=_ScoutStubLLM(),
        tool_registry={},
        tool_list=[],
        context_fn=lambda: next(it, ticks[-1]),
        max_steps=5,
        timeout=10.0,
        scout=LocalNavigationScout(min_think_interval_s=0.5, max_think_interval_s=30.0, caution_clearance_m=1.0),
        scout_poll_s=0.0,
    )
    st = asyncio.run(loop.run("navigate"))
    assert st.completed is True
    assert st.scout_skipped >= 2
    assert "urgent_world_delta" in st.scout_triggers
    assert "tight_clearance" in st.scout_triggers
    assert any("Updated state:" in str(m.get("content", "")) for m in prompts[1])

    # Part B: SQLite persistence warms SurpriseEventGate baselines to detect object_missing without false scene_transition.
    rng = np.random.default_rng(99)
    room_bgr = rng.integers(40, 180, size=(240, 320, 3), dtype=np.uint8)
    t_base = time.time() - 60.0

    t1 = TemporalMemoryModule(save_dir=str(tmp_path))
    t1.setup()
    t1.start()
    p1 = SemanticPlannerModule(
        product_session_id="s1",
        visual_search=True,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    p1.on_system_modules({"TemporalMemoryModule": t1})
    p1.setup()
    p1.navigation_state._deliver(NavigationState(boot_id="b1", map_id="map-a", map_content_epoch=1, sequence=1))
    dets1 = tuple(
        Detection3D(id=f"d-{idx}", label=lbl, confidence=0.95, position=Vector3(2.0, 0.2 * idx, 0.8), bbox_2d=[100, 100, 150, 150], ts=t_base)
        for idx, lbl in enumerate(("desk", "cup", "chair"))
    )
    for step in range(2):
        p1.observation._deliver(
            _u16_obs(
                t_base + step * 2.0,
                step + 1,
                rx=2.0,
                ry=0.0,
                session_id="s1",
                map_id="map-a",
                detections=dets1,
                bgr_override=room_bgr,
            )
        )
    p1.stop()
    t1.stop()

    t2 = TemporalMemoryModule(save_dir=str(tmp_path))
    t2.setup()
    t2.start()
    p2 = SemanticPlannerModule(
        product_session_id="s2",
        visual_search=True,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    p2.on_system_modules({"TemporalMemoryModule": t2})
    p2.setup()
    try:
        p2.navigation_state._deliver(NavigationState(boot_id="b2", map_id="map-a", map_content_epoch=1, sequence=1))
        # Unchanged revisit after restart must not emit a false scene_transition.
        p2.observation._deliver(
            _u16_obs(
                t_base + 20.0,
                1,
                rx=2.0,
                ry=0.0,
                session_id="s2",
                map_id="map-a",
                detections=dets1,
                bgr_override=room_bgr,
            )
        )
        kinds_same = [ev.kind for ev in p2.world_memory._surprise._events]
        assert "scene_transition" not in kinds_same

        # Revisit with cup & chair missing fires object_missing.
        desk_only = (Detection3D(id="d-0", label="desk", confidence=0.95, position=Vector3(2.0, 0.0, 0.8), bbox_2d=[100, 100, 150, 150], ts=t_base + 30.0),)
        p2.observation._deliver(
            _u16_obs(
                t_base + 30.0,
                2,
                rx=2.0,
                ry=0.0,
                session_id="s2",
                map_id="map-a",
                detections=desk_only,
                bgr_override=room_bgr,
            )
        )
        kinds_missing = [ev.kind for ev in p2.world_memory._surprise._events]
        assert "object_missing" in kinds_missing
    finally:
        p2.stop()
        t2.stop()


# Mapless RuntimeModeController clear resets PerceptionModule, SemanticPlannerModule, and AgentPlannerModule.
def test_mapless_clear_resets_modules(tmp_path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    pipe = _StubPerceptionPipe()
    monkeypatch.setattr(perception_module, "PerceptionPipeline", lambda _settings, _det: pipe)

    percep = PerceptionModule(
        settings=PerceptionSettings(),
        detector=SimpleNamespace(name="fake"),
        camera_to_body=np.eye(4),
        skip_frames=1,
        max_rgbd_skew_s=0.05,
        max_odom_age_s=0.1,
        max_map_odom_age_s=0.5,
    )
    percep.setup()
    percep.push = None
    assert isinstance(percep._synchronizer, FrameSynchronizer)
    rev_before = percep._synchronizer.context_revision()

    planner = SemanticPlannerModule(
        product_session_id="clear-int",
        visual_search=True,
        allow_live_mapless=True,
        scene_graph_max_age_s=0.0,
        persist_scene_memory=True,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=True, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    try:
        nav = NavigationState(boot_id="live-nav", map_id="", map_content_epoch=0, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)

        ts = time.time()
        obs = _u16_obs(ts, 1, session_id="clear-int", map_id="", epoch=0)
        planner.observation._deliver(obs)
        agent.observation._deliver(obs)
        planner._current_instruction = "find cup"
        planner.metacognition.record_failure((1.0, 1.0), ts=ts, reason="blocked")
        agent._guide.state = GuideState(
            trip_id="trip-1",
            destination="desk",
            mode="escort",
            narration=False,
            stage="guiding",
            anchor=GuideAnchor(kind="place", label="desk", target_xyz=(1.0, 1.0, 0.0), arrival_yaw=0.0),
            waypoints=[GuideWaypoint(x=1.0, y=1.0, z=0.0, yaw=0.0, label="desk")],
        )
        assert len(planner.world_memory.snapshots) == 1
        assert agent._observation_depth is not None

        gw = SimpleNamespace(
            _all_modules={
                "PerceptionModule": percep,
                "SemanticPlannerModule": planner,
                "AgentPlannerModule": agent,
            },
            _state_lock=threading.RLock(),
            _exploring=False,
            push_event=lambda _ev: None,
        )
        nav_status = tmp_path / "nav_status.json"

        def write_stop(_reason: str, req_id: str) -> bool:
            nav_status.write_text(
                json.dumps({
                    "stamp_s": time.time(),
                    "boot_id": "live-nav",
                    "motion_stop_evidence": {"request_id": req_id, "state": "CONFIRMED"},
                }),
                encoding="utf-8",
            )
            return True

        ctrl = RuntimeModeController(
            nav_commands=_FakeNavCommands(stop_status=write_stop),
            map_activator=_FakeMapActivator(),
            on_map_cleared=lambda reason: _reset_modules_for_map_clear(gw, reason),
            environment={"LINGTU_NAV_STATUS_FILE": str(nav_status), "LINGTU_RECORDING_BIN": ""},
        )
        ctrl.switch_mode("explore", allow_mapless=True)
        ctrl.switch_mode("nav", allow_mapless=True)

        assert percep._synchronizer.context_revision() > rev_before
        assert pipe.reset_count >= 1
        assert planner.world_memory.snapshots == []
        assert planner._current_instruction == ""
        assert planner.metacognition.active_taboo_zones() == []
        assert agent._observation_depth is None
        assert agent._guide.state is None
        assert agent._metacognition.active_taboo_zones() == []
    finally:
        agent.stop()
        planner.stop()
        percep.stop()


# Expired RGB-D frames (>0.75s) clear agent_context, step_scout, and WorldTools planner fallback.
def test_expired_rgbd_rejected(tmp_path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    mono = [100.0]
    monkeypatch.setattr("decision.modules.agent_planner.time.monotonic", lambda: mono[0])
    monkeypatch.setattr("decision.modules.semantic_planner.time.monotonic", lambda: mono[0])
    monkeypatch.setattr("decision.tasks.world_tools.time.monotonic", lambda: mono[0])

    planner = SemanticPlannerModule(
        product_session_id="exp-rgbd",
        visual_search=True,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=True, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    try:
        nav = NavigationState(boot_id="b-exp", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)

        ts = time.time()
        obs = _u16_obs(ts, 1, session_id="exp-rgbd", map_id="office", epoch=1)
        planner.observation._deliver(obs)
        agent.observation._deliver(obs)

        ctx_fresh = agent._agent_context()
        assert ctx_fresh["camera_available"] is True
        assert ctx_fresh["depth_image"] is not None
        assert ctx_fresh["camera_intrinsics"] is not None
        assert ctx_fresh["cam_to_world"] is not None
        run = agent._new_run("check pixel depth")
        handlers = agent._world_tools.handlers(run, navigate_fn=Mock(return_value="ok"))
        assert json.loads(asyncio.run(handlers["query_pixel_depth"](160.0, 120.0)))["ok"] is True

        # Past _OBSERVATION_MAX_AGE_S (0.75s), stale RGB-D is withheld across all consumers.
        mono[0] = 100.9
        ctx_stale = agent._agent_context()
        assert ctx_stale["camera_available"] is False
        assert ctx_stale["depth_image"] is None
        assert ctx_stale["camera_intrinsics"] is None
        assert ctx_stale["cam_to_world"] is None
        assert agent.step_scout() is None
        assert json.loads(asyncio.run(handlers["query_pixel_depth"](160.0, 120.0)))["ok"] is False

        # Manual update_rgbd_observation refreshes _observation_rx_mono until it ages out again.
        agent.update_rgbd_observation(
            depth=np.full((240, 320), 2.0, dtype=np.float32),
            K=obs.camera_info.K_matrix,
            cam_to_world=obs.map_from_camera,
            ts=ts + 1.0,
        )
        assert agent._agent_context()["depth_image"] is not None
        assert json.loads(asyncio.run(handlers["query_pixel_depth"](160.0, 120.0)))["ok"] is True
        mono[0] = 101.8
        assert agent._agent_context()["depth_image"] is None
    finally:
        agent.stop()
        planner.stop()


# Initial NavigationState for map-b clears pre-bound observations from map-a.
def test_map_a_obs_cleared_on_map_b(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    planner = SemanticPlannerModule(
        product_session_id="map-swap",
        visual_search=True,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=True, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    try:
        ts = time.time()
        det_a = Detection3D(id="cup-a", label="cup", confidence=0.9, position=Vector3(2.0, 0.0, 0.4), bbox_2d=[140, 100, 180, 140], ts=ts)
        obs_a = _u16_obs(ts, 1, session_id="map-swap", map_id="map-a", epoch=1, detections=(det_a,))
        planner.observation._deliver(obs_a)
        agent.observation._deliver(obs_a)
        assert agent._observation_depth is not None
        assert agent._observation_boundary == (1, "map-a", 1)
        assert agent._agent_context()["visible_objects"] == "cup"

        nav_b = NavigationState(boot_id="boot-b", map_id="map-b", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav_b)
        agent.navigation_state._deliver(nav_b)

        assert agent._navigation_context == ("boot-b", "map-b", 1)
        assert agent._observation_depth is None
        assert agent._observation_image is None
        assert agent._current_scene_graph is None
        assert agent._observation_rx_mono == 0.0
        assert agent._depth_rx_mono == 0.0
        assert agent._observation_boundary is None
        assert list(agent._robot_pos) == [0.0, 0.0, 0.0]
        assert agent._agent_context()["visible_objects"] == "none"

        det_b = Detection3D(id="sofa-b", label="sofa", confidence=0.9, position=Vector3(3.0, 0.0, 0.5), bbox_2d=[140, 100, 180, 140], ts=ts - 5.0)
        obs_b = _u16_obs(ts - 5.0, 1, session_id="map-swap", map_id="map-b", epoch=1, detections=(det_b,))
        agent.observation._deliver(obs_b)
        assert agent._observation_depth is not None
        assert agent._observation_boundary == (1, "map-b", 1)
        assert agent._agent_context()["visible_objects"] == "sofa"
    finally:
        agent.stop()
        planner.stop()


# Unowned or non-executed nav rejections do not poison MetacognitiveMonitor taboo rules.
def test_unowned_nav_skips_taboo(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    planner = SemanticPlannerModule(
        product_session_id="unowned",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    try:
        run = agent._new_run("go to table")
        res = json.loads(asyncio.run(agent._tool_navigate_to(2.0, 1.0, z=0.0, run=run)))
        assert res["state"] == "NAVIGATION_UNAVAILABLE"
        assert res["owned"] is False
        assert agent._metacognition._rules == []

        stub_planner = SimpleNamespace(
            submit_owned_pose=lambda *a, **kw: {"owned": False, "terminal": True, "success": False, "state": "INVALID_MAP_GOAL"},
            instruction_revision=lambda: 1,
            owned_instruction_status=lambda _rid: {"owned": True, "terminal": True, "success": False, "state": "FAILED"},
            cancel_owned_instruction=lambda *a, **kw: False,
        )
        agent.on_system_modules({"SemanticPlannerModule": stub_planner})
        res_invalid = json.loads(asyncio.run(agent._tool_navigate_to(2.0, 1.0, z=0.0, run=agent._new_run("go to table"))))
        assert res_invalid["state"] == "INVALID_MAP_GOAL"
        assert agent._metacognition._rules == []

        for non_spatial in ("CANCELLED", "REJECTED", "UNCONFIRMED", "CANCEL_REJECTED", "STOP_UNCONFIRMED"):
            stub_planner.submit_owned_pose = lambda *a, _st=non_spatial, **kw: {
                "owned": True,
                "terminal": True,
                "success": False,
                "state": _st,
            }
            asyncio.run(agent._tool_navigate_to(2.0, 1.0, z=0.0, run=agent._new_run("go to table")))
            assert agent._metacognition._rules == []

        stub_planner.submit_owned_pose = lambda *a, **kw: {"owned": True, "terminal": True, "success": False, "state": "FAILED", "reason": "blocked"}
        asyncio.run(agent._tool_navigate_to(2.0, 1.0, z=0.0, run=agent._new_run("go to table")))
        asyncio.run(agent._tool_navigate_to(2.0, 1.0, z=0.0, run=agent._new_run("go to table")))
        assert len(agent._metacognition.active_taboo_zones()) == 1
    finally:
        agent.stop()
        planner.stop()


# Shared taboo rules survive guide start and stop-policy blockage cancels semantic-goal fallback.
def test_taboo_kept_and_stop_cancels(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    planner = SemanticPlannerModule(
        product_session_id="guide-stop",
        visual_search=True,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.goals": SimpleNamespace()})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=False, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    seq = {"n": 1}
    cmds: list[dict[str, object]] = []

    def _on_cmd(raw: str) -> None:
        cmd = json.loads(raw)
        cmds.append(cmd)
        action = str(cmd.get("action") or "")
        seq["n"] += 1
        state = NavigationGoalState.CANCELLED if action == "cancel" else NavigationGoalState.PATH_ACTIVE
        planner.navigation_goal_status._deliver(
            NavigationGoalStatus(
                ts=time.time(),
                frame_id="map",
                boot_id="boot-g",
                sequence=seq["n"],
                task_id=str(cmd.get("task_id") or ""),
                request_id=str(cmd.get("request_id") or ""),
                state=state,
                reason=str(cmd.get("reason") or ""),
            )
        )

    planner.nav_command.subscribe(_on_cmd)

    try:
        nav = NavigationState(boot_id="boot-g", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()

        planner.metacognition.record_failure((5.0, 5.0), ts=now, reason="blocked")
        planner.metacognition.record_failure((5.0, 5.0), ts=now + 0.1, reason="blocked")
        assert len(agent._metacognition.active_taboo_zones(now_ts=now + 0.2)) == 1

        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent._guide.start_guide("office", planner.world_memory, (0.0, 0.0, 0.0, 0.0), ts=now + 0.3)
        assert len(agent._metacognition.active_taboo_zones(now_ts=now + 0.3)) == 1
        agent._guide.start_tour(["office", "kitchen"], planner.world_memory, (0.0, 0.0, 0.0, 0.0), ts=now + 0.4)
        assert len(planner.world_memory.metacognition.active_taboo_zones(now_ts=now + 0.4)) == 1

        agent._guide.state = None
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now + 1.0))
        run = agent._new_run("guide to office")

        async def _run_and_stall() -> dict:
            task = asyncio.create_task(agent._tool_guide_to("office", run=run))
            await _wait_cmd(cmds, task)
            # Stationary progress stalls with stop policy (default on start_guide) cancel semantic fallback.
            for dt in (1.5, 16.0, 32.0):
                agent.robot_pose._deliver(
                    PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now + dt)
                )
                await asyncio.sleep(0.02)
            return json.loads(await asyncio.wait_for(task, timeout=3.0))

        out = asyncio.run(_run_and_stall())
        assert any(c.get("action") == "cancel" for c in cmds)
        assert run.motion_success is False
        assert out["execution"]["success"] is False
        assert out["execution"]["state"] == "CANCELLED"
        assert out["guide"]["stage"] == "failed"
        assert any(entry.get("action") == "cancel_task" and entry.get("accepted") is True for entry in out["guide"]["control_log"])
    finally:
        agent.stop()
        planner.stop()


# Tour whose stops are all skipped under SUCCEEDED reports FAILED and run.motion_success=False.
def test_all_skipped_guide_fails(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": True, "task_id": "wp-skip-1"},
        waypoints_status=lambda *a, **kw: {
            "mission": {"state": "SUCCEEDED", "completed_waypoints": 0, "skipped_waypoints": 2},
            "completed_waypoints": 0,
            "skipped_waypoints": 2,
        },
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )

    planner = SemanticPlannerModule(
        product_session_id="all-skip",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    try:
        nav = NavigationState(boot_id="boot-skip", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (3.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (6.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour office and kitchen")
        out = json.loads(
            asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], failure_policy="skip", run=run))
        )
        assert run.motion_success is False
        assert out["execution"]["success"] is False
        assert out["execution"]["state"] == "FAILED"
        assert out["execution"]["reason"] == "all_stops_blocked"
        assert out["guide"]["stage"] == "failed"
    finally:
        agent.stop()
        planner.stop()


# Replacing a guide-owning run retires the old guide and prevents cross-run cancellation.
def test_guide_owner_blocks_stale_run(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    cancel_calls: list[tuple[str, str]] = []
    stub_planner = SimpleNamespace(
        instruction_revision=lambda: 1,
        cancel_owned_instruction=lambda rid, reason="": cancel_calls.append((rid, reason)) or True,
        owned_instruction_status=lambda _rid: {"owned": True, "terminal": True, "success": False, "state": "CANCELLED", "stop_confirmed": True},
    )
    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": stub_planner})
    agent.setup()

    try:
        run1 = agent._new_run("guide office")
        run1.motion_attempted = True
        run1.motion_submitted = True
        agent._guide.state = GuideState(
            trip_id="t-old",
            destination="office",
            mode="escort",
            narration=False,
            stage="escorting",
            anchor=GuideAnchor(kind="place", label="office", target_xyz=(3.0, 0.0, 0.0), arrival_yaw=0.0),
            waypoints=[GuideWaypoint(x=3.0, y=0.0, z=0.0, yaw=0.0, label="office")],
        )
        agent._guide_owner_run_id = run1.run_id

        # Starting run2 retires run1's active guide cleanly.
        run2 = agent._new_run("find sofa")
        assert agent._guide_owner_run_id == ""
        assert agent._guide.state.stage == "cancelled"
        assert cancel_calls == [(run1.run_id, "agent_instruction_replaced")]
        cancel_calls.clear()

        # Even if a stale guide lingers with old owner id, _guide_control and _apply_robot_pose cannot touch run2.
        run2.motion_submitted = True
        run2.planner = stub_planner
        agent._guide.state = GuideState(
            trip_id="t-stale",
            destination="office",
            mode="escort",
            narration=False,
            stage="escorting",
            anchor=GuideAnchor(kind="place", label="office", target_xyz=(3.0, 0.0, 0.0), arrival_yaw=0.0),
            waypoints=[GuideWaypoint(x=3.0, y=0.0, z=0.0, yaw=0.0, label="office")],
        )
        agent._guide_owner_run_id = run1.run_id
        ctrl = agent._guide_control("cancel", "", "route_blocked")
        assert ctrl is not None and ctrl["accepted"] is False and ctrl["reason"] == "stale_guide_owner"
        assert cancel_calls == []

        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=time.time()))
        assert agent._guide_owner_run_id == ""
        assert agent._guide.state.stage == "cancelled"
        assert cancel_calls == []
    finally:
        agent.stop()


# Camera restart (source_generation change or status invalidation) resets timestamp monotonicity.
def test_obs_source_generation_reset(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=True, persist_conversations=False)
    agent.setup()

    try:
        agent.navigation_state._deliver(NavigationState(boot_id="b-gen", map_id="office", map_content_epoch=1, sequence=1))
        det1 = Detection3D(id="c1", label="chair", confidence=0.9, position=Vector3(2.0, 0.0, 0.5), bbox_2d=[100, 100, 140, 140], ts=500.0)
        obs1 = _u16_obs(500.0, 1, session_id="gen", map_id="office", epoch=1, detections=(det1,))
        agent.observation._deliver(obs1)
        assert agent._observation_boundary == (1, "office", 1)
        assert agent._agent_context()["visible_objects"] == "chair"

        # Restarted camera keeps same (map_id, epoch) with source_generation=2 and rolled-back ts=10.0.
        det2 = Detection3D(id="c2", label="cup", confidence=0.9, position=Vector3(1.5, 0.0, 0.5), bbox_2d=[100, 100, 140, 140], ts=10.0)
        obs2 = _u16_obs(10.0, 2, session_id="gen", map_id="office", epoch=1, detections=(det2,), source_gen=2)
        agent.observation._deliver(obs2)
        assert agent._observation_boundary == (2, "office", 1)
        assert agent._agent_context()["visible_objects"] == "cup"

        # Explicit invalidation clears cache; same-generation rollback stays blocked while boundary change allows ts=5.0.
        obs_unavail = _u16_obs(11.0, 3, session_id="gen", map_id="office", epoch=1, source_gen=2, status="unavailable")
        agent.observation._deliver(obs_unavail)
        assert agent._latest_observation_source_ts == 0.0

        det_old = Detection3D(id="c_old", label="stool", confidence=0.9, position=Vector3(2.0, 0.0, 0.5), bbox_2d=[100, 100, 140, 140], ts=5.0)
        obs_old = _u16_obs(5.0, 4, session_id="gen", map_id="office", epoch=1, detections=(det_old,), source_gen=2)
        agent.observation._deliver(obs_old)
        assert agent._agent_context()["visible_objects"] == "none"

        det3 = Detection3D(id="c3", label="desk", confidence=0.9, position=Vector3(2.5, 0.0, 0.6), bbox_2d=[100, 100, 140, 140], ts=5.0)
        obs3 = _u16_obs(5.0, 5, session_id="gen", map_id="office", epoch=1, detections=(det3,), source_gen=3)
        agent.observation._deliver(obs3)
        assert agent._agent_context()["visible_objects"] == "desk"
    finally:
        agent.stop()


# Image-only update_rgbd_observation must never re-freshen expired depth or extrinsics.
def test_rgb_only_keeps_depth_expired(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    mono = [100.0]
    monkeypatch.setattr("decision.modules.agent_planner.time.monotonic", lambda: mono[0])

    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=True, persist_conversations=False)
    agent.setup()

    try:
        agent.navigation_state._deliver(NavigationState(boot_id="b-rgb", map_id="office", map_content_epoch=1, sequence=1))
        obs = _u16_obs(time.time(), 1, session_id="rgb-only", map_id="office", epoch=1)
        agent.observation._deliver(obs)
        assert agent._agent_context()["depth_image"] is not None
        assert agent._agent_context()["cam_to_world"] is not None

        # Depth ages past 0.75s; RGB-only update must purge stale depth/extrinsics instead of extending them.
        mono[0] = 100.9
        agent.update_rgbd_observation(bgr=np.zeros((240, 320, 3), dtype=np.uint8), ts=time.time())
        ctx = agent._agent_context()
        assert agent._observation_rx_mono == 100.9
        assert agent._depth_rx_mono == 0.0
        assert ctx["depth_image"] is None
        assert ctx["camera_intrinsics"] is None
        assert ctx["cam_to_world"] is None
    finally:
        agent.stop()


# Map clear resets _robot_pos and withholds pose-dependent _tool_guide_to until a fresh pose arrives.
def test_pose_clear_withholds_guide(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    mono = [100.0]
    monkeypatch.setattr("decision.modules.agent_planner.time.monotonic", lambda: mono[0])

    planner = SemanticPlannerModule(
        product_session_id="pose-clr",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    try:
        nav = NavigationState(boot_id="b-pose", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(5.0, 4.0, 0.0)), frame_id="map", ts=now))

        ctx_valid = agent._agent_context()
        assert ctx_valid["pose_available"] is True
        assert ctx_valid["robot_x"] == 5.0 and ctx_valid["robot_y"] == 4.0

        agent.reset_for_map_clear("map_cleared")
        assert list(agent._robot_pos) == [0.0, 0.0, 0.0]
        ctx_cleared = agent._agent_context()
        assert ctx_cleared["pose_available"] is False
        assert ctx_cleared["robot_x"] == 0.0 and ctx_cleared["robot_y"] == 0.0

        run_blocked = agent._new_run("guide office")
        blocked = json.loads(asyncio.run(agent._tool_guide_to("office", run=run_blocked)))
        assert blocked["success"] is False and blocked["reason"] == "fresh_map_pose_required"
        assert run_blocked.motion_attempted is True and run_blocked.motion_success is False
        assert agent._guide.state is None

        # Expired pose also marks pose_available=False and withholds guide planning until refreshed.
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(1.5, 2.5, 0.0)), frame_id="map", ts=now + 1.0))
        mono[0] = 100.9
        ctx_exp = agent._agent_context()
        assert ctx_exp["pose_available"] is False
        assert ctx_exp["robot_x"] == 0.0 and ctx_exp["robot_y"] == 0.0
        run_exp = agent._new_run("guide office")
        blocked_exp = json.loads(asyncio.run(agent._tool_guide_to("office", run=run_exp)))
        assert blocked_exp["reason"] == "fresh_map_pose_required"
        assert run_exp.motion_attempted is True and run_exp.motion_success is False
    finally:
        agent.stop()
        planner.stop()


# Unconfirmed semantic cancel holds stage="cancelling" until delayed stop confirmation transitions it to "failed".
def test_delayed_stop_confirms_guide(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    planner = SemanticPlannerModule(
        product_session_id="delay-stop",
        visual_search=True,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.goals": SimpleNamespace()})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=False, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    seq = {"n": 1}
    cmds: list[dict[str, object]] = []
    cancel_cmd: dict[str, object] = {}

    def _on_cmd(raw: str) -> None:
        cmd = json.loads(raw)
        cmds.append(cmd)
        if str(cmd.get("action") or "") == "cancel":
            cancel_cmd.update(cmd)
            return
        seq["n"] += 1
        planner.navigation_goal_status._deliver(
            NavigationGoalStatus(
                ts=time.time(),
                frame_id="map",
                boot_id="b-delay",
                sequence=seq["n"],
                task_id=str(cmd.get("task_id") or ""),
                request_id=str(cmd.get("request_id") or ""),
                state=NavigationGoalState.PATH_ACTIVE,
            )
        )

    planner.nav_command.subscribe(_on_cmd)

    try:
        nav = NavigationState(boot_id="b-delay", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now + 1.0))
        run = agent._new_run("guide office")

        async def _drive() -> dict:
            task = asyncio.create_task(agent._tool_guide_to("office", run=run))
            await _wait_cmd(cmds, task)
            for dt in (1.5, 16.0, 32.0):
                agent.robot_pose._deliver(
                    PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now + dt)
                )
                await asyncio.sleep(0.02)
            assert agent._guide.state.stage == "cancelling"
            assert cancel_cmd.get("action") == "cancel"
            await asyncio.sleep(0.06)
            seq["n"] += 1
            planner.navigation_goal_status._deliver(
                NavigationGoalStatus(
                    ts=time.time(),
                    frame_id="map",
                    boot_id="b-delay",
                    sequence=seq["n"],
                    task_id=str(cancel_cmd.get("task_id") or ""),
                    request_id=str(cancel_cmd.get("request_id") or ""),
                    state=NavigationGoalState.CANCELLED,
                    reason="route_blocked",
                )
            )
            return json.loads(await asyncio.wait_for(task, timeout=3.0))

        out = asyncio.run(_drive())
        assert run.motion_success is False
        assert out["execution"]["state"] == "CANCELLED"
        assert out["guide"]["stage"] == "failed"
        assert any(entry.get("action") == "cancel_task" and entry.get("confirmed") is False for entry in out["guide"]["control_log"])
    finally:
        agent.stop()
        planner.stop()


# Exiting _tool_guide_to retires guide ownership so a later _tool_navigate_to in the same run cannot be cancelled.
def test_guide_exit_blocks_later_nav(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    planner = SemanticPlannerModule(
        product_session_id="guide-later-nav",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.goals": SimpleNamespace()})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=False, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    seq = {"n": 1}
    cmds: list[dict[str, object]] = []
    mode = {"fail_first": True}

    def _on_cmd(raw: str) -> None:
        cmd = json.loads(raw)
        cmds.append(cmd)
        action = str(cmd.get("action") or "")
        seq["n"] += 1
        if action == "cancel":
            st = NavigationGoalState.CANCELLED
        elif mode["fail_first"]:
            st = NavigationGoalState.FAILED
        else:
            st = NavigationGoalState.PATH_ACTIVE
        planner.navigation_goal_status._deliver(
            NavigationGoalStatus(
                ts=time.time(),
                frame_id="map",
                boot_id="b-later",
                sequence=seq["n"],
                task_id=str(cmd.get("task_id") or ""),
                request_id=str(cmd.get("request_id") or ""),
                state=st,
            )
        )

    planner.nav_command.subscribe(_on_cmd)

    try:
        nav = NavigationState(boot_id="b-later", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now + 1.0))

        run = agent._new_run("guide office then go to table")
        guide_out = json.loads(asyncio.run(agent._tool_guide_to("office", run=run)))
        assert guide_out["execution"]["state"] == "failed"
        assert agent._guide_motion_active is False
        assert agent._guide_owner_run_id == ""
        assert agent._guide.active is False

        # Start a later navigate_to in the same AgentRun; stale guide controls must not touch it.
        mode["fail_first"] = False
        cmds.clear()

        async def _later_nav() -> dict:
            task = asyncio.create_task(agent._tool_navigate_to(6.0, 0.0, z=0.0, run=run))
            await _wait_cmd(cmds, task)
            ctrl = agent._guide_control("cancel", "", "stale_guide")
            assert ctrl is not None and ctrl["accepted"] is False and ctrl["reason"] == "stale_guide_owner"
            for dt in (2.0, 18.0, 34.0):
                agent.robot_pose._deliver(
                    PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now + dt)
                )
                await asyncio.sleep(0.02)
            assert not any(c.get("action") == "cancel" for c in cmds)
            seq["n"] += 1
            planner.navigation_goal_status._deliver(
                NavigationGoalStatus(
                    ts=time.time(),
                    frame_id="map",
                    boot_id="b-later",
                    sequence=seq["n"],
                    task_id=str(cmds[-1].get("task_id") or ""),
                    request_id=str(cmds[-1].get("request_id") or ""),
                    state=NavigationGoalState.REACHED,
                )
            )
            return json.loads(await asyncio.wait_for(task, timeout=3.0))

        nav_out = asyncio.run(_later_nav())
        assert run.motion_success is True
        assert nav_out["state"] == "reached"
    finally:
        agent.stop()
        planner.stop()


# Pause/resume via handle_instruction_control and native status propagate set_native_hold on semantic guides.
def test_semantic_guide_pause_hold(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    goals = SimpleNamespace(
        submit_pause=lambda *a, **kw: {"accepted": True},
        submit_resume=lambda *a, **kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="sem-hold",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.goals": goals})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=False, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    seq = {"n": 1}
    cmds: list[dict[str, object]] = []

    def _on_cmd(raw: str) -> None:
        cmd = json.loads(raw)
        cmds.append(cmd)
        if str(cmd.get("action") or "") == "cancel":
            return
        seq["n"] += 1
        planner.navigation_goal_status._deliver(
            NavigationGoalStatus(
                ts=time.time(),
                frame_id="map",
                boot_id="b-hold",
                sequence=seq["n"],
                task_id=str(cmd.get("task_id") or ""),
                request_id=str(cmd.get("request_id") or ""),
                state=NavigationGoalState.PATH_ACTIVE,
            )
        )

    planner.nav_command.subscribe(_on_cmd)

    try:
        nav = NavigationState(boot_id="b-hold", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now + 1.0))
        run = agent._new_run("guide office")

        async def _drive() -> dict:
            task = asyncio.create_task(agent._tool_guide_to("office", run=run))
            await _wait_cmd(cmds, task)
            goto_cmd = cmds[-1]

            # 1. Explicit pause via handle_instruction_control suspends stall escalation.
            pause_res = agent.handle_instruction_control("暂停导航", expected_run_id=run.run_id)
            assert pause_res["accepted"] is True
            assert agent._guide.state.native_hold is True
            seq["n"] += 1
            planner.navigation_goal_status._deliver(
                NavigationGoalStatus(
                    ts=time.time(),
                    frame_id="map",
                    boot_id="b-hold",
                    sequence=seq["n"],
                    task_id=str(goto_cmd.get("task_id") or ""),
                    request_id=str(goto_cmd.get("request_id") or ""),
                    state=NavigationGoalState.PAUSED,
                )
            )
            for dt in (2.0, 18.0, 34.0):
                agent.robot_pose._deliver(
                    PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now + dt)
                )
                await asyncio.sleep(0.02)
            assert agent._guide.state.stage == "escorting"
            assert agent._metacognition._strikes == 0

            # 2. Explicit resume clears native_hold and resets trip stall window cleanly.
            res_res = agent.handle_instruction_control("继续导航", expected_run_id=run.run_id)
            assert res_res["accepted"] is True
            assert agent._guide.state.native_hold is False
            seq["n"] += 1
            planner.navigation_goal_status._deliver(
                NavigationGoalStatus(
                    ts=time.time(),
                    frame_id="map",
                    boot_id="b-hold",
                    sequence=seq["n"],
                    task_id=str(goto_cmd.get("task_id") or ""),
                    request_id=str(goto_cmd.get("request_id") or ""),
                    state=NavigationGoalState.PATH_ACTIVE,
                )
            )
            agent.robot_pose._deliver(
                PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now + 35.0)
            )
            await asyncio.sleep(0.02)
            assert agent._guide.state.stage == "escorting"

            # 3. Native NavigationGoalState.PAUSED / PATH_ACTIVE feedback also toggles native_hold.
            seq["n"] += 1
            planner.navigation_goal_status._deliver(
                NavigationGoalStatus(
                    ts=time.time(),
                    frame_id="map",
                    boot_id="b-hold",
                    sequence=seq["n"],
                    task_id=str(goto_cmd.get("task_id") or ""),
                    request_id=str(goto_cmd.get("request_id") or ""),
                    state=NavigationGoalState.PAUSED,
                )
            )
            await asyncio.sleep(0.07)
            assert agent._guide.state.native_hold is True
            agent.robot_pose._deliver(
                PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now + 60.0)
            )
            await asyncio.sleep(0.02)
            assert agent._guide.state.stage == "escorting"

            seq["n"] += 1
            planner.navigation_goal_status._deliver(
                NavigationGoalStatus(
                    ts=time.time(),
                    frame_id="map",
                    boot_id="b-hold",
                    sequence=seq["n"],
                    task_id=str(goto_cmd.get("task_id") or ""),
                    request_id=str(goto_cmd.get("request_id") or ""),
                    state=NavigationGoalState.PATH_ACTIVE,
                )
            )
            await asyncio.sleep(0.07)
            assert agent._guide.state.native_hold is False

            seq["n"] += 1
            planner.navigation_goal_status._deliver(
                NavigationGoalStatus(
                    ts=time.time(),
                    frame_id="map",
                    boot_id="b-hold",
                    sequence=seq["n"],
                    task_id=str(goto_cmd.get("task_id") or ""),
                    request_id=str(goto_cmd.get("request_id") or ""),
                    state=NavigationGoalState.REACHED,
                )
            )
            return json.loads(await asyncio.wait_for(task, timeout=3.0))

        out = asyncio.run(_drive())
        assert run.motion_success is True
        assert out["execution"]["success"] is True
        assert out["guide"]["stage"] == "arrived"
        assert not any(c.get("action") == "cancel" for c in cmds)
    finally:
        agent.stop()
        planner.stop()


# Foreign missions retire locally without cancel; status errors keep cancel_pending until ownership confirms.
def test_retire_foreign_wp_mission(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    cancel_calls: list[dict[str, object]] = []
    status_mode = {"kind": "foreign"}

    def _wp_status() -> dict[str, object]:
        if status_mode["kind"] == "error":
            raise RuntimeError("status unavailable")
        if status_mode["kind"] == "own":
            return {"mission": {"task_id": "wp-own-1", "state": "RUNNING"}}
        return {"mission": {"task_id": "wp-foreign-2", "state": "RUNNING"}}

    wp_client = SimpleNamespace(
        waypoints_status=_wp_status,
        cancel_waypoints=lambda **kw: cancel_calls.append(dict(kw)) or {"accepted": True, "stop_confirmed": True},
    )
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.setup()

    try:
        def _seed_guide(trip_id: str) -> Any:
            run = agent._new_run("tour")
            agent._guide.state = GuideState(
                trip_id=trip_id,
                destination="office",
                mode="escort",
                narration=False,
                stage="escorting",
                task_id="wp-own-1",
                waypoint_mission_active=True,
                anchor=GuideAnchor(kind="place", label="office", target_xyz=(3.0, 0.0, 0.0), arrival_yaw=0.0),
                waypoints=[GuideWaypoint(x=3.0, y=0.0, z=0.0, yaw=0.0, label="office")],
            )
            agent._guide_owner_run_id = run.run_id
            agent._guide_motion_active = True
            return run

        run_foreign = _seed_guide("trip-foreign")
        r_foreign = agent._retire_guide("replaced", owner_run_id=run_foreign.run_id)
        assert isinstance(r_foreign, dict) and r_foreign["cancel_pending"] is False
        assert cancel_calls == []
        assert agent._guide.active is False
        assert agent._guide_owner_run_id == ""
        assert agent._guide_motion_active is False

        status_mode["kind"] = "error"
        run_err = _seed_guide("trip-error")
        r_err = agent._retire_guide("replaced", owner_run_id=run_err.run_id)
        assert isinstance(r_err, dict) and r_err["cancel_pending"] is True
        assert cancel_calls == []
        assert agent._guide.state is not None
        assert agent._guide.state.stage == "cancelling"
        assert agent._guide.active is True
        assert agent._guide_owner_run_id == run_err.run_id
        assert agent._guide_motion_active is False

        status_mode["kind"] = "own"
        agent._active_run = None
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(1.0, 0.0, 0.0)), frame_id="map", ts=time.time()))
        assert len(cancel_calls) == 1
        assert agent._guide.active is False
        assert agent._guide_owner_run_id == ""
    finally:
        agent.stop()


# Terminal returning_home failure records spatial taboo at _home_pose rather than the active destination stop.
def test_returning_home_fail_taboo(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": True, "task_id": "wp-home-1"},
        waypoints_status=lambda *a, **kw: {
            "mission": {
                "task_id": "wp-home-1",
                "state": "FAILED",
                "returning_home": True,
                "completed_waypoints": 2,
                "skipped_waypoints": 0,
            },
            "completed_waypoints": 2,
            "skipped_waypoints": 0,
        },
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )

    planner = SemanticPlannerModule(
        product_session_id="home-fail",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    recorded: list[tuple[tuple[float, float], str]] = []
    orig_record = agent._metacognition.record_failure

    def _spy_fail(xy: tuple[float, float], **kw: object) -> object:
        recorded.append(((float(xy[0]), float(xy[1])), str(kw.get("reason") or "")))
        return orig_record(xy, **kw)

    monkeypatch.setattr(agent._metacognition, "record_failure", _spy_fail)

    try:
        nav = NavigationState(boot_id="b-home", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (6.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (10.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.5, 0.5, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour office and kitchen")
        out = json.loads(asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run)))
        assert run.motion_success is False
        assert out["execution"]["state"] == "FAILED"
        assert len(recorded) == 1
        assert recorded[0][0] == pytest.approx((0.5, 0.5))
    finally:
        agent.stop()
        planner.stop()


# Camera restart rollback (500 -> 10 -> 15) resets Scout clock/state so timers advance normally.
def test_scout_clock_after_rollback(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=True, persist_conversations=False)
    agent.setup()

    reset_calls = {"n": 0}
    orig_reset = agent._scout.reset

    def _spy_reset() -> None:
        reset_calls["n"] += 1
        orig_reset()

    monkeypatch.setattr(agent._scout, "reset", _spy_reset)

    try:
        agent.navigation_state._deliver(NavigationState(boot_id="b-rb", map_id="office", map_content_epoch=1, sequence=1))
        obs1 = _u16_obs(500.0, 1, session_id="rb", map_id="office", epoch=1, source_gen=1)
        agent.observation._deliver(obs1)
        ts1 = agent._agent_context()["ts"]
        assert ts1 == pytest.approx(500.0, abs=1e-3)

        # Camera restart drops ts back to 10.0 then 15.0; Scout clock must advance by 5.0s, not 1e-4s.
        obs2 = _u16_obs(10.0, 2, session_id="rb", map_id="office", epoch=1, source_gen=2)
        agent.observation._deliver(obs2)
        assert reset_calls["n"] >= 1
        ts2 = agent._agent_context()["ts"]
        assert ts2 == pytest.approx(10.0, abs=1e-3)

        obs3 = _u16_obs(15.0, 3, session_id="rb", map_id="office", epoch=1, source_gen=2)
        agent.observation._deliver(obs3)
        ts3 = agent._agent_context()["ts"]
        assert ts3 == pytest.approx(15.0, abs=1e-3)
        assert (ts3 - ts2) >= 4.9

        # Explicit unavailability also clears Scout clock history.
        obs_unavail = _u16_obs(16.0, 4, session_id="rb", map_id="office", epoch=1, source_gen=2, status="unavailable")
        agent.observation._deliver(obs_unavail)
        assert agent._last_scout_ts == 0.0 and agent._last_scout_base_ts == 0.0 and agent._last_scout_mono == 0.0
    finally:
        agent.stop()


# Camera generation rollback resets metacognition trip/clock timers while preserving spatial taboo rules.
def test_meta_trip_reset_on_rollback(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=True, persist_conversations=False)
    agent.setup()

    try:
        agent.navigation_state._deliver(NavigationState(boot_id="b-mrb", map_id="office", map_content_epoch=1, sequence=1))
        obs1 = _u16_obs(500.0, 1, session_id="mrb", map_id="office", epoch=1, source_gen=1)
        agent.observation._deliver(obs1)

        agent._metacognition.record_failure((9.0, 9.0), ts=498.0, reason="blocked")
        agent._metacognition.record_failure((9.0, 9.0), ts=499.0, reason="blocked")
        agent._metacognition.step(robot_xy=(0.0, 0.0), goal_xy=(4.0, 0.0), ts=500.0)
        assert len(agent._metacognition._rules) == 1
        assert agent._metacognition._last_progress_ts == 500.0

        obs2 = _u16_obs(10.0, 2, session_id="mrb", map_id="office", epoch=1, source_gen=2)
        agent.observation._deliver(obs2)
        assert len(agent._metacognition._rules) == 1
        assert agent._metacognition._last_progress_ts == 0.0
        assert agent._metacognition._last_intervention_ts == -1e18
        assert agent._metacognition._last_ts == pytest.approx(500.0)
        assert agent._metacognition._last_mono is not None

        d1 = agent._metacognition.step(robot_xy=(0.0, 0.0), goal_xy=(4.0, 0.0), ts=10.0)
        assert d1.should_intervene is False
        d2 = agent._metacognition.step(robot_xy=(0.0, 0.0), goal_xy=(4.0, 0.0), ts=30.0)
        assert d2.should_intervene is True
        d3 = agent._metacognition.step(robot_xy=(0.0, 0.0), goal_xy=(4.0, 0.0), ts=60.0)
        assert d3.should_intervene is True
        meta_1 = next(
            (r for r in agent._metacognition._rules if r.center_xy == pytest.approx((9.0, 9.0))),
            None,
        )
        assert meta_1 is not None
        assert meta_1.expires_ts <= 10.0 + agent._metacognition._taboo_ttl_s
        assert not any(
            r.center_xy == pytest.approx((9.0, 9.0))
            for r in agent._metacognition.active_taboo_zones(now_ts=10.0 + agent._metacognition._taboo_ttl_s + 1.0)
        )
    finally:
        agent.stop()


# Tour all_stops_blocked with returning_home=True records stop failure rather than blaming _home_pose.
def test_all_stops_blocked_skips_home(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": True, "task_id": "wp-asb-1"},
        waypoints_status=lambda *a, **kw: {
            "mission": {
                "task_id": "wp-asb-1",
                "state": "SUCCEEDED",
                "returning_home": True,
                "home_completed": True,
                "completed_waypoints": 1,
                "skipped_waypoints": 2,
            },
            "completed_waypoints": 1,
            "skipped_waypoints": 2,
        },
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )

    planner = SemanticPlannerModule(
        product_session_id="asb-home",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    recorded: list[tuple[tuple[float, float], str]] = []
    orig_record = agent._metacognition.record_failure

    def _spy_fail(xy: tuple[float, float], **kw: object) -> object:
        recorded.append(((float(xy[0]), float(xy[1])), str(kw.get("reason") or "")))
        return orig_record(xy, **kw)

    monkeypatch.setattr(agent._metacognition, "record_failure", _spy_fail)

    try:
        nav = NavigationState(boot_id="b-asb", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (6.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (10.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.5, 0.5, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour office and kitchen")
        out = json.loads(
            asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], failure_policy="skip", run=run))
        )
        assert run.motion_success is False
        assert out["execution"]["state"] == "FAILED"
        assert out["execution"]["reason"] == "all_stops_blocked"
        assert len(recorded) == 1
        assert recorded[0][0] == pytest.approx((6.0, 0.0))
        assert recorded[0][0] != pytest.approx((0.5, 0.5))
    finally:
        agent.stop()
        planner.stop()


# Single-destination _tool_guide_to forwards explicit failure_policy while defaulting single stops to "stop".
def test_single_guide_failure_policy(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    planner = SemanticPlannerModule(
        product_session_id="single-fp",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.goals": SimpleNamespace()})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    seq = {"n": 1}

    def _on_cmd(raw: str) -> None:
        cmd = json.loads(raw)
        if str(cmd.get("action") or "") == "cancel":
            return
        seq["n"] += 1
        planner.navigation_goal_status._deliver(
            NavigationGoalStatus(
                ts=time.time(),
                frame_id="map",
                boot_id="b-fp",
                sequence=seq["n"],
                task_id=str(cmd.get("task_id") or ""),
                request_id=str(cmd.get("request_id") or ""),
                state=NavigationGoalState.REACHED,
            )
        )

    planner.nav_command.subscribe(_on_cmd)

    try:
        nav = NavigationState(boot_id="b-fp", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        out_default = json.loads(asyncio.run(agent._tool_guide_to("office", run=agent._new_run("guide office"))))
        assert out_default["guide"]["failure_policy"] == "stop"

        out_retry = json.loads(
            asyncio.run(agent._tool_guide_to("office", failure_policy="retry", run=agent._new_run("retry office")))
        )
        assert out_retry["guide"]["failure_policy"] == "retry"

        out_skip = json.loads(
            asyncio.run(agent._tool_guide_to("office", failure_policy="skip", run=agent._new_run("skip office")))
        )
        assert out_skip["guide"]["failure_policy"] == "skip"
    finally:
        agent.stop()
        planner.stop()


# Rejected/degraded observation watermarks block trailing legacy image/pose/scene_graph streams until recovered.
def test_degraded_obs_blocks_legacy(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.setup()

    try:
        obs_ok = _u16_obs(100.0, 1, rx=1.0, source_gen=1)
        agent.observation._deliver(obs_ok)
        assert agent._current_robot_pose is not None
        assert agent._current_robot_pose.x == pytest.approx(1.0)
        assert agent._current_scene_graph is not None
        assert agent._observation_image is not None

        obs_bad = _u16_obs(101.0, 2, rx=2.0, source_gen=1, status="degraded")
        agent.observation._deliver(obs_bad)
        agent.observation_image._deliver(obs_bad.image)
        agent.robot_pose._deliver(obs_bad.robot_pose)
        agent.scene_graph._deliver(obs_bad.scene_graph)
        assert agent._current_robot_pose is None
        assert agent._current_scene_graph is None
        assert agent._observation_image is None

        obs_next = _u16_obs(102.0, 3, rx=3.0, source_gen=1)
        agent.observation._deliver(obs_next)
        assert agent._current_robot_pose is not None
        assert agent._current_robot_pose.x == pytest.approx(3.0)

        obs_bad2 = _u16_obs(103.0, 4, rx=4.0, source_gen=1, status="degraded")
        agent.observation._deliver(obs_bad2)
        assert agent._current_robot_pose is None

        obs_new_gen = _u16_obs(10.0, 5, rx=5.0, source_gen=2)
        agent.observation._deliver(obs_new_gen)
        assert agent._current_robot_pose is not None
        assert agent._current_robot_pose.x == pytest.approx(5.0)
    finally:
        agent.stop()


# Transient waypoint_status errors during guide polling retry instead of triggering finally cancellation.
def test_wp_poll_error_recovers(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    poll_calls = {"n": 0}
    cancel_calls: list[dict[str, object]] = []

    def _wp_status(*_a: object, **_kw: object) -> dict[str, object]:
        poll_calls["n"] += 1
        if poll_calls["n"] == 1:
            raise TimeoutError("transient timeout")
        if poll_calls["n"] == 2:
            raise ConnectionError("transient drop")
        return {
            "mission": {
                "task_id": "wp-poll-1",
                "state": "SUCCEEDED",
                "completed_waypoints": 2,
                "skipped_waypoints": 0,
            },
            "completed_waypoints": 2,
            "skipped_waypoints": 0,
        }

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": True, "task_id": "wp-poll-1"},
        waypoints_status=_wp_status,
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=lambda **kw: cancel_calls.append(dict(kw)) or {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="wp-poll-err",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    try:
        nav = NavigationState(boot_id="b-wpe", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour office and kitchen")
        out = json.loads(
            asyncio.run(
                agent._tool_guide_to(
                    destinations=["office", "kitchen"],
                    failure_policy="skip",
                    run=run,
                )
            )
        )
        assert poll_calls["n"] == 3
        assert cancel_calls == []
        assert run.motion_success is True
        assert out["execution"]["success"] is True
        assert out["execution"]["state"] == "SUCCEEDED"
        assert agent._guide.active is False
        assert agent._guide_owner_run_id == ""
    finally:
        agent.stop()
        planner.stop()


# Non-spatial navigation failure reasons must not poison MetacognitiveMonitor across planner, search, or guide paths.
def test_non_spatial_fail_no_taboo(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": True, "task_id": "wp-nsf-1"},
        waypoints_status=lambda *a, **kw: {
            "mission": {
                "task_id": "wp-nsf-1",
                "state": "FAILED",
                "reason": "static_map_missing",
                "completed_waypoints": 0,
                "skipped_waypoints": 0,
            },
            "completed_waypoints": 0,
            "skipped_waypoints": 0,
        },
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="nsf-test",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.goals": SimpleNamespace()})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    seq = {"n": 1}
    reasons = ["static_map_missing", "planner_unavailable", "blocked"]

    def _on_cmd(raw: str) -> None:
        cmd = json.loads(raw)
        if str(cmd.get("action") or "") == "cancel":
            return
        seq["n"] += 1
        reason = reasons.pop(0) if reasons else "blocked"
        planner.navigation_goal_status._deliver(
            NavigationGoalStatus(
                ts=time.time(),
                frame_id="map",
                boot_id="b-nsf",
                sequence=seq["n"],
                task_id=str(cmd.get("task_id") or ""),
                request_id=str(cmd.get("request_id") or ""),
                state=NavigationGoalState.FAILED,
                reason=reason,
            )
        )

    planner.nav_command.subscribe(_on_cmd)

    try:
        nav = NavigationState(boot_id="b-nsf", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (22.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        asyncio.run(agent._tool_navigate_to(4.0, 0.0, 0.0, run=agent._new_run("go 1")))
        assert planner.metacognition.active_taboo_zones() == []
        assert agent._metacognition.active_taboo_zones() == []

        asyncio.run(agent._tool_navigate_to(5.0, 0.0, 0.0, run=agent._new_run("go 2")))
        assert planner.metacognition.active_taboo_zones() == []
        assert agent._metacognition.active_taboo_zones() == []

        asyncio.run(agent._tool_navigate_to(6.0, 0.0, 0.0, run=agent._new_run("go 3")))
        assert len(planner.metacognition.active_taboo_zones()) == 1
        assert len(agent._metacognition.active_taboo_zones()) == 1

        # Search goal non-spatial failure vs near-obstacle spatial failure in _finish_search_move.
        planner._current_instruction = "find mug"
        search = SearchHistory(
            instruction="find mug",
            instruction_epoch=planner._symbolic_llm_instruction_epoch,
            navigation_context=planner._navigation_context,
            observation_boundary=planner._observation_boundary,
        )
        planner._search = search
        for idx, (sx, fail_reason, exp_rules) in enumerate(
            [
                (12.0, "invalid_goal", 1),
                (16.0, "goal_reached_near_obstacle", 2),
            ],
            start=1,
        ):
            tid = f"t-srch-{idx}"
            rid = f"r-srch-{idx}"
            task = GoalExecution(
                task_id=tid,
                request_id=rid,
                instruction_epoch=planner._symbolic_llm_instruction_epoch,
                instruction="find mug",
                purpose="search",
                pose=PoseStamped(Pose(Vector3(sx, 0.0, 0.0)), frame_id="map"),
                boot_id="b-nsf",
                sequence=0,
            )
            planner._navigation_goals[tid] = task
            planner._active_goal = task
            seq["n"] += 1
            planner.navigation_goal_status._deliver(
                NavigationGoalStatus(
                    ts=time.time(),
                    frame_id="map",
                    boot_id="b-nsf",
                    sequence=seq["n"],
                    task_id=tid,
                    request_id=rid,
                    state=NavigationGoalState.FAILED,
                    reason=fail_reason,
                )
            )
            assert len(planner.metacognition.active_taboo_zones()) == exp_rules

        # Multi-waypoint terminal FAILED with non-spatial reason must not add an agent taboo rule.
        out = json.loads(
            asyncio.run(
                agent._tool_guide_to(
                    destinations=["office", "kitchen"],
                    failure_policy="skip",
                    run=agent._new_run("tour fail nonspatial"),
                )
            )
        )
        assert out["execution"]["state"] == "FAILED"
        assert len(agent._metacognition.active_taboo_zones()) == 2
    finally:
        agent.stop()
        planner.stop()


# Map-mismatched observations record source_ts in _blocked_legacy_ts without clobbering active map state.
def test_map_mismatch_blocks_legacy(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.setup()

    try:
        agent.navigation_state._deliver(NavigationState(boot_id="b-mm", map_id="map_b", map_content_epoch=1, sequence=1))
        obs_b1 = _u16_obs(10.0, 1, rx=1.0, map_id="map_b", epoch=1)
        agent.observation._deliver(obs_b1)
        assert agent._observation_boundary == (1, "map_b", 1)
        assert agent._latest_observation_source_ts == pytest.approx(10.0)
        assert agent._current_robot_pose is not None and agent._current_robot_pose.x == pytest.approx(1.0)

        obs_a = _u16_obs(500.0, 99, rx=9.0, map_id="map_a", epoch=1)
        agent.observation._deliver(obs_a)
        agent.observation_image._deliver(obs_a.image)
        agent.robot_pose._deliver(obs_a.robot_pose)
        legacy_sg = SceneGraph(objects=[], regions=[], ts=500.0, frame_id="map", map_id="", content_epoch=0)
        agent.scene_graph._deliver(legacy_sg)

        assert agent._observation_boundary == (1, "map_b", 1)
        assert agent._latest_observation_source_ts == pytest.approx(10.0)
        assert agent._latest_observation_sequence == 1
        assert agent._current_robot_pose is not None and agent._current_robot_pose.x == pytest.approx(1.0)
        assert agent._observation_image is not None and agent._observation_image.ts == pytest.approx(10.0)
        assert agent._current_scene_graph is not None and agent._current_scene_graph.ts == pytest.approx(10.0)

        obs_b2 = _u16_obs(12.0, 2, rx=2.0, map_id="map_b", epoch=1)
        agent.observation._deliver(obs_b2)
        assert agent._current_robot_pose is not None and agent._current_robot_pose.x == pytest.approx(2.0)

        obs_a_same = _u16_obs(15.0, 100, rx=8.0, map_id="map_a", epoch=1)
        agent.observation._deliver(obs_a_same)
        agent.robot_pose._deliver(obs_a_same.robot_pose)
        assert agent._current_robot_pose is not None and agent._current_robot_pose.x == pytest.approx(2.0)

        obs_b3 = _u16_obs(15.0, 3, rx=3.0, map_id="map_b", epoch=1)
        agent.observation._deliver(obs_b3)
        assert agent._current_robot_pose is not None and agent._current_robot_pose.x == pytest.approx(3.0)
    finally:
        agent.stop()


# Same-generation degraded/unavailable observations block older timestamps until a newer ts or generation arrives.
def test_degraded_same_gen_blocks_old(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.setup()

    try:
        agent.observation._deliver(_u16_obs(110.0, 1, rx=1.0, source_gen=1, status="degraded"))
        assert agent._current_robot_pose is None

        agent.observation._deliver(_u16_obs(108.0, 2, rx=2.0, source_gen=1))
        assert agent._current_robot_pose is None

        agent.observation._deliver(_u16_obs(112.0, 3, rx=3.0, source_gen=1))
        assert agent._current_robot_pose is not None and agent._current_robot_pose.x == pytest.approx(3.0)

        agent.observation._deliver(_u16_obs(120.0, 4, rx=4.0, source_gen=1, status="degraded"))
        assert agent._current_robot_pose is None

        agent.observation._deliver(_u16_obs(5.0, 5, rx=5.0, source_gen=2))
        assert agent._current_robot_pose is not None and agent._current_robot_pose.x == pytest.approx(5.0)
    finally:
        agent.stop()


# Search view ranking uses active sensor/navigation timestamps instead of skewed wall-clock time.
def test_search_rank_uses_sensor_clock(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr("decision.modules.semantic_planner.time.time", lambda: 9_000_000.0)
    monkeypatch.setattr("decision.modules.semantic_planner.time.monotonic", lambda: 200.0)

    planner = SemanticPlannerModule(
        product_session_id="sr-clk",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()

    captured: list[float] = []
    done = threading.Event()
    orig_rank = planner._scene_memory.rank_frontiers_with_memory

    def _spy_rank(*args: Any, **kw: Any) -> list[dict[str, Any]]:
        captured.append(float(kw.get("now_ts") or 0.0))
        return orig_rank(*args, **kw)

    monkeypatch.setattr(planner._scene_memory, "rank_frontiers_with_memory", _spy_rank)

    try:
        planner.navigation_state._deliver(NavigationState(boot_id="b-clk", map_id="office", map_content_epoch=1, sequence=1))
        obs = _u16_obs(120.0, 1, session_id="sr-clk", map_id="office", epoch=1)
        planner.observation._deliver(obs)
        planner._current_instruction = "find cup"

        def _preview(x: float, y: float, z: float) -> dict[str, object]:
            done.set()
            return {"feasible": False, "reason": "probe"}

        planner._queue_search_view(
            "find cup",
            lambda **_: {
                "available": True,
                "boot_id": "b-clk",
                "map_id": "office",
                "map_content_epoch": 1,
                "frame_id": "map",
                "frame_epoch": 1,
                "reference_z": 0.0,
                "candidates": [{"x": 2.0, "y": 0.0, "z": 0.0, "yaw": 0.0, "score": 0.8}],
            },
            _preview,
        )
        assert done.wait(timeout=2.0)
        assert planner._search is not None
        assert planner._search.started_ts == pytest.approx(120.0)
        assert captured and captured[-1] == pytest.approx(120.0)
    finally:
        planner.stop()


# Waiting in awaiting_clarification skips step_escort on subsequent poses so stall taboos never fire.
def test_clarify_skips_step_escort(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    planner = SemanticPlannerModule(
        product_session_id="clar-skip",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    step_calls = {"n": 0}
    orig_step = agent._guide.step_escort

    def _spy_step(*args: Any, **kw: Any) -> dict[str, Any]:
        step_calls["n"] += 1
        return orig_step(*args, **kw)

    monkeypatch.setattr(agent._guide, "step_escort", _spy_step)

    try:
        mem = planner.world_memory
        mem._places.upsert_zone("office", (0.0, 0.0), ("desk",), ts=1.0, snapshot_id="s-o")
        mem._places.upsert_zone("kitchen", (5.0, 0.0), ("desk",), ts=2.0, snapshot_id="s-k")
        bgr = np.full((240, 320, 3), 90, dtype=np.uint8)
        c1 = FrameObject(ObjectTarget("c1", "cup", (0.0, 0.0, 0.8)), 0.9, (120, 90, 160, 150), colour="red", site="cup_a")
        c2 = FrameObject(ObjectTarget("c2", "cup", (5.0, 0.0, 0.8)), 0.9, (120, 90, 160, 150), colour="red", site="cup_b")
        mem.record_snapshot(bgr, 0.0, -1.0, 0.0, math.pi / 2.0, ts=10.0, sequence=1, labels=("cup",), objects=(c1.target,), regions=(c1,), changed=True)
        mem.record_snapshot(bgr, 5.0, -1.0, 0.0, math.pi / 2.0, ts=20.0, sequence=2, labels=("cup",), objects=(c2.target,), regions=(c2,), changed=True)

        nav = NavigationState(boot_id="b-clr", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, -1.5, 0.0)), frame_id="map", ts=50.0))

        out = json.loads(asyncio.run(agent._tool_guide_to("找红杯", run=agent._new_run("找红杯"))))
        assert out["needs_clarification"] is True
        assert agent._guide.state is not None
        assert agent._guide.state.stage == "awaiting_clarification"

        for ts in (55.0, 95.0, 135.0):
            agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, -1.5, 0.0)), frame_id="map", ts=ts))

        assert step_calls["n"] == 0
        assert agent._guide.state.stage == "awaiting_clarification"
        assert agent._metacognition.active_taboo_zones() == []
    finally:
        agent.stop()
        planner.stop()


# Multi-waypoint guide tours isolate whole-mission state from per-chunk navigation_goal_status events.
def test_waypoint_ignores_nav_chunk(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    polls = {"n": 0}
    seen_mid: dict[str, object] = {}

    def _wp_status(*_a: object, **_kw: object) -> dict[str, object]:
        polls["n"] += 1
        if polls["n"] == 1:
            return {
                "mission": {
                    "task_id": "wp-chunk-1",
                    "state": "RUNNING",
                    "completed_waypoints": 0,
                    "skipped_waypoints": 0,
                },
                "completed_waypoints": 0,
                "skipped_waypoints": 0,
            }
        return {
            "mission": {
                "task_id": "wp-chunk-1",
                "state": "SUCCEEDED",
                "completed_waypoints": 2,
                "skipped_waypoints": 0,
            },
            "completed_waypoints": 2,
            "skipped_waypoints": 0,
        }

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": True, "task_id": "wp-chunk-1"},
        waypoints_status=_wp_status,
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="wp-chunk",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    try:
        nav = NavigationState(boot_id="b-wpc", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour office and kitchen")

        async def _drive() -> dict[str, Any]:
            task = asyncio.create_task(
                agent._tool_guide_to(destinations=["office", "kitchen"], failure_policy="skip", run=run)
            )
            while polls["n"] < 1:
                if task.done():
                    raise AssertionError(f"ended early: {task.result()}")
                await asyncio.sleep(0.02)
            seen_mid["type"] = run.domain_task_type
            for seq_n, st in enumerate((NavigationGoalState.REACHED, NavigationGoalState.CANCELLED), start=2):
                agent.navigation_goal_status._deliver(
                    NavigationGoalStatus(
                        ts=time.time(),
                        frame_id="map",
                        boot_id="b-wpc",
                        sequence=seq_n,
                        task_id="wp-chunk-1",
                        request_id=f"chunk-{seq_n}",
                        state=st,
                    )
                )
            seen_mid["cancelled_mid"] = run.cancelled
            seen_mid["reported_mid"] = run.domain_completion_reported
            seen_mid["state_mid"] = run.state
            return json.loads(await asyncio.wait_for(task, timeout=2.0))

        out = asyncio.run(_drive())
        assert seen_mid == {
            "type": "waypoints",
            "cancelled_mid": False,
            "reported_mid": False,
            "state_mid": "running",
        }
        assert run.motion_success is True
        assert out["execution"]["state"] == "SUCCEEDED"
    finally:
        agent.stop()
        planner.stop()


# Non-waypoint cancellation preserves guide ownership until owned native motion confirms stopped.
def test_non_wp_cancel_waits_for_stop(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    cancel_calls: list[tuple[str, str]] = []
    status_box = {
        "status": {
            "owned": True,
            "terminal": False,
            "success": False,
            "state": "CANCELLING",
            "stop_confirmed": False,
            "task_id": "nav-own-1",
        }
    }
    stub_planner = SimpleNamespace(
        instruction_revision=lambda: 1,
        cancel_owned_instruction=lambda rid, reason="": cancel_calls.append((rid, reason)) or True,
        owned_instruction_status=lambda _rid: dict(status_box["status"]),
    )
    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": stub_planner})
    agent.setup()

    try:
        run1 = agent._new_run("guide office")
        run1.planner = stub_planner
        run1.motion_attempted = True
        run1.motion_submitted = True
        agent._guide.state = GuideState(
            trip_id="trip-nw",
            destination="office",
            mode="escort",
            narration=False,
            stage="escorting",
            task_id="nav-own-1",
            anchor=GuideAnchor(kind="place", label="office", target_xyz=(3.0, 0.0, 0.0), arrival_yaw=0.0),
            waypoints=[GuideWaypoint(x=3.0, y=0.0, z=0.0, yaw=0.0, label="office")],
        )
        agent._guide_owner_run_id = run1.run_id
        agent._guide_owner_run = run1
        agent._guide_motion_active = True

        res_pending = json.loads(agent.cancel_agent_task(run1.run_id))
        assert res_pending["cancel_requested"] is True
        assert res_pending["stop_confirmed"] is False
        assert cancel_calls == [(run1.run_id, "agent_user_cancel")]
        assert agent._guide.active is True
        assert agent._guide.state.stage == "cancelling"
        assert agent._guide_owner_run_id == run1.run_id
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is False

        status_box["status"] = {
            "owned": True,
            "terminal": True,
            "success": False,
            "state": "CANCELLED",
            "stop_confirmed": True,
            "task_id": "nav-own-1",
        }
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(1.0, 0.0, 0.0)), frame_id="map", ts=time.time()))
        assert agent._guide.active is False
        assert agent._guide.state.stage == "cancelled"
        assert agent._guide_owner_run_id == ""
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True
    finally:
        agent.stop()


# Planner failure records once with event/observation clock, and waypoint failures avoid skewed wall clock.
def test_failure_no_dup_uses_sensor_ts(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    monkeypatch.setattr("decision.modules.agent_planner.time.time", lambda: 9_000_000.0)
    monkeypatch.setattr("decision.modules.semantic_planner.time.time", lambda: 9_000_000.0)

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": True, "task_id": "wp-ts-1"},
        waypoints_status=lambda *a, **kw: {
            "mission": {
                "task_id": "wp-ts-1",
                "state": "FAILED",
                "reason": "blocked",
                "completed_waypoints": 0,
                "skipped_waypoints": 0,
            },
            "completed_waypoints": 0,
            "skipped_waypoints": 0,
        },
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="no-dup-ts",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.goals": SimpleNamespace()})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    recorded: list[tuple[tuple[float, float], float, str]] = []
    orig_record = agent._metacognition.record_failure

    def _spy_fail(xy: tuple[float, float], **kw: object) -> object:
        recorded.append(((float(xy[0]), float(xy[1])), float(kw.get("ts") or 0.0), str(kw.get("reason") or "")))
        return orig_record(xy, **kw)

    monkeypatch.setattr(agent._metacognition, "record_failure", _spy_fail)
    seq = {"n": 1}

    def _on_cmd(raw: str) -> None:
        cmd = json.loads(raw)
        if str(cmd.get("action") or "") == "cancel":
            return
        seq["n"] += 1
        planner.navigation_goal_status._deliver(
            NavigationGoalStatus(
                ts=125.0,
                frame_id="map",
                boot_id="b-fts",
                sequence=seq["n"],
                task_id=str(cmd.get("task_id") or ""),
                request_id=str(cmd.get("request_id") or ""),
                state=NavigationGoalState.FAILED,
                reason="blocked",
            )
        )

    planner.nav_command.subscribe(_on_cmd)

    try:
        nav = NavigationState(boot_id="b-fts", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=120.0)
        planner.world_memory._places.upsert_zone("kitchen", (12.0, 0.0), ("stove",), ts=120.0)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=120.0))

        asyncio.run(agent._tool_navigate_to(4.0, 0.0, 0.0, run=agent._new_run("go blocked")))
        assert len(recorded) == 1
        assert recorded[0][0] == pytest.approx((4.0, 0.0))
        assert recorded[0][1] == pytest.approx(125.0)

        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=130.0))
        asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], failure_policy="skip", run=agent._new_run("tour blocked")))
        assert len(recorded) == 2
        assert recorded[1][1] == pytest.approx(130.0)
    finally:
        agent.stop()
        planner.stop()


# Context clears and stale/invalid poses clear _robot_pos so get_planner_status reports unavailable localization.
def test_planner_clears_robot_pos(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    planner = SemanticPlannerModule(
        product_session_id="clear-pos",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()

    try:
        st0 = json.loads(planner.get_planner_status())
        assert st0["position"] is None
        assert st0["position_available"] is False

        planner.navigation_state._deliver(NavigationState(boot_id="b-cp", map_id="map-a", map_content_epoch=1, sequence=1))
        planner._on_robot_pose(PoseStamped(Pose(Vector3(3.0, 4.0, 0.5)), frame_id="map", ts=100.0))
        st1 = json.loads(planner.get_planner_status())
        assert st1["position"] == [3.0, 4.0, 0.5]
        assert st1["position_available"] is True

        planner.navigation_state._deliver(NavigationState(boot_id="b-cp", map_id="map-b", map_content_epoch=1, sequence=2))
        assert planner._current_robot_pose is None
        assert planner._robot_pos is None
        st2 = json.loads(planner.get_planner_status())
        assert st2["position"] is None
        assert st2["position_available"] is False

        planner._on_robot_pose(PoseStamped(Pose(Vector3(5.0, 6.0, 0.0)), frame_id="map", ts=110.0))
        assert json.loads(planner.get_planner_status())["position_available"] is True

        planner._on_robot_pose(PoseStamped(Pose(Vector3(float("nan"), 0.0, 0.0)), frame_id="map", ts=111.0))
        assert planner._current_robot_pose is None
        assert planner._robot_pos is None
        st3 = json.loads(planner.get_planner_status())
        assert st3["position"] is None
        assert st3["position_available"] is False
    finally:
        planner.stop()


# Finished waypoint tours release domain_task ownership so later planner motion cancels cleanly.
def test_wp_exit_allows_later_cancel(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": True, "task_id": "wp-exit-1"},
        waypoints_status=lambda *a, **kw: {
            "mission": {
                "task_id": "wp-exit-1",
                "state": "SUCCEEDED",
                "stop_confirmed": True,
                "completed_waypoints": 2,
                "skipped_waypoints": 0,
            },
            "completed_waypoints": 2,
            "skipped_waypoints": 0,
        },
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="wp-later-cxl",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.goals": SimpleNamespace()})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    cmds: list[dict[str, object]] = []
    seq = {"n": 1}

    def _on_cmd(raw: str) -> None:
        cmd = json.loads(raw)
        cmds.append(cmd)
        if str(cmd.get("action") or "") == "cancel":
            seq["n"] += 1
            planner.navigation_goal_status._deliver(
                NavigationGoalStatus(
                    ts=time.time(),
                    frame_id="map",
                    boot_id="b-wplc",
                    sequence=seq["n"],
                    task_id=str(cmd.get("task_id") or ""),
                    request_id=str(cmd.get("request_id") or ""),
                    state=NavigationGoalState.CANCELLED,
                )
            )

    planner.nav_command.subscribe(_on_cmd)

    try:
        nav = NavigationState(boot_id="b-wplc", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour then go")
        out = json.loads(
            asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], failure_policy="skip", run=run))
        )
        assert out["execution"]["state"] == "SUCCEEDED"
        assert run.domain_task_type == ""
        assert run.domain_task_id == ""

        async def _drive_later() -> dict[str, object]:
            task = asyncio.create_task(agent._tool_navigate_to(6.0, 0.0, 0.0, run=run))
            await _wait_cmd(cmds, task)
            cxl = json.loads(agent.cancel_agent_task(run.run_id))
            try:
                await asyncio.wait_for(task, timeout=2.0)
            except asyncio.CancelledError:
                pass
            return cxl

        cxl = asyncio.run(_drive_later())
        assert cxl["cancel_requested"] is True
        assert any(c.get("action") == "cancel" for c in cmds)
    finally:
        agent.stop()
        planner.stop()


# Waypoint pause/resume controls gate on mission task_id ownership and refuse superseded control.
def test_wp_pause_gated_on_ownership(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    pause_calls: list[dict[str, object]] = []
    resume_calls: list[dict[str, object]] = []
    status_box = {"mode": "own", "task_id": "wp-own-g1"}

    def _wp_status(*_a: object, **_kw: object) -> dict[str, object]:
        if status_box["mode"] == "error":
            raise RuntimeError("status error")
        return {"mission": {"task_id": status_box["task_id"], "state": "RUNNING"}}

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": True, "task_id": "wp-own-g1"},
        waypoints_status=_wp_status,
        pause_waypoints=lambda **kw: pause_calls.append(dict(kw)) or {"accepted": True},
        resume_waypoints=lambda **kw: resume_calls.append(dict(kw)) or {"accepted": True},
        cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="wp-gate",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    try:
        nav = NavigationState(boot_id="b-wpg", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour")
        agent._guide.start_tour(["office", "kitchen"], planner.world_memory, (0.0, 0.0, 0.0, 0.0))
        agent._guide.dispatch_waypoints()
        agent._guide_owner_run_id = run.run_id
        agent._guide_owner_run = run
        agent._guide_motion_active = True
        run.domain_task_id = "wp-own-g1"
        run.domain_task_type = "waypoints"

        status_box["mode"] = "error"
        resume_res = agent.handle_instruction_control("继续导航", expected_run_id=run.run_id)
        assert resume_calls == []
        assert resume_res["accepted"] is False
        assert resume_res.get("reason") == "waypoints_status_error"

        status_box["mode"] = "foreign"
        status_box["task_id"] = "wp-foreign-99"
        pause_res = agent.handle_instruction_control("暂停导航", expected_run_id=run.run_id)

        assert pause_calls == []
        assert resume_calls == []
        assert pause_res["accepted"] is False
        assert "superseded_task_id" in str(pause_res.get("reason") or "")
        assert agent._guide.state is not None
        assert agent._guide.state.waypoint_mission_active is False
        assert agent._guide.state.native_hold is False
    finally:
        agent.stop()
        planner.stop()


# Locally retiring a superseded waypoint mission must report stop_confirmed=False rather than True.
def test_wp_superseded_not_stop_conf(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    cancel_calls: list[dict[str, object]] = []
    wp_client = SimpleNamespace(
        waypoints_status=lambda *a, **kw: {"mission": {"task_id": "wp-other-2", "state": "RUNNING"}},
        cancel_waypoints=lambda **kw: cancel_calls.append(dict(kw)) or {"accepted": True, "stop_confirmed": True},
    )
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.setup()

    try:
        run = agent._new_run("tour")
        run.motion_attempted = True
        run.motion_submitted = True
        run.domain_task_id = "wp-own-sup"
        run.domain_task_type = "waypoints"
        agent._guide.state = GuideState(
            trip_id="trip-sup",
            destination="office",
            mode="escort",
            narration=False,
            stage="escorting",
            task_id="wp-own-sup",
            waypoint_mission_active=True,
            anchor=GuideAnchor(kind="place", label="office", target_xyz=(3.0, 0.0, 0.0), arrival_yaw=0.0),
            waypoints=[GuideWaypoint(x=3.0, y=0.0, z=0.0, yaw=0.0, label="office")],
        )
        agent._guide_owner_run_id = run.run_id
        agent._guide_owner_run = run
        agent._guide_motion_active = True

        cxl = json.loads(agent.cancel_agent_task(run.run_id))
        st = json.loads(agent.get_agent_status())
        assert cancel_calls == []
        assert agent._guide.active is False
        assert cxl["stop_confirmed"] is False
        assert st["stop_confirmed"] is False
    finally:
        agent.stop()


# Pending non-waypoint guide cancel finalizes from terminal status queries without needing a new pose.
def test_pending_cancel_syncs_status(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    status_box = {
        "status": {
            "owned": True,
            "terminal": False,
            "success": False,
            "state": "CANCELLING",
            "stop_confirmed": False,
            "task_id": "nav-sync-1",
        }
    }
    stub_planner = SimpleNamespace(
        instruction_revision=lambda: 1,
        cancel_owned_instruction=lambda _rid, _reason="": True,
        owned_instruction_status=lambda _rid: dict(status_box["status"]),
    )
    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": stub_planner})
    agent.setup()

    try:
        run = agent._new_run("guide office")
        run.planner = stub_planner
        run.motion_attempted = True
        run.motion_submitted = True
        agent._guide.state = GuideState(
            trip_id="trip-sync",
            destination="office",
            mode="escort",
            narration=False,
            stage="escorting",
            task_id="nav-sync-1",
            anchor=GuideAnchor(kind="place", label="office", target_xyz=(3.0, 0.0, 0.0), arrival_yaw=0.0),
            waypoints=[GuideWaypoint(x=3.0, y=0.0, z=0.0, yaw=0.0, label="office")],
        )
        agent._guide_owner_run_id = run.run_id
        agent._guide_owner_run = run
        agent._guide_motion_active = True

        res0 = json.loads(agent.cancel_agent_task(run.run_id))
        assert res0["stop_confirmed"] is False
        assert agent._guide.state.stage == "cancelling"

        status_box["status"] = {
            "owned": True,
            "terminal": True,
            "success": False,
            "state": "CANCELLED",
            "stop_confirmed": True,
            "task_id": "nav-sync-1",
        }
        st1 = json.loads(agent.get_agent_status())
        assert st1["stop_confirmed"] is True
        assert agent._guide.active is False
        assert agent._guide.state.stage == "cancelled"
        assert agent._guide_owner_run_id == ""
    finally:
        agent.stop()


# SUPERSEDED / owned=False planner status must never fabricate stop_confirmed=True.
def test_superseded_ctrl_not_confirmed(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    stub_planner = SimpleNamespace(
        instruction_revision=lambda: 1,
        cancel_owned_instruction=lambda _rid, _reason="": False,
        owned_instruction_status=lambda _rid: {"owned": False, "terminal": True, "success": False, "state": "SUPERSEDED"},
    )
    direct = AgentPlannerModule._control_planner_motion(stub_planner, "run-sup", "cancel", "nav-sup", "cxl")
    assert direct is not None
    assert direct["accepted"] is False
    assert direct["stop_confirmed"] is False
    assert direct["superseded"] is True

    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": stub_planner})
    agent.setup()

    try:
        run = agent._new_run("guide office")
        run.planner = stub_planner
        run.motion_attempted = True
        run.motion_submitted = True
        agent._guide.state = GuideState(
            trip_id="trip-ctrl-sup",
            destination="office",
            mode="escort",
            narration=False,
            stage="escorting",
            task_id="nav-sup",
            anchor=GuideAnchor(kind="place", label="office", target_xyz=(3.0, 0.0, 0.0), arrival_yaw=0.0),
            waypoints=[GuideWaypoint(x=3.0, y=0.0, z=0.0, yaw=0.0, label="office")],
        )
        agent._guide_owner_run_id = run.run_id
        agent._guide_owner_run = run
        agent._guide_motion_active = True

        cxl = json.loads(agent.cancel_agent_task(run.run_id))
        st = json.loads(agent.get_agent_status())
        assert agent._guide.active is False
        assert cxl["stop_confirmed"] is False
        assert st["stop_confirmed"] is False
    finally:
        agent.stop()


# Subsequent follow/domain motion resets guide_stop_confirmed and never short-circuits stop_confirmed=True.
def test_guide_stop_isolated_per_owner(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": True, "task_id": "wp-iso-1"},
        waypoints_status=lambda *a, **kw: {
            "mission": {
                "task_id": "wp-iso-1",
                "state": "SUCCEEDED",
                "stop_confirmed": True,
                "completed_waypoints": 2,
                "skipped_waypoints": 0,
            },
            "completed_waypoints": 2,
            "skipped_waypoints": 0,
        },
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )
    servo = SimpleNamespace(
        start_follow=lambda **_kw: {"accepted": True, "follow_task_id": "fol-1", "product_session_id": "p", "terminal": False},
        get_follow_task=lambda **_kw: {"found": True, "terminal": False, "state": "CANCELLING", "result": None},
        cancel_follow_task=lambda **_kw: {"accepted": True},
    )
    nav_goals = SimpleNamespace(submit_cancel=lambda *_a, **_kw: {"accepted": True})

    planner = SemanticPlannerModule(
        product_session_id="iso-owner",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules(
        {
            "SemanticPlannerModule": planner,
            "nav.waypoints": wp_client,
            "VisualServoModule": servo,
            "nav.goals": nav_goals,
        }
    )
    agent.setup()

    try:
        nav = NavigationState(boot_id="b-iso", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run1 = agent._new_run("tour then follow")
        asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], failure_policy="skip", run=run1))
        assert run1.guide_stop_confirmed is True

        res_follow, used_servo = agent._start_owned_follow(run1, "person", require_confirmation=True)
        assert used_servo is servo and res_follow["accepted"] is True
        assert run1.guide_stop_confirmed is None
        cxl1 = json.loads(agent.cancel_agent_task(run1.run_id))
        st1 = json.loads(agent.get_agent_status())
        assert cxl1["stop_confirmed"] is False
        assert st1["stop_confirmed"] is False

        run2 = agent._new_run("tour then domain nav")
        asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], failure_policy="skip", run=run2))
        assert run2.guide_stop_confirmed is True

        agent._record_domain_task(run2, "start_navigation", {"accepted": True, "task_id": "dom-nav-1"})
        assert run2.guide_stop_confirmed is None
        cxl2 = json.loads(agent.cancel_agent_task(run2.run_id))
        st2 = json.loads(agent.get_agent_status())
        assert cxl2["stop_confirmed"] is False
        assert st2["stop_confirmed"] is False
    finally:
        agent.stop()
        planner.stop()


# Dispatch transport timeout keeps waypoint ownership pending, and blocked-cancel supersession stays unconfirmed.
def test_dispatch_timeout_stays_pending(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": False, "error": "robot not reachable"},
        waypoints_status=lambda *a, **kw: (_ for _ in ()).throw(RuntimeError("robot not reachable")),
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="disp-to",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    try:
        nav = NavigationState(boot_id="b-dto", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour unreachable")
        out = json.loads(
            asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], failure_policy="skip", run=run))
        )
        assert out["execution"].get("dispatch_unknown") is True
        assert run.domain_task_type == "waypoints"
        assert bool(run.domain_task_id)
        assert run.motion_submitted is True
        assert agent._guide.active is True
        assert agent._guide.state is not None and agent._guide.state.stage == "cancelling"

        cxl = json.loads(agent.cancel_agent_task(run.run_id))
        st = json.loads(agent.get_agent_status())
        assert cxl["stop_confirmed"] is False
        assert st["stop_confirmed"] is False

        # Blocked-cancel poll hitting external supersession must also keep stop_confirmed=False.
        agent._guide.state = None
        agent._guide_owner_run_id = ""
        agent._guide_owner_run = None

        def _wp2_status(*_a: object, **_kw: object) -> dict[str, object]:
            if agent._guide.state is not None:
                agent._guide.state.stage = "cancelling"
            agent._guide._blocked_stop_reason = "blocked_obstacle"
            return {"mission": {"task_id": "wp-blk-other", "state": "RUNNING"}}

        wp2_client = SimpleNamespace(
            go_waypoints=lambda *a, **kw: {"accepted": True, "task_id": "wp-blk-own"},
            waypoints_status=_wp2_status,
            pause_waypoints=lambda **kw: {"accepted": True},
            resume_waypoints=lambda **kw: {"accepted": True},
            cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
            skip_waypoint=lambda **kw: {"accepted": True},
        )
        agent._guide.bind_waypoints_client(wp2_client)
        run2 = agent._new_run("tour blocked sup")
        out2 = json.loads(
            asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], failure_policy="skip", run=run2))
        )
        assert out2["execution"].get("superseded") is True or out2["execution"]["state"] in {"FAILED", "CANCELLED"}
        assert run2.guide_stop_confirmed is False
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is False
    finally:
        agent.stop()
        planner.stop()


# Pending waypoint cancellation converges via status polling without re-cancelling or waiting for new poses.
def test_wp_pending_cancel_syncs_status(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    cancel_calls: list[dict[str, object]] = []
    status_box: dict[str, object] = {"mode": "error", "task_id": "wp-pend-1", "state": "RUNNING", "stop_confirmed": None}

    def _wp_status(*_a: object, **_kw: object) -> dict[str, object]:
        if status_box["mode"] == "error":
            raise RuntimeError("offline")
        mission: dict[str, object] = {"task_id": status_box["task_id"], "state": status_box["state"]}
        if status_box["stop_confirmed"] is not None:
            mission["stop_confirmed"] = status_box["stop_confirmed"]
        return {"mission": mission}

    wp_client = SimpleNamespace(
        waypoints_status=_wp_status,
        cancel_waypoints=lambda **kw: cancel_calls.append(dict(kw)) or {"accepted": True, "stop_confirmed": True},
    )
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.setup()

    try:
        def _seed(tid: str) -> Any:
            run = agent._new_run("tour")
            run.motion_attempted = True
            run.motion_submitted = True
            run.domain_task_id = tid
            run.domain_task_type = "waypoints"
            agent._guide.state = GuideState(
                trip_id=f"trip-{tid}",
                destination="office",
                mode="escort",
                narration=False,
                stage="escorting",
                task_id=tid,
                waypoint_mission_active=True,
                anchor=GuideAnchor(kind="place", label="office", target_xyz=(3.0, 0.0, 0.0), arrival_yaw=0.0),
                waypoints=[GuideWaypoint(x=3.0, y=0.0, z=0.0, yaw=0.0, label="office")],
            )
            agent._guide_owner_run_id = run.run_id
            agent._guide_owner_run = run
            agent._guide_motion_active = True
            return run

        run1 = _seed("wp-pend-1")
        res0 = json.loads(agent.cancel_agent_task(run1.run_id))
        assert res0["stop_confirmed"] is False
        assert agent._guide.state.stage == "cancelling"
        assert cancel_calls == []

        status_box["mode"] = "ok"
        status_box["state"] = "CANCELLED"
        st1_wait = json.loads(agent.get_agent_status())
        assert cancel_calls == []
        assert st1_wait["stop_confirmed"] is False
        assert agent._guide.active is False
        assert agent._guide_owner_run_id == ""

        status_box["stop_confirmed"] = True
        st1 = json.loads(agent.get_agent_status())
        assert cancel_calls == []
        assert st1["stop_confirmed"] is True

        status_box["stop_confirmed"] = None
        status_box["mode"] = "error"
        run2 = _seed("wp-pend-2")
        res2 = json.loads(agent.cancel_agent_task(run2.run_id))
        assert res2["stop_confirmed"] is False

        status_box["mode"] = "ok"
        status_box["task_id"] = "wp-other-8"
        status_box["state"] = "RUNNING"
        st2 = json.loads(agent.get_agent_status())
        assert cancel_calls == []
        assert st2["stop_confirmed"] is False
        assert agent._guide.active is False
        assert agent._guide_owner_run_id == ""
    finally:
        agent.stop()


# Unresolved waypoint dispatch or unconfirmed stop blocks overlapping motion on the same AgentRun.
def test_pending_wp_blocks_new_motion(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_calls = {"go": 0}
    status_box: dict[str, object] = {"mode": "error", "state": "CANCELLED"}

    def _go(*_a: object, **_kw: object) -> dict[str, object]:
        wp_calls["go"] += 1
        if status_box["mode"] == "error":
            return {"accepted": False, "error": "robot not reachable"}
        return {"accepted": True, "task_id": "wp-blk-unconf"}

    def _status(*_a: object, **_kw: object) -> dict[str, object]:
        if status_box["mode"] == "error":
            raise RuntimeError("robot not reachable")
        return {"mission": {"task_id": "wp-blk-unconf", "state": status_box["state"]}}

    wp_client = SimpleNamespace(
        go_waypoints=_go,
        waypoints_status=_status,
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="blk-wp",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.goals": SimpleNamespace()})
    planner.setup()
    servo_calls = {"start": 0}
    servo = SimpleNamespace(
        start_follow=lambda **_kw: servo_calls.__setitem__("start", servo_calls["start"] + 1)
        or {"accepted": True, "follow_task_id": "fol-blk", "product_session_id": "p", "terminal": False},
    )
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client, "VisualServoModule": servo})
    agent.setup()

    nav_cmds: list[str] = []
    planner.nav_command.subscribe(nav_cmds.append)

    try:
        nav = NavigationState(boot_id="b-bwp", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour unreachable")
        out = json.loads(asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run)))
        assert out["execution"].get("dispatch_unknown") is True
        assert wp_calls["go"] == 1

        sub_res = json.loads(asyncio.run(agent._submit_motion(run, instruction="find desk")))
        nav_res = json.loads(asyncio.run(agent._tool_navigate_to(2.0, 0.0, 0.0, run=run)))
        fol_res, used_servo = agent._start_owned_follow(run, "person", require_confirmation=True)
        g_res = json.loads(asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run)))
        assert sub_res["accepted"] is False and sub_res["reason"] == "waypoint_mission_pending"
        assert nav_res["accepted"] is False and nav_res["reason"] == "waypoint_mission_pending"
        assert fol_res["accepted"] is False and fol_res["reason"] == "waypoint_mission_pending"
        assert used_servo is None
        assert g_res["accepted"] is False and g_res["reason"] == "waypoint_mission_pending"
        assert nav_cmds == []
        assert servo_calls["start"] == 0
        assert wp_calls["go"] == 1

        # Even after guide retires, an explicit stop_confirmed=False tour blocks new motion on that run.
        agent._guide.state = None
        agent._guide_owner_run_id = ""
        agent._guide_owner_run = None
        status_box["mode"] = "ok"
        wp_client.waypoints_status = lambda *_a, **_kw: {
            "mission": {"task_id": "wp-blk-unconf", "state": "CANCELLED", "stop_confirmed": False}
        }
        run2 = agent._new_run("cancelled without confirm")
        asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run2))
        assert run2.guide_stop_confirmed is False
        sub2 = json.loads(asyncio.run(agent._submit_motion(run2, instruction="find desk")))
        fol2, _ = agent._start_owned_follow(run2, "person", require_confirmation=True)
        g2 = json.loads(asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run2)))
        assert sub2["reason"] == "waypoint_mission_pending"
        assert fol2["reason"] == "waypoint_mission_pending"
        assert g2["reason"] == "waypoint_mission_pending"
    finally:
        agent.stop()
        planner.stop()


# Gateway CANCELLED responses without stop_confirmed wait for NavigationState convergence before admission.
def test_wp_gateway_cancel_nav_sync(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_box: dict[str, object] = {"state": "RUNNING", "stop_confirmed": None}

    def _wp_status(*_a: object, **_kw: object) -> dict[str, object]:
        mission: dict[str, object] = {
            "task_id": "wp-gw-1",
            "state": wp_box["state"],
            "completed_waypoints": 0,
            "skipped_waypoints": 0,
        }
        if wp_box["stop_confirmed"] is not None:
            mission["stop_confirmed"] = wp_box["stop_confirmed"]
        return {"mission": mission}

    def _wp_cancel(**_kw: object) -> dict[str, object]:
        wp_box["state"] = "CANCELLED"
        # Mirror gateway_rt POST /nav/waypoints/cancel: state flips without stop_confirmed.
        return {"accepted": True, "task_id": "wp-gw-1", "state": "CANCELLED"}

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": True, "task_id": "wp-gw-1"},
        waypoints_status=_wp_status,
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=_wp_cancel,
        skip_waypoint=lambda **kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="gw-cxl",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    try:
        nav1 = NavigationState(
            boot_id="b-gw", map_id="office", map_content_epoch=1, sequence=1,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        planner.navigation_state._deliver(nav1)
        agent.navigation_state._deliver(nav1)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour office kitchen")

        async def _drive() -> dict[str, object]:
            task = asyncio.create_task(agent._tool_guide_to(destinations=["office", "kitchen"], run=run))
            for _ in range(50):
                if agent._guide.state is not None and agent._guide.state.waypoint_mission_active:
                    break
                await asyncio.sleep(0.02)
            nav2 = NavigationState(
                boot_id="b-gw", map_id="office", map_content_epoch=1, sequence=2,
                lifecycle_state=int(NavigationLifecycle.EXECUTING),
            )
            planner.navigation_state._deliver(nav2)
            agent.navigation_state._deliver(nav2)
            cxl = json.loads(agent.cancel_agent_task(run.run_id))
            try:
                await asyncio.wait_for(task, timeout=2.0)
            except asyncio.CancelledError:
                pass
            return cxl

        cxl = asyncio.run(_drive())
        assert cxl["stop_confirmed"] is False

        # First poll retires inactive waypoint mission after seeing gateway CANCELLED without stop_confirmed.
        st_exec = json.loads(agent.get_agent_status())
        assert st_exec["stop_confirmed"] is False
        assert agent._guide.active is False
        admit_blocked = json.loads(agent.run_agent_task("new task"))
        assert admit_blocked["accepted"] is False and admit_blocked["reason"] == "stop_unconfirmed"

        # Explicit stop_confirmed=False stays unconfirmed even if NavigationState reaches CANCELLED.
        wp_box["stop_confirmed"] = False
        nav3 = NavigationState(
            boot_id="b-gw", map_id="office", map_content_epoch=1, sequence=3,
            lifecycle_state=int(NavigationLifecycle.CANCELLED),
        )
        agent.navigation_state._deliver(nav3)
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is False

        # Once gateway omits stop_confirmed and NavigationState reports terminal IDLE, admission unblocks.
        wp_box["stop_confirmed"] = None
        nav4 = NavigationState(
            boot_id="b-gw", map_id="office", map_content_epoch=1, sequence=4,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        agent.navigation_state._deliver(nav4)
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True
        admit_ok = json.loads(agent.run_agent_task("new task"))
        assert admit_ok["accepted"] is True
    finally:
        agent.stop()
        planner.stop()


# Deferred waypoint cancel retries cancel_waypoints once when status recovers as active without new poses.
def test_pending_wp_retries_cancel(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    cancel_calls: list[dict[str, object]] = []
    box: dict[str, object] = {"mode": "error", "state": "RUNNING", "stop_confirmed": False}

    def _wp_status(*_a: object, **_kw: object) -> dict[str, object]:
        if box["mode"] == "error":
            raise RuntimeError("offline")
        mission: dict[str, object] = {"task_id": "wp-retry-1", "state": box["state"]}
        if box["stop_confirmed"] is not None:
            mission["stop_confirmed"] = box["stop_confirmed"]
        return {"mission": mission}

    wp_client = SimpleNamespace(
        waypoints_status=_wp_status,
        cancel_waypoints=lambda **kw: cancel_calls.append(dict(kw))
        or {"accepted": True, "stop_confirmed": False},
    )
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.setup()

    try:
        run = agent._new_run("tour retry")
        run.motion_attempted = True
        run.motion_submitted = True
        run.domain_task_id = "wp-retry-1"
        run.domain_task_type = "waypoints"
        agent._guide.state = GuideState(
            trip_id="trip-retry",
            destination="office",
            mode="escort",
            narration=False,
            stage="escorting",
            task_id="wp-retry-1",
            waypoint_mission_active=True,
            anchor=GuideAnchor(kind="place", label="office", target_xyz=(3.0, 0.0, 0.0), arrival_yaw=0.0),
            waypoints=[GuideWaypoint(x=3.0, y=0.0, z=0.0, yaw=0.0, label="office")],
        )
        agent._guide_owner_run_id = run.run_id
        agent._guide_owner_run = run
        agent._guide_motion_active = True

        res0 = json.loads(agent.cancel_agent_task(run.run_id))
        assert res0["stop_confirmed"] is False
        assert cancel_calls == []
        assert agent._guide.state.stage == "cancelling"

        box["mode"] = "ok"
        box["stop_confirmed"] = None
        st1 = json.loads(agent.get_agent_status())
        assert st1["stop_confirmed"] is False
        assert len(cancel_calls) == 1

        # Already-accepted cancel_waypoints must not be re-dispatched on repeated active polls.
        st2 = json.loads(agent.get_agent_status())
        assert st2["stop_confirmed"] is False
        assert len(cancel_calls) == 1

        box["state"] = "CANCELLED"
        box["stop_confirmed"] = True
        st3 = json.loads(agent.get_agent_status())
        assert st3["stop_confirmed"] is True
        assert len(cancel_calls) == 1
        assert agent._guide.active is False
    finally:
        agent.stop()


# Mixed nav -> waypoint tour -> nav updates planner_revision cleanly unless planner is superseded.
def test_mixed_nav_wp_no_superseded(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_box = {"polls": 0, "supersede_after_dispatch": False}

    def _wp_status(*_a: object, **_kw: object) -> dict[str, object]:
        wp_box["polls"] += 1
        if wp_box["supersede_after_dispatch"] and wp_box["polls"] == 1:
            planner.submit_owned_instruction("foreign task", owner_id="foreign-run")
        return {
            "mission": {
                "task_id": "wp-mix-1",
                "state": "SUCCEEDED",
                "stop_confirmed": True,
                "completed_waypoints": 2,
                "skipped_waypoints": 0,
            }
        }

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": True, "task_id": "wp-mix-1"},
        waypoints_status=_wp_status,
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="mix-rev",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.goals": SimpleNamespace()})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    seq = {"n": 1}

    def _on_cmd(raw: str) -> None:
        cmd = json.loads(raw)
        if str(cmd.get("action") or "") == "cancel":
            return
        seq["n"] += 1
        planner.navigation_goal_status._deliver(
            NavigationGoalStatus(
                ts=time.time(),
                frame_id="map",
                boot_id="b-mix",
                sequence=seq["n"],
                task_id=str(cmd.get("task_id") or ""),
                request_id=str(cmd.get("request_id") or ""),
                state=NavigationGoalState.REACHED,
            )
        )

    planner.nav_command.subscribe(_on_cmd)

    try:
        nav = NavigationState(boot_id="b-mix", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run1 = agent._new_run("nav then tour then nav")
        res_a = json.loads(asyncio.run(agent._tool_navigate_to(2.0, 0.0, 0.0, run=run1)))
        assert res_a["success"] is True
        tour_a = json.loads(asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run1)))
        assert tour_a["execution"]["state"] == "SUCCEEDED"
        res_b = json.loads(asyncio.run(agent._tool_navigate_to(3.0, 0.0, 0.0, run=run1)))
        assert res_b["success"] is True

        wp_box["polls"] = 0
        wp_box["supersede_after_dispatch"] = True
        run2 = agent._new_run("real planner supersession during tour")
        assert json.loads(asyncio.run(agent._tool_navigate_to(2.0, 0.0, 0.0, run=run2)))["success"] is True
        asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run2))
        with pytest.raises(asyncio.CancelledError):
            asyncio.run(agent._tool_navigate_to(3.0, 0.0, 0.0, run=run2))
    finally:
        agent.stop()
        planner.stop()


# Superseded waypoint and planner runs reconcile stop_confirmed=True once the superseding motion terminates.
def test_superseded_reconciles_stop(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_box: dict[str, object] = {"task_id": "wp-other-5", "state": "RUNNING"}

    wp_client = SimpleNamespace(
        waypoints_status=lambda *a, **kw: {"mission": {"task_id": wp_box["task_id"], "state": wp_box["state"]}},
        cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="sup-rec",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.goals": SimpleNamespace()})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    foreign_cmds: list[dict[str, object]] = []
    planner.nav_command.subscribe(lambda raw: foreign_cmds.append(json.loads(raw)))

    try:
        nav1 = NavigationState(
            boot_id="b-sr", map_id="office", map_content_epoch=1, sequence=1,
            lifecycle_state=int(NavigationLifecycle.EXECUTING),
        )
        planner.navigation_state._deliver(nav1)
        agent.navigation_state._deliver(nav1)

        run1 = agent._new_run("wp superseded")
        run1.motion_attempted = True
        run1.motion_submitted = True
        run1.domain_task_id = "wp-own-5"
        run1.domain_task_type = "waypoints"
        agent._guide.state = GuideState(
            trip_id="trip-sr-1",
            destination="office",
            mode="escort",
            narration=False,
            stage="escorting",
            task_id="wp-own-5",
            waypoint_mission_active=True,
            anchor=GuideAnchor(kind="place", label="office", target_xyz=(3.0, 0.0, 0.0), arrival_yaw=0.0),
            waypoints=[GuideWaypoint(x=3.0, y=0.0, z=0.0, yaw=0.0, label="office")],
        )
        agent._guide_owner_run_id = run1.run_id
        agent._guide_owner_run = run1
        agent._guide_motion_active = True

        cxl1 = json.loads(agent.cancel_agent_task(run1.run_id))
        assert cxl1["stop_confirmed"] is False
        assert json.loads(agent.run_agent_task("after wp sup"))["reason"] == "stop_unconfirmed"

        # Superseding waypoint task still RUNNING keeps stop_confirmed=False even if NavigationState goes IDLE.
        nav2 = NavigationState(
            boot_id="b-sr", map_id="office", map_content_epoch=1, sequence=2,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        agent.navigation_state._deliver(nav2)
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is False

        wp_box["state"] = "SUCCEEDED"
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True

        # Planner-backed fallback supersession waits for both superseding goal completion and NavigationState stop.
        admit2 = json.loads(agent.run_agent_task("planner sup"))
        assert admit2["accepted"] is True
        run2 = agent._active_run
        assert run2 is not None
        now = time.time()
        nav3 = NavigationState(
            boot_id="b-sr", map_id="office", map_content_epoch=1, sequence=3,
            lifecycle_state=int(NavigationLifecycle.EXECUTING),
        )
        planner.navigation_state._deliver(nav3)
        agent.navigation_state._deliver(nav3)
        agent._guide.bind_waypoints_client(None)
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        async def _drive_sup() -> None:
            task = asyncio.create_task(agent._tool_guide_to(destination="office", run=run2))
            for _ in range(50):
                if foreign_cmds:
                    break
                await asyncio.sleep(0.02)
            assert foreign_cmds
            planner.submit_owned_pose(
                PoseStamped(Pose(Vector3(9.0, 0.0, 0.0)), frame_id="map", ts=now),
                "foreign goal",
                "foreign-owner",
            )
            with pytest.raises(asyncio.CancelledError):
                await asyncio.wait_for(task, timeout=2.0)

        asyncio.run(_drive_sup())
        run2.cancelled, run2.state = True, "cancelled"
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is False
        assert json.loads(agent.run_agent_task("blocked during foreign"))["reason"] == "stop_unconfirmed"

        # Terminal foreign goal + stopped NavigationState converges planner supersession cleanly.
        foreign_last = foreign_cmds[-1]
        planner.navigation_goal_status._deliver(
            NavigationGoalStatus(
                ts=now + 1.0,
                frame_id="map",
                boot_id="b-sr",
                sequence=4,
                task_id=str(foreign_last.get("task_id") or ""),
                request_id=str(foreign_last.get("request_id") or ""),
                state=NavigationGoalState.CANCELLED,
            )
        )
        nav4 = NavigationState(
            boot_id="b-sr", map_id="office", map_content_epoch=1, sequence=4,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        planner.navigation_state._deliver(nav4)
        agent.navigation_state._deliver(nav4)
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True
        assert json.loads(agent.run_agent_task("admitted after stop"))["accepted"] is True
    finally:
        agent.stop()
        planner.stop()


# Set-of-Mark Scout context, calibrated distortion, visible boxes, and marker navigation work end-to-end.
def test_vln_som_scout_and_marker_nav(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    planner = SemanticPlannerModule(
        product_session_id="vln-som",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.goals": SimpleNamespace()})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=True, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    seq = {"n": 1}

    def _on_cmd(raw: str) -> None:
        cmd = json.loads(raw)
        if str(cmd.get("action") or "") == "cancel":
            return
        seq["n"] += 1
        planner.navigation_goal_status._deliver(
            NavigationGoalStatus(
                ts=time.time(),
                frame_id="map",
                boot_id="b-vln",
                sequence=seq["n"],
                task_id=str(cmd.get("task_id") or ""),
                request_id=str(cmd.get("request_id") or ""),
                state=NavigationGoalState.REACHED,
            )
        )

    planner.nav_command.subscribe(_on_cmd)

    calls: list[list[dict[str, Any]]] = []

    class _VisionLlm:
        supports_vision = True

        async def chat_with_tools(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> dict[str, Any]:
            del tools
            calls.append(list(messages))
            if len(calls) == 1:
                return {
                    "tool_calls": [
                        {
                            "id": "tc-m1",
                            "type": "function",
                            "function": {"name": "point_to_navigate", "arguments": json.dumps({"marker": 1})},
                        }
                    ]
                }
            return {
                "tool_calls": [
                    {
                        "id": "tc-done",
                        "type": "function",
                        "function": {"name": "done", "arguments": json.dumps({"summary": "marker reached", "success": True})},
                    }
                ]
            }

    agent._llm_client = _VisionLlm()

    try:
        nav = NavigationState(boot_id="b-vln", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)

        ts = time.time()
        det = Detection3D(
            id="cup-vln",
            label="cup",
            confidence=0.9,
            position=Vector3(2.0, 0.0, 0.5),
            bbox_2d=[140, 100, 180, 140],
            ts=ts,
        )
        obs = _u16_obs(ts, 1, session_id="vln-som", detections=(det,), box=(140, 100, 180, 140))
        planner.observation._deliver(obs)
        agent.observation._deliver(obs)

        ctx = agent._agent_context()
        assert ctx["camera_distortion"] is not None
        assert float(ctx["camera_distortion"][0]) == pytest.approx(0.04, abs=1e-6)
        assert ctx["visible_boxes"] == [{"label": "cup", "bbox_px": [140.0, 100.0, 180.0, 140.0]}]
        assert callable(ctx["taboo_penalty_fn"])

        # on_nav_failure records spatial failures once and rejects non-spatial or already-covered spots.
        agent._record_agent_nav_failure((4.0, 5.0), "navigate_to_failed")
        assert len(agent._metacognition.active_taboo_zones()) == 1
        rec_calls = {"n": 0}
        orig_rec = agent._metacognition.record_failure
        agent._metacognition.record_failure = lambda *a, **kw: rec_calls.__setitem__("n", rec_calls["n"] + 1) or orig_rec(*a, **kw)
        agent._record_agent_nav_failure((4.1, 5.0), "point_to_navigate_failed")
        agent._record_agent_nav_failure((8.0, 8.0), "navigation_unavailable")
        assert rec_calls["n"] == 0
        agent._metacognition.record_failure = orig_rec

        scout_kw: list[dict[str, Any]] = []
        orig_observe = agent._scout.observe

        def _spy_observe(*args: Any, **kwargs: Any) -> Any:
            scout_kw.append(dict(kwargs))
            return orig_observe(*args, **kwargs)

        monkeypatch.setattr(agent._scout, "observe", _spy_observe)

        run = agent._new_run("walk past hallway to cup")
        state = asyncio.run(agent._run_agent_loop(run.instruction, run=run))
        assert state is not None and state.completed is True and not state.failure_reason
        assert run.motion_success is True
        assert len(calls) >= 2
        assert scout_kw and scout_kw[0].get("D") is not None
        assert scout_kw[0].get("extra_boxes") == [{"label": "cup", "bbox_px": [140.0, 100.0, 180.0, 140.0]}]
        assert callable(scout_kw[0].get("taboo_penalty_fn"))

        first_sys = [str(m.get("content") or "") for m in calls[0] if m.get("role") == "system"]
        assert any(s.startswith("[SCOUT ") for s in first_sys)
        assert any(
            m.get("role") == "user"
            and isinstance(m.get("content"), list)
            and any(isinstance(part, dict) and part.get("type") == "image_url" for part in m["content"])
            for m in calls[0]
        )
        tool_msgs = [json.loads(str(m.get("content") or "{}")) for m in calls[1] if m.get("role") == "tool"]
        assert any(t.get("ok") is True and t.get("marker") == 1 and "goal_xy" in t for t in tool_msgs)
    finally:
        agent.stop()
        planner.stop()


# Free-VLN pose oscillation populates bounded critic alerts, wakes ScoutNav, and clears on map reset.
def test_vln_loop_oscillation_wakes(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=True, persist_conversations=False)
    agent.setup()

    try:
        agent.navigation_state._deliver(NavigationState(boot_id="b-osc", map_id="office", map_content_epoch=1, sequence=1))
        run = agent._new_run("explore exit")
        run.state = "running"

        pts = [(0.0, 0.0), (2.6, 0.0), (0.1, 0.0), (2.7, 0.0), (0.05, 0.0)]
        for idx, (px, py) in enumerate(pts):
            agent.robot_pose._deliver(
                PoseStamped(Pose(Vector3(px, py, 0.0), Quaternion.from_yaw(0.0)), frame_id="map", ts=100.0 + 2.0 * idx)
            )

        alerts = list(agent._latest_critic_alerts)
        assert 1 <= len(alerts) <= 4
        assert any(a.get("kind") == "oscillation" and a.get("reason") == "vln_oscillation_detected" for a in alerts)

        obs = _u16_obs(108.0, 1, rx=0.05, ry=0.0, session_id="vln-osc")
        agent.observation._deliver(obs)
        ctx = agent._agent_context()
        assert ctx["critic_alerts"] == alerts

        # Duplicate reason/ts does not add another entry even if diagnose_oscillation repeats it; cap stays 4.
        first_alert = dict(alerts[0])
        agent._metacognition.diagnose_oscillation = lambda **_kw: first_alert
        agent._apply_robot_pose(PoseStamped(Pose(Vector3(0.05, 0.0, 0.0)), frame_id="map", ts=first_alert["ts"]))
        assert len(agent._latest_critic_alerts) == len(alerts) <= 4
        for step_i in range(5):
            agent._metacognition.diagnose_oscillation = lambda s=step_i, **_kw: {
                "kind": "oscillation",
                "reason": "vln_oscillation_detected",
                "center_xy": [0.0, 0.0],
                "reversals": 2 + s,
                "ts": 200.0 + s,
            }
            agent._apply_robot_pose(PoseStamped(Pose(Vector3(0.05, 0.0, 0.0)), frame_id="map", ts=200.0 + step_i))
        assert len(agent._latest_critic_alerts) == 4
        assert agent._latest_critic_alerts[-1]["ts"] == 204.0

        agent._scout.observe(
            ctx["camera_image"],
            ctx["depth_image"],
            ctx["camera_intrinsics"],
            ctx["cam_to_world"],
            robot_xy=(ctx["robot_x"], ctx["robot_y"]),
            ts=108.0,
        )
        pkt = agent._scout.observe(
            ctx["camera_image"],
            ctx["depth_image"],
            ctx["camera_intrinsics"],
            ctx["cam_to_world"],
            robot_xy=(ctx["robot_x"], ctx["robot_y"]),
            ts=108.2,
            critic_alerts=ctx["critic_alerts"],
        )
        assert pkt.should_think is True
        assert pkt.reason == "critic_alert"

        agent._clear_navigation_context("map_cleared")
        assert agent._latest_critic_alerts == []
    finally:
        agent.stop()


# Starting a new Agent run resets Scout + critic alerts and clears transient pose oscillation state.
def test_vln_run_resets_scout_state(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=True, persist_conversations=False)
    agent.setup()

    seen_scout: list[str] = []

    class _RunLlm:
        async def chat_with_tools(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> dict[str, Any]:
            del tools
            for msg in messages:
                content = str(msg.get("content") or "")
                if msg.get("role") == "system" and content.startswith("[SCOUT "):
                    seen_scout.append(content)
            return {
                "tool_calls": [
                    {
                        "id": f"tc-done-{len(seen_scout)}",
                        "type": "function",
                        "function": {"name": "done", "arguments": json.dumps({"summary": "done", "success": True})},
                    }
                ]
            }

    agent._llm_client = _RunLlm()

    try:
        agent.navigation_state._deliver(NavigationState(boot_id="b-rst", map_id="office", map_content_epoch=1, sequence=1))
        obs1 = _u16_obs(time.time(), 1, session_id="vln-rst")
        agent.observation._deliver(obs1)

        agent._metacognition.record_failure((9.0, 9.0), ts=obs1.source_ts, reason="blocked")
        agent._latest_critic_alerts.append({"kind": "oscillation", "reason": "stale_alert", "ts": 1.0})
        run1 = agent._new_run("run 1")
        run1.requires_execution_evidence = False
        asyncio.run(agent._run_agent_loop(run1.instruction, run=run1))
        assert seen_scout and "reason=initial_orientation" in seen_scout[0]
        assert agent._latest_critic_alerts == []

        # Pollute scout steps, alerts, and pose oscillation before Run 2; Run 2 still starts fresh while preserving taboo.
        obs2 = _u16_obs(time.time() + 1.0, 2, session_id="vln-rst")
        agent.observation._deliver(obs2)
        agent._scout.observe(
            obs2.image.to_bgr().data,
            agent._observation_depth,
            agent._camera_intrinsics,
            obs2.map_from_camera,
            robot_xy=(0.0, 0.0),
            ts=obs2.source_ts + 0.1,
        )
        agent._latest_critic_alerts.append({"kind": "oscillation", "reason": "stale_between_runs", "ts": obs2.source_ts})
        agent._metacognition.observe_pose((0.0, 0.0), ts=obs2.source_ts + 0.1)
        agent._metacognition.observe_pose((3.0, 0.0), ts=obs2.source_ts + 0.2)
        agent._metacognition.observe_pose((0.0, 0.0), ts=obs2.source_ts + 0.3)

        seen_scout.clear()
        run2 = agent._new_run("run 2")
        run2.requires_execution_evidence = False
        st2 = asyncio.run(agent._run_agent_loop(run2.instruction, run=run2))
        assert st2 is not None and st2.completed is True and not st2.failure_reason
        assert seen_scout and "reason=initial_orientation" in seen_scout[0]
        assert agent._latest_critic_alerts == []
        assert agent._metacognition.diagnose_oscillation(ts=obs2.source_ts + 0.4) is None
        assert agent._metacognition.penalty_at(9.0, 9.0, now_ts=obs2.source_ts + 0.4) < -0.1
    finally:
        agent.stop()


# Stale pre-dispatch IDLE NavigationState cannot confirm a gateway CANCELLED stop without stop_confirmed.
def test_stale_idle_wp_cancel_blocked(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_box = {"state": "RUNNING"}

    def _wp_cancel(**_kw: object) -> dict[str, object]:
        wp_box["state"] = "CANCELLED"
        return {"accepted": True, "task_id": "wp-stale-1", "state": "CANCELLED"}

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": True, "task_id": "wp-stale-1"},
        waypoints_status=lambda *a, **kw: {"mission": {"task_id": "wp-stale-1", "state": wp_box["state"]}},
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=_wp_cancel,
        skip_waypoint=lambda **kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="stale-idle",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    try:
        nav1 = NavigationState(
            boot_id="b-si", map_id="office", map_content_epoch=1, sequence=1,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        planner.navigation_state._deliver(nav1)
        agent.navigation_state._deliver(nav1)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour stale idle")

        async def _drive() -> dict[str, object]:
            task = asyncio.create_task(agent._tool_guide_to(destinations=["office", "kitchen"], run=run))
            for _ in range(50):
                if agent._guide.state is not None and agent._guide.state.waypoint_mission_active:
                    break
                await asyncio.sleep(0.02)
            # Cancel before EXECUTING arrives: pre-dispatch IDLE (seq=1) must not confirm stop.
            cxl = json.loads(agent.cancel_agent_task(run.run_id))
            try:
                await asyncio.wait_for(task, timeout=2.0)
            except asyncio.CancelledError:
                pass
            return cxl

        cxl = asyncio.run(_drive())
        assert cxl["stop_confirmed"] is False
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is False
        assert json.loads(agent.run_agent_task("blocked on stale idle"))["reason"] == "stop_unconfirmed"

        # Fresh terminal NavigationState advances sequence past dispatch and unlocks admission.
        nav2 = NavigationState(
            boot_id="b-si", map_id="office", map_content_epoch=1, sequence=2,
            lifecycle_state=int(NavigationLifecycle.CANCELLED),
        )
        agent.navigation_state._deliver(nav2)
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True
        assert json.loads(agent.run_agent_task("admitted on fresh nav"))["accepted"] is True
    finally:
        agent.stop()
        planner.stop()


# SUCCEEDED waypoint tour without stop confirmation refuses done(), archive, and next task until confirmed.
def test_unconfirmed_succeed_blocks_done(tmp_path, monkeypatch: pytest.MonkeyPatch) -> None:
    from decision.tasks.conversation import ConversationError

    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": True, "task_id": "wp-uc-1"},
        waypoints_status=lambda *a, **kw: {
            "mission": {
                "task_id": "wp-uc-1",
                "state": "SUCCEEDED",
                "completed_waypoints": 2,
                "skipped_waypoints": 0,
            }
        },
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="uc-done",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(
        llm_backend="mock",
        waypoints_client=wp_client,
        conversation_db_path=str(tmp_path / "conv.db"),
    )
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    try:
        nav1 = NavigationState(
            boot_id="b-uc", map_id="office", map_content_epoch=1, sequence=1,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        planner.navigation_state._deliver(nav1)
        agent.navigation_state._deliver(nav1)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour office kitchen")
        out = json.loads(asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run)))
        assert out["execution"]["state"] == "SUCCEEDED"
        assert run.guide_stop_confirmed is False
        refusal = agent._check_run_completion(run)
        assert refusal is not None and "not confirmed" in refusal

        run.state = "done"
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is False
        assert json.loads(agent.run_agent_task("after unconfirmed done"))["reason"] == "stop_unconfirmed"

        store = agent._conversation_store()
        cid = store.create()["conversation_id"]
        turn = store.accept(cid, "m1", "tour", None)[0]
        store.append(cid, turn["turn_id"], "assistant", "Done.")
        store.finish(cid, turn["turn_id"], state="completed", kind="reply", text="Done.", model_items=[])
        store.bind_run(cid, turn["turn_id"], run.run_id)
        with pytest.raises(ConversationError, match="conversation_active"):
            agent.update_conversation(cid, archived=True)
        assert agent.get_conversation(cid)["active_run"] is not None

        # Fresh IDLE NavigationState confirms stop even on a run marked "done" and unlocks archive + new task.
        nav2 = NavigationState(
            boot_id="b-uc", map_id="office", map_content_epoch=1, sequence=2,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        agent.navigation_state._deliver(nav2)
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True
        assert agent.get_conversation(cid)["active_run"] is None
        assert agent.update_conversation(cid, archived=True)["archived"] is True
        assert json.loads(agent.run_agent_task("after confirmed done"))["accepted"] is True
    finally:
        agent.stop()
        planner.stop()


# Delayed waypoint stop reconciles automatically on terminal NavigationState or next motion admission.
def test_delayed_wp_reconciles_auto(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_box: dict[str, object] = {"stop_confirmed": None}

    def _wp_status(*_a: object, **_kw: object) -> dict[str, object]:
        mission: dict[str, object] = {
            "task_id": "wp-auto-1",
            "state": "SUCCEEDED",
            "completed_waypoints": 2,
            "skipped_waypoints": 0,
        }
        if wp_box["stop_confirmed"] is not None:
            mission["stop_confirmed"] = wp_box["stop_confirmed"]
        return {"mission": mission}

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": True, "task_id": "wp-auto-1"},
        waypoints_status=_wp_status,
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="auto-rec",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.goals": SimpleNamespace()})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    seq = {"n": 1}

    def _on_cmd(raw: str) -> None:
        cmd = json.loads(raw)
        if str(cmd.get("action") or "") == "cancel":
            return
        seq["n"] += 1
        planner.navigation_goal_status._deliver(
            NavigationGoalStatus(
                ts=time.time(),
                frame_id="map",
                boot_id="b-auto",
                sequence=seq["n"],
                task_id=str(cmd.get("task_id") or ""),
                request_id=str(cmd.get("request_id") or ""),
                state=NavigationGoalState.REACHED,
            )
        )

    planner.nav_command.subscribe(_on_cmd)

    try:
        nav1 = NavigationState(
            boot_id="b-auto", map_id="office", map_content_epoch=1, sequence=1,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        planner.navigation_state._deliver(nav1)
        agent.navigation_state._deliver(nav1)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        # Case A: terminal NavigationState reconciles guide_stop_confirmed without polling get_agent_status().
        run1 = agent._new_run("auto nav state")
        asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run1))
        assert run1.guide_stop_confirmed is False
        nav2 = NavigationState(
            boot_id="b-auto", map_id="office", map_content_epoch=1, sequence=2,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        agent.navigation_state._deliver(nav2)
        assert run1.guide_stop_confirmed is True
        res1 = json.loads(asyncio.run(agent._tool_navigate_to(2.0, 0.0, 0.0, run=run1)))
        assert res1["success"] is True

        # Case B: updated waypoints_status reconciles on next tool admission even without NavigationState change.
        wp_box["stop_confirmed"] = None
        run2 = agent._new_run("auto tool admission")
        asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run2))
        assert run2.guide_stop_confirmed is False
        wp_box["stop_confirmed"] = True
        assert agent._waypoint_motion_pending(run2) is False
        assert run2.guide_stop_confirmed is True
        res2 = json.loads(asyncio.run(agent._tool_navigate_to(3.0, 0.0, 0.0, run=run2)))
        assert res2["success"] is True

        wp_box["stop_confirmed"] = None
        run3 = agent._new_run("direct tool admission")
        asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run3))
        assert run3.guide_stop_confirmed is False
        wp_box["stop_confirmed"] = True
        res3 = json.loads(asyncio.run(agent._tool_navigate_to(3.5, 0.0, 0.0, run=run3)))
        assert res3["success"] is True
    finally:
        agent.stop()
        planner.stop()


# Oscillation alerts expire once robot leaves the trap (>1.4m) or after the 16s window, restoring cruise throttling.
def test_oscillation_alert_expires_clean(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=True, persist_conversations=False)
    agent.setup()

    try:
        agent.navigation_state._deliver(NavigationState(boot_id="b-exp", map_id="office", map_content_epoch=1, sequence=1))
        run = agent._new_run("escape trap")
        run.state = "running"

        pts = [(0.0, 0.0), (2.6, 0.0), (0.1, 0.0), (2.7, 0.0), (0.05, 0.0)]
        for idx, (px, py) in enumerate(pts):
            agent.robot_pose._deliver(
                PoseStamped(Pose(Vector3(px, py, 0.0), Quaternion.from_yaw(0.0)), frame_id="map", ts=100.0 + 2.0 * idx)
            )
        assert any(a.get("kind") == "oscillation" for a in agent._latest_critic_alerts)

        # Leaving the trap (>1.4m from oscillation center) clears the alert and restores cruise skipping.
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(4.5, 0.0, 0.0)), frame_id="map", ts=109.0))
        assert agent._latest_critic_alerts == []

        obs = _u16_obs(109.0, 1, rx=4.5, ry=0.0, session_id="vln-exp")
        agent.observation._deliver(obs)
        ctx = agent._agent_context()
        assert ctx["critic_alerts"] == []
        agent._scout.observe(
            ctx["camera_image"],
            ctx["depth_image"],
            ctx["camera_intrinsics"],
            ctx["cam_to_world"],
            robot_xy=(4.5, 0.0),
            ts=109.0,
        )
        cruise_pkt = agent._scout.observe(
            ctx["camera_image"],
            ctx["depth_image"],
            ctx["camera_intrinsics"],
            ctx["cam_to_world"],
            robot_xy=(4.8, 0.0),
            ts=109.5,
            critic_alerts=ctx["critic_alerts"],
        )
        assert cruise_pkt.should_think is False

        # Staying nearby also prunes oscillation alerts once age exceeds 16s.
        agent._latest_critic_alerts.append(
            {"kind": "oscillation", "reason": "vln_oscillation_detected", "center_xy": [4.8, 0.0], "reversals": 2, "ts": 110.0}
        )
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(4.9, 0.0, 0.0)), frame_id="map", ts=127.0))
        assert agent._latest_critic_alerts == []
    finally:
        agent.stop()


# Map clear cancelling a non-guide semantic goal still confirms stop once fresh terminal NavigationState arrives.
def test_map_clear_confirms_stop(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    planner = SemanticPlannerModule(
        product_session_id="mc-stop",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.goals": SimpleNamespace()})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    cmds: list[dict[str, object]] = []
    planner.nav_command.subscribe(lambda raw: cmds.append(json.loads(raw)))

    try:
        nav1 = NavigationState(
            boot_id="b-mc", map_id="office", map_content_epoch=1, sequence=1,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        planner.navigation_state._deliver(nav1)
        agent.navigation_state._deliver(nav1)
        now = time.time()
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("go to 4 0")

        async def _drive_clear() -> None:
            task = asyncio.create_task(agent._tool_navigate_to(4.0, 0.0, 0.0, run=run))
            await _wait_cmd(cmds, task)
            nav_exec = NavigationState(
                boot_id="b-mc", map_id="office", map_content_epoch=1, sequence=2,
                lifecycle_state=int(NavigationLifecycle.EXECUTING),
            )
            planner.navigation_state._deliver(nav_exec)
            agent.navigation_state._deliver(nav_exec)
            # Clear planner first (wipes _instruction_owner -> SUPERSEDED), then agent.
            planner.reset_for_map_clear("map_cleared")
            agent.reset_for_map_clear("map_cleared")
            try:
                await asyncio.wait_for(task, timeout=2.0)
            except asyncio.CancelledError:
                pass

        asyncio.run(_drive_clear())
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is False
        assert json.loads(agent.run_agent_task("blocked before fresh idle"))["reason"] == "stop_unconfirmed"

        nav2 = NavigationState(
            boot_id="b-mc", map_id="", map_content_epoch=2, sequence=3,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        planner.navigation_state._deliver(nav2)
        agent.navigation_state._deliver(nav2)
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True
        assert json.loads(agent.run_agent_task("admitted after map clear"))["accepted"] is True
    finally:
        agent.stop()
        planner.stop()


# Explicit waypoint rejection closes local GuideState cleanly without issuing bogus cancels.
def test_wp_reject_ends_guide_clean(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    cancel_calls: list[dict[str, object]] = []
    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": False, "reason": "bad_waypoint"},
        waypoints_status=lambda *a, **kw: {"ok": True, "active": False, "mission": None},
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=lambda **kw: cancel_calls.append(dict(kw)) or {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="wp-rej",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.goals": SimpleNamespace()})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    planner_cancels: list[dict[str, object]] = []
    planner.nav_command.subscribe(lambda raw: planner_cancels.append(json.loads(raw)))

    try:
        nav1 = NavigationState(
            boot_id="b-rej", map_id="office", map_content_epoch=1, sequence=1,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        planner.navigation_state._deliver(nav1)
        agent.navigation_state._deliver(nav1)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour rejected")
        out = json.loads(asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run)))
        assert out["execution"]["success"] is False
        assert out["execution"]["reason"] == "bad_waypoint"
        assert agent._guide.active is False
        assert agent._guide_owner_run_id == ""
        assert agent._waypoint_motion_pending(run) is False
        assert run.guide_stop_confirmed is True
        assert cancel_calls == []
        assert planner_cancels == []
    finally:
        agent.stop()
        planner.stop()


# Timed-out waypoint dispatch recovers via ok=True/active=False + fresh IDLE while UNKNOWN stays blocked.
def test_wp_timeout_no_active_exits(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_box: dict[str, object] = {"mode": "error"}

    def _wp_status(*_a: object, **_kw: object) -> dict[str, object]:
        if wp_box["mode"] == "error":
            raise RuntimeError("robot not reachable")
        if wp_box["mode"] == "unknown":
            return {}
        return {"ok": True, "active": False, "mission": None}

    wp_client = SimpleNamespace(
        go_waypoints=lambda *a, **kw: {"accepted": False, "error": "robot not reachable"},
        waypoints_status=_wp_status,
        pause_waypoints=lambda **kw: {"accepted": True},
        resume_waypoints=lambda **kw: {"accepted": True},
        cancel_waypoints=lambda **kw: {"accepted": True, "stop_confirmed": True},
        skip_waypoint=lambda **kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="to-noact",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    try:
        nav1 = NavigationState(
            boot_id="b-noact", map_id="office", map_content_epoch=1, sequence=1,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        planner.navigation_state._deliver(nav1)
        agent.navigation_state._deliver(nav1)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour unknown exit")
        asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run))
        assert agent._guide.active is True

        # Empty/failed status ("UNKNOWN") stays cancelling and blocked even if NavigationState changes.
        wp_box["mode"] = "unknown"
        st_unk = json.loads(agent.get_agent_status())
        assert agent._guide.active is True
        assert st_unk["stop_confirmed"] is False

        # Confirmed empty Gateway state exits cancelling, then waits only for fresh IDLE NavigationState.
        wp_box["mode"] = "no_active"
        agent.cancel_agent_task(run.run_id)
        assert agent._guide.active is False
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is False
        assert json.loads(agent.run_agent_task("stale seq blocked"))["reason"] == "stop_unconfirmed"

        nav2 = NavigationState(
            boot_id="b-noact", map_id="office", map_content_epoch=1, sequence=2,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        agent.navigation_state._deliver(nav2)
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True
        assert json.loads(agent.run_agent_task("after no_active + idle"))["accepted"] is True
    finally:
        agent.stop()
        planner.stop()


# Map clear must not let global NavigationState IDLE confirm stop for Follow or Inspection tasks.
def test_map_clear_keeps_insp_stop_wait(monkeypatch: pytest.MonkeyPatch) -> None:
    from runtime.msgs.nav import InspectionTaskEvent, InspectionTaskEventKind, InspectionTaskState

    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    planner = SemanticPlannerModule(
        product_session_id="mc-insp",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    nav_inspection = SimpleNamespace(cancel_task=lambda **_kw: False)
    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.inspection": nav_inspection})
    agent.setup()

    try:
        nav1 = NavigationState(
            boot_id="b-insp", map_id="map-a", map_content_epoch=1, sequence=1,
            lifecycle_state=int(NavigationLifecycle.EXECUTING),
        )
        planner.navigation_state._deliver(nav1)
        agent.navigation_state._deliver(nav1)

        run = agent._new_run("inspect lobby")
        AgentPlannerModule._record_domain_task(
            run,
            "start_inspection_route",
            {"ok": True, "accepted": True, "task_id": "insp-mc-1"},
        )
        agent.inspection_task_event._deliver(
            InspectionTaskEvent(
                boot_id="b-insp",
                event_sequence=1,
                kind=int(InspectionTaskEventKind.STATE_CHANGED),
                task_id="insp-mc-1",
                request_id="req-mc-1",
                state=int(InspectionTaskState.PLANNING),
                map_id="map-a",
                map_content_epoch=1,
                route_id="route-mc-1",
                route_revision=1,
            )
        )

        # Map clear + fresh IDLE dwell on the new map must NOT confirm inspection stop.
        for seq in (2, 3):
            nav_mc = NavigationState(
                boot_id="b-insp", map_id="map-b", map_content_epoch=2, sequence=seq,
                lifecycle_state=int(NavigationLifecycle.IDLE),
            )
            planner.navigation_state._deliver(nav_mc)
            agent.navigation_state._deliver(nav_mc)
            st = json.loads(agent.get_agent_status())
            assert st["native_task_status"]["terminal"] is False
            assert st["stop_confirmed"] is False
            assert run.domain_completion_reported is False
            assert json.loads(agent.run_agent_task("blocked during insp"))["reason"] == "stop_unconfirmed"

        agent.inspection_task_event._deliver(
            InspectionTaskEvent(
                boot_id="b-insp",
                event_sequence=2,
                kind=int(InspectionTaskEventKind.STATE_CHANGED),
                task_id="insp-mc-1",
                request_id="req-mc-1",
                state=int(InspectionTaskState.CANCELLED),
                map_id="map-b",
                map_content_epoch=2,
                route_id="route-mc-1",
                route_revision=1,
            )
        )
        st_done = json.loads(agent.get_agent_status())
        assert st_done["native_task_status"]["terminal"] is True
        assert st_done["stop_confirmed"] is True
        assert run.domain_completion_reported is True
        assert json.loads(agent.run_agent_task("after insp terminal"))["accepted"] is True
    finally:
        agent.stop()
        planner.stop()


# Waypoint stop fallback requires a NavigationState sequence strictly newer than the cancel request.
def test_wp_cancel_needs_post_cancel_seq(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_box: dict[str, object] = {"state": "EXECUTING"}
    dispatched = threading.Event()

    def _go_waypoints(*_a: object, **_kw: object) -> dict[str, object]:
        dispatched.set()
        return {"accepted": True, "task_id": "wp-seq-1"}

    wp_client = SimpleNamespace(
        go_waypoints=_go_waypoints,
        waypoints_status=lambda *_a, **_kw: {
            "ok": True,
            "active": wp_box["state"] == "EXECUTING",
            "mission": {"task_id": "wp-seq-1", "state": wp_box["state"]},
        },
        pause_waypoints=lambda **_kw: {"accepted": True},
        resume_waypoints=lambda **_kw: {"accepted": True},
        cancel_waypoints=lambda **_kw: {"accepted": True},
        skip_waypoint=lambda **_kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="wp-cseq",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    def _run_wp() -> None:
        try:
            asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run))
        except asyncio.CancelledError:
            pass

    worker: threading.Thread | None = None
    try:
        nav1 = NavigationState(
            boot_id="b-cseq", map_id="office", map_content_epoch=1, sequence=1,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        planner.navigation_state._deliver(nav1)
        agent.navigation_state._deliver(nav1)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour post cancel seq")
        worker = threading.Thread(target=_run_wp, daemon=True)
        worker.start()
        assert dispatched.wait(timeout=2.0)

        # Mid-mission SUCCESS at seq=2 occurs BEFORE cancel and must not satisfy post-cancel fallback.
        nav2 = NavigationState(
            boot_id="b-cseq", map_id="office", map_content_epoch=1, sequence=2,
            lifecycle_state=int(NavigationLifecycle.SUCCESS),
        )
        agent.navigation_state._deliver(nav2)

        cancel_res = json.loads(agent.cancel_agent_task(run.run_id))
        assert cancel_res["cancel_requested"] is True
        assert run.stop_nav_seq == 2

        wp_box["state"] = "CANCELLED"
        worker.join(timeout=2.0)
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is False
        assert json.loads(agent.run_agent_task("pre-cancel seq blocked"))["reason"] == "stop_unconfirmed"

        nav3 = NavigationState(
            boot_id="b-cseq", map_id="office", map_content_epoch=1, sequence=3,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        agent.navigation_state._deliver(nav3)
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True
        assert json.loads(agent.run_agent_task("after seq 3"))["accepted"] is True
    finally:
        wp_box["state"] = "CANCELLED"
        if worker is not None:
            worker.join(timeout=1.0)
        agent.stop()
        planner.stop()


# Public agent_instruction must preserve an unconfirmed cancelling guide until stop confirms.
def test_instruction_blocked_until_stop(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_box: dict[str, object] = {"state": "EXECUTING", "stop_confirmed": None}
    cancel_calls: list[dict[str, object]] = []
    dispatched = threading.Event()

    def _go_waypoints(*_a: object, **_kw: object) -> dict[str, object]:
        dispatched.set()
        return {"accepted": True, "task_id": "wp-inst-1"}

    def _wp_status(*_a: object, **_kw: object) -> dict[str, object]:
        mission: dict[str, object] = {"task_id": "wp-inst-1", "state": wp_box["state"]}
        if wp_box["stop_confirmed"] is not None:
            mission["stop_confirmed"] = wp_box["stop_confirmed"]
        return {"ok": True, "active": wp_box["state"] == "EXECUTING", "mission": mission}

    wp_client = SimpleNamespace(
        go_waypoints=_go_waypoints,
        waypoints_status=_wp_status,
        pause_waypoints=lambda **_kw: {"accepted": True},
        resume_waypoints=lambda **_kw: {"accepted": True},
        cancel_waypoints=lambda **kw: cancel_calls.append(dict(kw)) or {"accepted": True},
        skip_waypoint=lambda **_kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="inst-gate",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    statuses: list[str] = []
    agent.planner_status.subscribe(statuses.append)

    def _run_wp1() -> None:
        try:
            asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run1))
        except asyncio.CancelledError:
            pass

    worker: threading.Thread | None = None
    try:
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run1 = agent._new_run("tour office kitchen")
        worker = threading.Thread(target=_run_wp1, daemon=True)
        worker.start()
        assert dispatched.wait(timeout=2.0)

        agent.cancel_agent_task(run1.run_id)
        assert agent._guide.active is True and agent._guide.state.stage == "cancelling"
        assert len(cancel_calls) == 1

        agent.agent_instruction._deliver("go elsewhere")
        assert agent._active_run is run1
        assert statuses[-1] == "AGENT_STOP_PENDING"
        assert len(cancel_calls) == 1

        wp_box["state"] = "CANCELLED"
        wp_box["stop_confirmed"] = True
        worker.join(timeout=2.0)
        agent.agent_instruction._deliver("go elsewhere")
        assert agent._active_run is not run1
        assert agent._active_run.instruction == "go elsewhere"
        if agent._active_run.future is not None:
            agent._active_run.future.result(timeout=2.0)
    finally:
        wp_box["state"] = "CANCELLED"
        wp_box["stop_confirmed"] = True
        if worker is not None:
            worker.join(timeout=1.0)
        agent.stop()
        planner.stop()


# Accepted cancel_waypoints awaiting stop confirmation must not be spammed on incoming pose frames.
def test_pose_frames_no_cancel_spam(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_box: dict[str, object] = {"state": "EXECUTING", "stop_confirmed": None}
    cancel_calls: list[dict[str, object]] = []
    dispatched = threading.Event()

    def _go_waypoints(*_a: object, **_kw: object) -> dict[str, object]:
        dispatched.set()
        return {"accepted": True, "task_id": "wp-spam-1"}

    def _wp_status(*_a: object, **_kw: object) -> dict[str, object]:
        mission: dict[str, object] = {"task_id": "wp-spam-1", "state": wp_box["state"]}
        if wp_box["stop_confirmed"] is not None:
            mission["stop_confirmed"] = wp_box["stop_confirmed"]
        return {"ok": True, "active": wp_box["state"] == "EXECUTING", "mission": mission}

    wp_client = SimpleNamespace(
        go_waypoints=_go_waypoints,
        waypoints_status=_wp_status,
        pause_waypoints=lambda **_kw: {"accepted": True},
        resume_waypoints=lambda **_kw: {"accepted": True},
        cancel_waypoints=lambda **kw: cancel_calls.append(dict(kw)) or {"accepted": True},
        skip_waypoint=lambda **_kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="pose-spam",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    def _run_wp_spam() -> None:
        try:
            asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run))
        except asyncio.CancelledError:
            pass

    worker: threading.Thread | None = None
    try:
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour spam guard")
        worker = threading.Thread(target=_run_wp_spam, daemon=True)
        worker.start()
        assert dispatched.wait(timeout=2.0)

        st0 = json.loads(agent.cancel_agent_task(run.run_id))
        assert st0["cancel_requested"] is True
        assert st0["stop_confirmed"] is False
        assert len(cancel_calls) == 1

        for idx in range(5):
            agent.robot_pose._deliver(
                PoseStamped(Pose(Vector3(0.1 * idx, 0.0, 0.0)), frame_id="map", ts=now + 0.05 * (idx + 1))
            )
        assert len(cancel_calls) == 1
        assert agent._guide.active is True
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is False

        wp_box["state"] = "CANCELLED"
        wp_box["stop_confirmed"] = True
        worker.join(timeout=2.0)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.6, 0.0, 0.0)), frame_id="map", ts=now + 0.5))
        assert len(cancel_calls) == 1
        assert agent._guide.active is False
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True
    finally:
        wp_box["state"] = "CANCELLED"
        wp_box["stop_confirmed"] = True
        if worker is not None:
            worker.join(timeout=1.0)
        agent.stop()
        planner.stop()


# Detection3D.to_dict() encodes position as [x, y, z] or None; companion distance must handle both.
def test_u16_person_companion_distance(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    planner = SemanticPlannerModule(
        product_session_id="comp-dist",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    seen_dists: list[float | None] = []
    orig_step = agent._guide.step_escort

    def _spy_step(*args: object, **kwargs: object) -> dict[str, object]:
        seen_dists.append(kwargs.get("companion_distance_m"))  # type: ignore[arg-type]
        return orig_step(*args, **kwargs)

    monkeypatch.setattr(agent._guide, "step_escort", _spy_step)

    try:
        nav = NavigationState(boot_id="b-comp", map_id="office", map_content_epoch=1, sequence=1)
        planner.navigation_state._deliver(nav)
        agent.navigation_state._deliver(nav)

        run = agent._new_run("guide office")
        run.motion_submitted = True
        run.planner = SimpleNamespace(
            pause_owned_instruction=lambda *_a, **_kw: {"accepted": True},
            resume_owned_instruction=lambda *_a, **_kw: {"accepted": True},
            owned_instruction_status=lambda _rid: {"state": "RUNNING"},
        )
        agent._guide.state = GuideState(
            trip_id="t-comp",
            destination="office",
            mode="escort",
            narration=False,
            stage="escorting",
            anchor=GuideAnchor(kind="place", label="office", target_xyz=(6.0, 0.0, 0.0), arrival_yaw=0.0),
            waypoints=[GuideWaypoint(x=6.0, y=0.0, z=0.0, yaw=0.0, label="office")],
        )
        agent._guide_owner_run_id = run.run_id
        agent._guide_owner_run = run
        agent._guide_motion_active = True

        ts = time.time()
        person_none = Detection3D(
            id="p-none",
            label="person",
            confidence=0.80,
            position=None,
            bbox_2d=[80, 90, 120, 140],
            ts=ts,
        )
        person_far = Detection3D(
            id="p-far",
            label="person",
            confidence=0.95,
            position=Vector3(4.5, 0.0, 0.9),
            bbox_2d=[140, 100, 180, 140],
            ts=ts,
        )
        obs = _u16_obs(ts, 1, detections=(person_none, person_far))
        agent.observation._deliver(obs)

        assert seen_dists == [pytest.approx(4.5)]
        assert agent._guide.state.companion_distance_m == pytest.approx(4.5)
    finally:
        agent.stop()
        planner.stop()


# Blocked auto-cancel must capture cancel-time stop_nav_seq so pre-cancel SUCCESS cannot confirm stop.
def test_auto_cancel_needs_post_nav_seq(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    wp_box: dict[str, object] = {"state": "EXECUTING"}
    dispatched = threading.Event()

    def _go_waypoints(*_a: object, **_kw: object) -> dict[str, object]:
        dispatched.set()
        return {"accepted": True, "task_id": "wp-auto-1"}

    wp_client = SimpleNamespace(
        go_waypoints=_go_waypoints,
        waypoints_status=lambda *_a, **_kw: {
            "ok": True,
            "active": wp_box["state"] == "EXECUTING",
            "mission": {"task_id": "wp-auto-1", "state": wp_box["state"]},
        },
        pause_waypoints=lambda **_kw: {"accepted": True},
        resume_waypoints=lambda **_kw: {"accepted": True},
        cancel_waypoints=lambda **_kw: {"accepted": True},
        skip_waypoint=lambda **_kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="auto-cseq",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    def _run_wp_auto() -> None:
        try:
            asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run))
        except asyncio.CancelledError:
            pass

    worker: threading.Thread | None = None
    try:
        nav1 = NavigationState(
            boot_id="b-auto", map_id="office", map_content_epoch=1, sequence=1,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        planner.navigation_state._deliver(nav1)
        agent.navigation_state._deliver(nav1)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour blocked auto cancel")
        worker = threading.Thread(target=_run_wp_auto, daemon=True)
        worker.start()
        assert dispatched.wait(timeout=2.0)

        # Pre-cancel SUCCESS seq=2 arrives mid-mission before blocked auto-cancel fires.
        nav2 = NavigationState(
            boot_id="b-auto", map_id="office", map_content_epoch=1, sequence=2,
            lifecycle_state=int(NavigationLifecycle.SUCCESS),
        )
        agent.navigation_state._deliver(nav2)

        outcome = agent._guide._cancel_blocked_mission(
            agent._guide.state, "route_blocked", 0.0, 0.0, now + 1.0, []
        )
        assert outcome == "cancel_pending"
        assert run.stop_nav_seq == 2

        wp_box["state"] = "CANCELLED"
        worker.join(timeout=2.0)
        assert run.guide_stop_confirmed is False
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is False
        agent.agent_instruction._deliver("go elsewhere")
        assert agent._active_run is run
        run.state = "failed"
        assert json.loads(agent.run_agent_task("pre-cancel auto seq blocked"))["reason"] == "stop_unconfirmed"

        nav3 = NavigationState(
            boot_id="b-auto", map_id="office", map_content_epoch=1, sequence=3,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        agent.navigation_state._deliver(nav3)
        assert run.guide_stop_confirmed is True
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True
        assert json.loads(agent.run_agent_task("after seq 3"))["accepted"] is True
    finally:
        wp_box["state"] = "CANCELLED"
        if worker is not None:
            worker.join(timeout=1.0)
        agent.stop()
        planner.stop()


# Scout clock must re-anchor from monotonic fallback to real sensor timestamps on the first frame.
def test_scout_clock_switches_to_sensor(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    mono_box = {"now": 244940.0}
    monkeypatch.setattr("decision.modules.agent_planner.time.monotonic", lambda: mono_box["now"])

    planner = SemanticPlannerModule(
        product_session_id="clk-switch",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=True, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    try:
        run = agent._new_run("go marker 1")
        ctx0 = agent._agent_context()
        assert ctx0["ts"] >= 244940.0
        agent._scout.observe(None, None, None, None, robot_xy=(0.0, 0.0), ts=ctx0["ts"])

        mono_box["now"] = 244940.05
        obs = _u16_obs(100.0, 1, box=(140, 100, 180, 140))
        agent.observation._deliver(obs)

        ctx1 = agent._agent_context()
        assert 100.0 <= ctx1["ts"] < 101.0
        assert agent._scout_ts_is_sensor is True

        pkt = agent._scout.observe(
            ctx1["camera_image"],
            ctx1["depth_image"],
            ctx1["camera_intrinsics"],
            ctx1["cam_to_world"],
            robot_xy=(ctx1["robot_x"], ctx1["robot_y"]),
            robot_z=ctx1["robot_z"],
            ts=ctx1["ts"],
        )
        assert pkt.should_think is True
        assert len(pkt.markers) >= 1
        assert 100.0 <= agent._scout.last_marker_ts < 101.0

        handlers = agent._world_tools.handlers(
            run,
            navigate_fn=lambda **_kw: {"accepted": True, "success": True},
        )
        res = json.loads(asyncio.run(handlers["point_to_navigate"](marker=1)))
        assert res["ok"] is True, res
        assert res["marker"] == 1
        assert res.get("error") != "stale_scout_marker"
    finally:
        agent.stop()
        planner.stop()


# Cancelling while go_waypoints() is still returning must preserve waypoint ownership and cancel the mission.
def test_inflight_wp_dispatch_cancel(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    entered = threading.Event()
    release = threading.Event()
    box: dict[str, object] = {"active": False, "state": "IDLE", "task_id": "", "cancel_calls": []}

    def _go_waypoints(*_a: object, **kw: object) -> dict[str, object]:
        entered.set()
        assert release.wait(timeout=2.0)
        tid = str(kw.get("task_id") or "")
        box["active"] = True
        box["state"] = "EXECUTING"
        box["task_id"] = tid
        return {"accepted": True, "task_id": tid}

    def _wp_status(*_a: object, **_kw: object) -> dict[str, object]:
        if not box["active"]:
            return {"ok": True, "active": False, "mission": None}
        return {
            "ok": True,
            "active": box["state"] == "EXECUTING",
            "mission": {"task_id": box["task_id"], "state": box["state"]},
        }

    def _cancel_wp(**kw: object) -> dict[str, object]:
        box["cancel_calls"].append(dict(kw))  # type: ignore[union-attr]
        box["state"] = "CANCELLED"
        return {"accepted": True}

    wp_client = SimpleNamespace(
        go_waypoints=_go_waypoints,
        waypoints_status=_wp_status,
        pause_waypoints=lambda **_kw: {"accepted": True},
        resume_waypoints=lambda **_kw: {"accepted": True},
        cancel_waypoints=_cancel_wp,
        skip_waypoint=lambda **_kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="inflight-wp",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    def _run_wp() -> None:
        try:
            asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run))
        except asyncio.CancelledError:
            pass

    worker: threading.Thread | None = None
    try:
        nav1 = NavigationState(
            boot_id="b-infl", map_id="office", map_content_epoch=1, sequence=1,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        planner.navigation_state._deliver(nav1)
        agent.navigation_state._deliver(nav1)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour inflight cancel")
        worker = threading.Thread(target=_run_wp, daemon=True)
        worker.start()
        assert entered.wait(timeout=2.0)

        res = json.loads(agent.cancel_agent_task(run.run_id))
        assert res["cancel_requested"] is True
        assert run.cancelled is True

        release.set()
        worker.join(timeout=2.0)

        assert len(box["cancel_calls"]) == 1  # type: ignore[arg-type]
        assert box["state"] == "CANCELLED"
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is False

        nav2 = NavigationState(
            boot_id="b-infl", map_id="office", map_content_epoch=1, sequence=2,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        agent.navigation_state._deliver(nav2)
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True
    finally:
        release.set()
        box["state"] = "CANCELLED"
        if worker is not None:
            worker.join(timeout=1.0)
        agent.stop()
        planner.stop()


# Retried deferred cancel must refresh stop_nav_seq so prior segment SUCCESS cannot confirm stop.
def test_retry_cancel_refreshes_nav_seq(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    cancel_calls: list[dict[str, object]] = []
    box: dict[str, object] = {"mode": "error", "state": "EXECUTING"}

    def _wp_status(*_a: object, **_kw: object) -> dict[str, object]:
        if box["mode"] == "error":
            raise RuntimeError("offline")
        return {
            "ok": True,
            "active": box["state"] == "EXECUTING",
            "mission": {"task_id": "wp-rseq-1", "state": box["state"]},
        }

    wp_client = SimpleNamespace(
        waypoints_status=_wp_status,
        cancel_waypoints=lambda **kw: cancel_calls.append(dict(kw)) or {"accepted": True},
    )
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.setup()

    try:
        nav1 = NavigationState(
            boot_id="b-rseq", map_id="office", map_content_epoch=1, sequence=1,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        agent.navigation_state._deliver(nav1)

        run = agent._new_run("tour retry seq")
        run.motion_attempted = True
        run.motion_submitted = True
        run.domain_task_id = "wp-rseq-1"
        run.domain_task_type = "waypoints"
        agent._capture_stop_nav_seq(run)
        agent._guide.state = GuideState(
            trip_id="trip-rseq",
            destination="office",
            mode="escort",
            narration=False,
            stage="escorting",
            task_id="wp-rseq-1",
            waypoint_mission_active=True,
            anchor=GuideAnchor(kind="place", label="office", target_xyz=(3.0, 0.0, 0.0), arrival_yaw=0.0),
            waypoints=[GuideWaypoint(x=3.0, y=0.0, z=0.0, yaw=0.0, label="office")],
        )
        agent._guide_owner_run_id = run.run_id
        agent._guide_owner_run = run
        agent._guide_motion_active = True

        res0 = json.loads(agent.cancel_agent_task(run.run_id))
        assert res0["stop_confirmed"] is False
        assert cancel_calls == []
        assert run.stop_nav_seq == 1

        # Segment SUCCESS seq=2 arrives before cancel_waypoints is actually sent on retry.
        nav2 = NavigationState(
            boot_id="b-rseq", map_id="office", map_content_epoch=1, sequence=2,
            lifecycle_state=int(NavigationLifecycle.SUCCESS),
        )
        agent.navigation_state._deliver(nav2)

        box["mode"] = "ok"
        st1 = json.loads(agent.get_agent_status())
        assert st1["stop_confirmed"] is False
        assert len(cancel_calls) == 1
        assert run.stop_nav_seq == 2

        box["state"] = "CANCELLED"
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is False
        assert json.loads(agent.run_agent_task("pre-retry seq blocked"))["reason"] == "stop_unconfirmed"

        nav3 = NavigationState(
            boot_id="b-rseq", map_id="office", map_content_epoch=1, sequence=3,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        agent.navigation_state._deliver(nav3)
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True
        assert json.loads(agent.run_agent_task("after seq 3"))["accepted"] is True
    finally:
        agent.stop()


# After dispatch_unknown timeout, first actual cancel must refresh stop_nav_seq past pre-cancel IDLE.
def test_wp_timeout_cancel_seq_refresh(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    box: dict[str, object] = {"state": "EXECUTING", "task_id": "", "cancel_calls": []}

    def _go_waypoints(*_a: object, **kw: object) -> dict[str, object]:
        box["task_id"] = str(kw.get("task_id") or "")
        # seq=2 IDLE arrives during the slow go_waypoints() wait before the client times out.
        agent.navigation_state._deliver(
            NavigationState(
                boot_id="b-toseq", map_id="office", map_content_epoch=1, sequence=2,
                lifecycle_state=int(NavigationLifecycle.IDLE),
            )
        )
        raise TimeoutError("timed out")

    wp_client = SimpleNamespace(
        go_waypoints=_go_waypoints,
        waypoints_status=lambda *_a, **_kw: {
            "ok": True,
            "active": box["state"] == "EXECUTING",
            "mission": {"task_id": box["task_id"], "state": box["state"]},
        },
        pause_waypoints=lambda **_kw: {"accepted": True},
        resume_waypoints=lambda **_kw: {"accepted": True},
        cancel_waypoints=lambda **kw: box["cancel_calls"].append(dict(kw)) or {"accepted": True},  # type: ignore[union-attr]
        skip_waypoint=lambda **_kw: {"accepted": True},
    )
    planner = SemanticPlannerModule(
        product_session_id="to-seqref",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client, persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner, "nav.waypoints": wp_client})
    agent.setup()

    try:
        nav1 = NavigationState(
            boot_id="b-toseq", map_id="office", map_content_epoch=1, sequence=1,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        planner.navigation_state._deliver(nav1)
        agent.navigation_state._deliver(nav1)
        now = time.time()
        planner.world_memory._places.upsert_zone("office", (4.0, 0.0), ("desk",), ts=now)
        planner.world_memory._places.upsert_zone("kitchen", (8.0, 0.0), ("stove",), ts=now)
        agent.robot_pose._deliver(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0)), frame_id="map", ts=now))

        run = agent._new_run("tour timeout cancel seq")
        res = json.loads(asyncio.run(agent._tool_guide_to(destinations=["office", "kitchen"], run=run)))
        assert res["execution"]["success"] is False and res["execution"].get("dispatch_unknown") is True
        assert len(box["cancel_calls"]) == 1  # type: ignore[arg-type]
        assert run.stop_nav_seq == 2

        box["state"] = "CANCELLED"
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is False
        run.state = "failed"
        assert json.loads(agent.run_agent_task("pre-cancel idle blocked"))["reason"] == "stop_unconfirmed"

        nav3 = NavigationState(
            boot_id="b-toseq", map_id="office", map_content_epoch=1, sequence=3,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        agent.navigation_state._deliver(nav3)
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True
        assert json.loads(agent.run_agent_task("after seq 3"))["accepted"] is True
    finally:
        agent.stop()
        planner.stop()


# Repeated _clear_navigation_context() calls must preserve already-confirmed Follow termination.
def test_follow_map_clear_repeat_ok(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    stub_planner = SimpleNamespace(
        instruction_revision=lambda: 1,
        cancel_follow_task=lambda **_kw: {"accepted": True},
        get_follow_task=lambda **_kw: {
            "found": True,
            "terminal": True,
            "result": "cancelled",
            "state": "CANCELLED",
        },
        owned_instruction_status=lambda _rid: {"owned": False, "terminal": True, "state": "SUPERSEDED"},
        cancel_owned_instruction=lambda *_a, **_kw: True,
    )
    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": stub_planner})
    agent.setup()

    try:
        nav1 = NavigationState(
            boot_id="b-flw", map_id="map-a", map_content_epoch=1, sequence=1,
            lifecycle_state=int(NavigationLifecycle.EXECUTING),
        )
        agent.navigation_state._deliver(nav1)

        run = agent._new_run("follow person")
        run.follow_ref = {"follow_task_id": "ft-mc-1", "product_session_id": "sess-flw"}
        run.motion_attempted = True
        run.motion_submitted = True
        run.persistent_task = True

        nav2 = NavigationState(
            boot_id="b-flw", map_id="map-b", map_content_epoch=2, sequence=2,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        agent.navigation_state._deliver(nav2)
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True
        assert run.domain_completion_reported is True
        assert run.motion_submitted is False

        nav3 = NavigationState(
            boot_id="b-flw", map_id="map-c", map_content_epoch=3, sequence=3,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        agent.navigation_state._deliver(nav3)
        assert run.stop_wait_kind == ""
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True
        assert json.loads(agent.run_agent_task("after repeat clear"))["accepted"] is True
    finally:
        agent.stop()


# Stale cached EXECUTING planner state must not veto planner_superseded once navigation_goal.terminal is True.
def test_superseded_goal_term_exec_ok(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)

    planner = SemanticPlannerModule(
        product_session_id="sup-term",
        visual_search=False,
        scene_graph_max_age_s=0.0,
        allow_live_mapless=True,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.goals": SimpleNamespace()})
    planner.setup()
    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    sent = threading.Event()
    cmd_box: dict[str, str] = {}

    def _on_cmd(raw: str) -> None:
        cmd = json.loads(raw)
        if str(cmd.get("action") or "") == "cancel":
            return
        cmd_box["task_id"] = str(cmd.get("task_id") or "")
        cmd_box["request_id"] = str(cmd.get("request_id") or "")
        sent.set()

    planner.nav_command.subscribe(_on_cmd)
    worker: threading.Thread | None = None
    try:
        nav1 = NavigationState(
            boot_id="b-supg", map_id="office", map_content_epoch=1, sequence=1,
            lifecycle_state=int(NavigationLifecycle.IDLE),
        )
        planner.navigation_state._deliver(nav1)
        agent.navigation_state._deliver(nav1)

        run1 = agent._new_run("guide office")
        run1.motion_attempted = True
        run1.motion_submitted = True
        agent._guide.state = GuideState(
            trip_id="t-supg",
            destination="office",
            mode="escort",
            narration=False,
            stage="escorting",
            waypoint_mission_active=False,
            anchor=GuideAnchor(kind="place", label="office", target_xyz=(3.0, 0.0, 0.0), arrival_yaw=0.0),
            waypoints=[GuideWaypoint(x=3.0, y=0.0, z=0.0, yaw=0.0, label="office")],
        )
        agent._guide_owner_run_id = run1.run_id
        agent._guide_owner_run = run1
        agent._guide_motion_active = True

        # Supersede planner ownership externally before cancelling run1.
        goal_pose = PoseStamped(Pose(Vector3(5.0, 0.0, 0.0)), frame_id="map")
        worker = threading.Thread(
            target=lambda: planner.submit_owned_pose(goal_pose, "other goal", "other-owner"),
            daemon=True,
        )
        worker.start()
        assert sent.wait(timeout=2.0)

        agent.cancel_agent_task(run1.run_id)
        assert run1.stop_wait_kind == "planner_superseded"
        assert run1.guide_stop_confirmed is False

        # Superseding goal transitions planner._last_nav_state to EXECUTING, then terminates (clearing active_task_id).
        nav_exec = NavigationState(
            boot_id="b-supg", map_id="office", map_content_epoch=1, sequence=2,
            lifecycle_state=int(NavigationLifecycle.EXECUTING),
            active_task_id=cmd_box["task_id"],
            active_request_id=cmd_box["request_id"],
        )
        planner.navigation_state._deliver(nav_exec)
        agent.navigation_state._deliver(nav_exec)
        assert json.loads(agent.get_agent_status())["stop_confirmed"] is False

        planner.navigation_goal_status._deliver(
            NavigationGoalStatus(
                ts=time.time(),
                frame_id="map",
                boot_id="b-supg",
                sequence=2,
                task_id=cmd_box["task_id"],
                request_id=cmd_box["request_id"],
                state=NavigationGoalState.REACHED,
            )
        )
        worker.join(timeout=2.0)

        # navd clears active_task_id on completion, leaving planner._last_nav_state == EXECUTING.
        nav_idle = NavigationState(
            boot_id="b-supg", map_id="office", map_content_epoch=1, sequence=3,
            lifecycle_state=int(NavigationLifecycle.IDLE),
            active_task_id="",
            active_request_id="",
        )
        planner.navigation_state._deliver(nav_idle)
        agent.navigation_state._deliver(nav_idle)
        ps = json.loads(planner.get_planner_status())
        assert ps["state"] == "EXECUTING" and ps["navigation_goal"]["terminal"] is True

        assert json.loads(agent.get_agent_status())["stop_confirmed"] is True
        assert json.loads(agent.run_agent_task("after sup terminal"))["accepted"] is True
    finally:
        if cmd_box.get("task_id"):
            planner.navigation_goal_status._deliver(
                NavigationGoalStatus(
                    ts=time.time(),
                    frame_id="map",
                    boot_id="b-supg",
                    sequence=9,
                    task_id=cmd_box["task_id"],
                    request_id=cmd_box["request_id"],
                    state=NavigationGoalState.CANCELLED,
                )
            )
        if worker is not None:
            worker.join(timeout=1.0)
        agent.stop()
        planner.stop()

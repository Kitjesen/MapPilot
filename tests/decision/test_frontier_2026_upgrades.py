"""Unit and integration tests for 2026.12 frontier AgentNav and spatial memory upgrades."""

from __future__ import annotations

import asyncio
import json
import math
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from decision.semantic_navigation.agentic_harness import (
    LocalNavigationScout,
    camera_pose_from_robot,
    extract_navigable_points,
    pixel_to_nav_goal,
    query_pixel_depth,
)
from decision.semantic_navigation.execution_critic import ExecutionCritic
from decision.semantic_navigation.guide_controller import GuideController
from decision.semantic_navigation.metacognition import MetacognitiveMonitor
from decision.semantic_navigation.narration import NarrationRouter
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from decision.semantic_navigation.world_interface import WorldInterface
from decision.tasks.world_tools import AgentWorldToolAdapter
from memory.modules.temporal import TemporalMemoryModule
from memory.spatial.place_forest import SemanticPlaceForest


def _textured_bgr(seed: int, size: tuple[int, int] = (320, 240)) -> np.ndarray:
    w, h = size
    rng = np.random.default_rng(seed)
    img = rng.integers(35, 190, size=(h, w, 3), dtype=np.uint8)
    cv2.rectangle(img, (40, 40), (w - 40, h - 40), (int(seed * 37 % 200), 140, 220), 3)
    return img


def _pinhole_k(w: int = 640, h: int = 480, fov_deg: float = 60.0) -> np.ndarray:
    f = (0.5 * w) / math.tan(math.radians(fov_deg * 0.5))
    return np.array([[f, 0.0, 0.5 * (w - 1)], [0.0, f, 0.5 * (h - 1)], [0.0, 0.0, 1.0]], dtype=np.float64)


def test_ecrom_censored_search_and_reload(tmp_path) -> None:
    db_dir = tmp_path / "mem_ecrom"
    t1 = TemporalMemoryModule(save_dir=str(db_dir))
    t1.start()
    try:
        mem = OnlineSceneMemory()
        mem.use_history(t1, "sess-ecrom-1")
        mem.bind_context(("boot-1", "office", 1))
        # Seed confirmed kitchen landmarks at (2, 2) and (12, 2).
        for _ in range(3):
            mem.observe_landmark("refrigerator", (2.0, 2.0, 1.0), conf=0.95)
            mem.observe_landmark("sink", (12.0, 2.0, 0.8), conf=0.95)

        unsearched_prior = mem.frontier_room_prior(2.0, 2.0, "coffee mug")
        assert unsearched_prior > 0.05

        img = _textured_bgr(11)
        for i in range(6):
            mem.record_snapshot(
                img,
                2.0,
                2.0,
                0.3,
                0.05 * i,
                labels=("sink", "counter"),
                ts=1000.0 + i * 2.0,
                sequence=i + 1,
                changed=True,
            )

        searched_prior = mem.frontier_room_prior(2.0, 2.0, "coffee mug")
        other_kitchen_prior = mem.frontier_room_prior(12.0, 2.0, "coffee mug")
        assert searched_prior < unsearched_prior
        assert searched_prior < other_kitchen_prior
        stats = mem.zone_prevalence(mem._last_zone_id, "coffee mug", now_ts=1020.0)
        assert stats["observed_weight"] >= 5.0
        mem.finish_visit()
    finally:
        t1.stop()

    t2 = TemporalMemoryModule(save_dir=str(db_dir))
    t2.start()
    try:
        mem2 = OnlineSceneMemory()
        mem2.use_history(t2, "sess-ecrom-2")
        mem2.bind_context(("boot-2", "office", 1))
        reloaded = mem2.frontier_room_prior(2.0, 2.0, "coffee mug")
        assert reloaded < 0.25
        rows = t2.store.load_zone_observations("office", 1)
        assert len(rows) >= 1
    finally:
        t2.stop()


def test_surprise_gate_and_qa(tmp_path) -> None:
    db_dir = tmp_path / "mem_surprise"
    t1 = TemporalMemoryModule(save_dir=str(db_dir))
    t1.start()
    try:
        mem = OnlineSceneMemory()
        mem.use_history(t1, "sess-sup-1")
        mem.bind_context(("boot-1", "office", 1))

        base_img = _textured_bgr(3)
        mem.record_snapshot(base_img, 1.0, 1.0, 0.3, 0.0, labels=("desk",), ts=200.0, sequence=1, changed=True)
        n_initial = len(mem.query_events())

        # Repeat stationary frames: must not keep triggering surprise events.
        for i in range(4):
            mem.record_snapshot(
                base_img,
                1.0,
                1.0,
                0.3,
                0.0,
                labels=("desk",),
                ts=206.0 + i * 6.0,
                sequence=i + 2,
                changed=True,
            )
        assert len(mem.query_events()) == n_initial

        # Novel high-contrast frame + new object label should cross surprise gate.
        novel = np.full((240, 320, 3), 235, dtype=np.uint8)
        cv2.circle(novel, (160, 120), 60, (15, 25, 220), -1)
        mem.record_snapshot(
            novel,
            1.0,
            1.0,
            0.3,
            0.0,
            labels=("desk", "red_cup"),
            ts=240.0,
            sequence=10,
            changed=True,
        )
        events = mem.query_events()
        assert len(events) > n_initial
        assert "red_cup" in events[0]["labels_added"]
        mem.finish_visit()
    finally:
        t1.stop()

    t2 = TemporalMemoryModule(save_dir=str(db_dir))
    t2.start()
    try:
        mem2 = OnlineSceneMemory()
        mem2.use_history(t2, "sess-sup-2")
        mem2.bind_context(("boot-2", "office", 1))
        assert len(mem2.query_events()) >= 1
        router = NarrationRouter()
        qa = router.answer_reactive_qa("刚才有什么异常变化？", memory=mem2)
        assert qa["active_task_preserved"] is True
        assert qa["events"]
        assert "变化" in qa["answer"]
    finally:
        t2.stop()


def test_place_forest_freshness_reconcile(tmp_path) -> None:
    db_dir = tmp_path / "mem_pf"
    t1 = TemporalMemoryModule(save_dir=str(db_dir))
    t1.start()
    try:
        forest = SemanticPlaceForest()
        node = forest.upsert_zone("office", (3.0, 4.0), ("desk", "cup"), ts=100.0, center_z=0.15)
        assert forest.freshness_at(node.place_id, 100.0, half_life_s=3600.0) == pytest.approx(1.0)
        assert forest.freshness_at(node.place_id, 3700.0, half_life_s=3600.0) == pytest.approx(0.5)

        merged = forest.reconcile_visit(node.place_id, ("desk", "monitor"), ts=250.0, cleared_labels=("cup",))
        assert "cup" not in merged
        assert "monitor" in merged
        assert forest.freshness_at(node.place_id, 250.0) == pytest.approx(1.0)
        t1.store.save_places("m1", 1, forest.to_rows())
        loaded = SemanticPlaceForest()
        loaded.load_rows(t1.store.load_places("m1", 1))
        assert loaded.freshness_at(node.place_id, 3850.0, half_life_s=3600.0) == pytest.approx(0.5)
    finally:
        t1.stop()


def test_agentic_pixel_grounding_and_tool() -> None:
    k = _pinhole_k(640, 480, 60.0)
    pose = (1.0, 2.0, 0.0, 0.0)
    cam_T = camera_pose_from_robot(pose)

    depth = np.full((480, 640), 4.2, dtype=np.float32)
    # Close obstacle on left half so scout prefers right/center corridor.
    depth[:, :220] = 0.55

    q = query_pixel_depth(400, 240, depth, k, cam_T)
    assert q["ok"] is True
    assert q["depth_m"] == pytest.approx(4.2, abs=0.05)
    assert q["world_xyz"][0] == pytest.approx(1.0 + 0.30 + 4.2, abs=0.1)

    goal = pixel_to_nav_goal(400, 240, depth, k, cam_T, robot_xy=(1.0, 2.0), standoff_m=0.85)
    assert goal["ok"] is True
    assert goal["goal_xy"][0] < q["world_xyz"][0] - 0.7

    markers = extract_navigable_points(depth, k, cam_T, robot_z=0.0)
    assert markers
    assert all(m["clearance_m"] >= 1.0 for m in markers)
    assert markers[0]["u"] >= 220

    dispatched: list[dict[str, float]] = []

    async def fake_nav(**kwargs) -> dict[str, object]:
        dispatched.append(kwargs)
        return {"accepted": True, **kwargs}

    mem = OnlineSceneMemory()
    agent_stub = SimpleNamespace(
        _robot_pos=(1.0, 2.0, 0.0),
        _current_robot_pose=SimpleNamespace(x=1.0, y=2.0, z=0.0, yaw=0.0),
        _observation_depth=depth,
        _camera_intrinsics=k,
        _backends=SimpleNamespace(scene_memory=mem),
    )
    adapter = AgentWorldToolAdapter(agent_stub)
    handlers = adapter.handlers(None, navigate_fn=fake_nav)
    res_depth = json.loads(asyncio.run(handlers["query_pixel_depth"](400, 240)))
    assert res_depth["ok"] is True
    res_nav = json.loads(asyncio.run(handlers["point_to_navigate"](400, 240, 0.85, "corridor")))
    assert res_nav["ok"] is True
    assert len(dispatched) == 1
    assert abs(dispatched[0]["x"] - goal["goal_xy"][0]) < 0.05


def test_scout_look_act_decoupling() -> None:
    k = _pinhole_k(320, 240, 60.0)
    bgr = _textured_bgr(7, (320, 240))
    corridor_depth = np.full((240, 320), 4.2, dtype=np.float32)
    corridor_depth[:, :85] = 0.65
    corridor_depth[:, 235:] = 0.65
    scout = LocalNavigationScout(min_think_interval_s=1.5, max_think_interval_s=15.0, caution_clearance_m=1.0)

    for i in range(10):
        rx = float(i) * 0.65
        pkt = scout.observe(
            bgr,
            corridor_depth,
            k,
            camera_pose_from_robot((rx, 0.0, 0.0, 0.0)),
            robot_xy=(rx, 0.0),
            ts=10.0 + i * 0.5,
        )
        if i == 0:
            assert pkt.should_think is True
            assert pkt.annotated_bgr is not None
        else:
            assert pkt.should_think is False

    # Open junction after min interval triggers junction_branch.
    junction_depth = np.full((240, 320), 4.2, dtype=np.float32)
    pkt_junc = scout.observe(
        bgr,
        junction_depth,
        k,
        camera_pose_from_robot((6.8, 0.0, 0.0, 0.0)),
        robot_xy=(6.8, 0.0),
        ts=15.0,
    )
    assert pkt_junc.should_think is True
    assert pkt_junc.reason == "junction_branch"

    tight_depth = np.full((240, 320), 0.82, dtype=np.float32)
    pkt_tight = scout.observe(
        bgr,
        tight_depth,
        k,
        camera_pose_from_robot((7.4, 0.0, 0.0, 0.0)),
        robot_xy=(7.4, 0.0),
        ts=18.0,
    )
    assert pkt_tight.should_think is True
    assert pkt_tight.reason == "tight_clearance"
    assert scout.stats()["think_skip_ratio"] >= 0.7


def test_metacognition_and_critic_rebind() -> None:
    mem = OnlineSceneMemory()
    mem.remember_place("Alpha", (6.0, 0.0, 0.0), room="lobby")
    mem.remember_place("Beta", (0.0, 4.0, 0.0), room="office")
    mem.remember_place("Gamma", (-5.0, 0.0, 0.0), room="meeting_room")

    class _FakeWaypointsClient:
        def __init__(self) -> None:
            self.skips: list[str] = []

        def go_waypoints(self, *args, **kwargs):
            return {"accepted": True, "task_id": "wp-1"}

        def skip_waypoint(self, reason: str = ""):
            self.skips.append(reason)
            return {"accepted": True, "reason": reason}

    wc = _FakeWaypointsClient()
    ctrl = GuideController(
        critic=ExecutionCritic(target_recede_m=0.8),
        metacognition=MetacognitiveMonitor(stall_window_s=6.0, min_progress_m=0.35),
        waypoints_client=wc,
        arrival_radius_m=0.9,
    )
    state = ctrl.start_tour(
        ["Alpha", "Beta", "Gamma"],
        mem,
        (0.0, 0.0, 0.0, 0.0),
        failure_policy="skip",
        ts=100.0,
    )
    receipt = ctrl.dispatch_waypoints()
    assert receipt["accepted"] is True
    assert state.waypoint_idx == 0

    # Walk to Alpha (6, 0), then approach blocked Beta up to (1.6, 3.0) (1.89 m from Beta).
    poses = [
        (2.0, 0.0, 0.0, 0.0),
        (4.5, 0.0, 0.0, 0.0),
        (6.0, 0.0, 0.0, 1.5),
        (3.8, 1.6, 0.0, 2.5),
        (1.6, 3.0, 0.0, 2.6),
    ]
    for i, pose in enumerate(poses):
        ctrl.step_escort(pose, ts=101.0 + i, memory=mem)

    assert state.waypoint_idx == 1
    assert not [a for a in state.critic_alerts if a.kind == "target_receding"]

    # Now stall near (1.6, 3.0) facing blocked Beta for 10 seconds.
    ctrl.step_escort((1.6, 3.0, 0.0, 2.6), ts=115.0, memory=mem)
    assert wc.skips
    assert ctrl.metacognition.penalty_at(0.0, 4.0, now_ts=116.0) < -0.15


def test_splat_memory_novel_recollection() -> None:
    k = _pinhole_k(320, 240, 60.0)
    mem = OnlineSceneMemory()
    world = WorldInterface(lambda: mem)
    depth = np.full((240, 320), 2.0, dtype=np.float32)
    depth[70:170, 110:210] = 1.4

    for idx, yaw in enumerate((-0.25, 0.25)):
        pose = (0.0, 0.0, 0.0, yaw)
        bgr = _textured_bgr(20 + idx, (320, 240))
        cam_T = camera_pose_from_robot(pose)
        mem.record_snapshot(
            bgr,
            pose[0],
            pose[1],
            pose[2],
            pose[3],
            labels=("display_stand",),
            ts=300.0 + idx * 5.0,
            sequence=idx + 1,
            changed=True,
            depth=depth,
            K=k,
            cam_to_world=cam_T,
        )

    site_id = mem._last_zone_id
    novel_bgr, meta = world.recollect_view(site_id, azimuth_rad=3.05, elevation_rad=0.2, distance_m=1.6, size=(320, 240))
    assert meta["ok"] is True
    assert meta["surfel_count"] > 100
    assert meta["coverage_ratio"] > 0.02
    assert novel_bgr is not None and novel_bgr.shape == (240, 320, 3)

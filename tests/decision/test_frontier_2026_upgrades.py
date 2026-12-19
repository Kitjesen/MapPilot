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


# World tools expose recollect_memory_view and query_place_freshness, reject unscaled uint16 depth, and record failed navigation.
def test_tools_recollect_freshness() -> None:
    k = _pinhole_k(320, 240, 60.0)
    mem = OnlineSceneMemory()
    depth_f = np.full((240, 320), 2.0, dtype=np.float32)
    depth_f[60:180, 100:220] = 1.4
    pose = (0.0, 0.0, 0.0, 0.0)
    mem.record_snapshot(
        _textured_bgr(33, (320, 240)),
        *pose,
        labels=("desk", "monitor"),
        ts=100.0,
        sequence=1,
        changed=True,
        depth=depth_f,
        K=k,
        cam_to_world=camera_pose_from_robot(pose),
    )

    # Unscaled uint16 depth must be rejected cleanly instead of assuming scale=1.0.
    unscaled_u16 = np.full((240, 320), 2000, dtype=np.uint16)
    obs_stub = SimpleNamespace(depth=unscaled_u16, depth_scale_m=None)
    agent_u16 = SimpleNamespace(
        _robot_pos=(0.0, 0.0, 0.0),
        _observation_depth=unscaled_u16,
        _camera_intrinsics=k,
        _latest_observation=obs_stub,
        _backends=SimpleNamespace(scene_memory=mem),
    )
    adapter_u16 = AgentWorldToolAdapter(agent_u16)
    h_u16 = adapter_u16.handlers(None, navigate_fn=lambda **kw: {"accepted": True})
    err_depth = json.loads(asyncio.run(h_u16["query_pixel_depth"](160, 120)))
    assert err_depth["ok"] is False and err_depth["error"] == "depth_unavailable"

    # Scaled uint16 works, recollect_memory_view renders novel image, query_place_freshness returns freshness/prevalence, and nav failure feeds metacognition.
    obs_scaled = SimpleNamespace(depth=unscaled_u16, depth_scale_m=0.001)
    agent_ok = SimpleNamespace(
        _robot_pos=(0.0, 0.0, 0.0),
        _observation_depth=unscaled_u16,
        _camera_intrinsics=k,
        _latest_observation=obs_scaled,
        _backends=SimpleNamespace(scene_memory=mem),
    )
    adapter = AgentWorldToolAdapter(agent_ok)

    async def fail_nav(**kwargs):
        del kwargs
        return {"accepted": False, "status": "FAILED"}

    handlers = adapter.handlers(None, navigate_fn=fail_nav)
    ok_depth = json.loads(asyncio.run(handlers["query_pixel_depth"](160, 120)))
    assert ok_depth["ok"] is True and ok_depth["depth_m"] == pytest.approx(2.0, abs=0.05)

    recol = handlers["recollect_memory_view"](site=mem._last_zone_id, azimuth_deg=170.0)
    recol_meta = json.loads(recol.text)
    assert recol_meta["ok"] is True and len(recol.images) == 1

    fresh = json.loads(handlers["query_place_freshness"](place_or_room=mem._last_zone_id, query_concept="cup"))
    assert fresh["ok"] is True and "freshness" in fresh and "prevalence" in fresh

    nav_fail = json.loads(asyncio.run(handlers["point_to_navigate"](160, 120, 0.85, "check")))
    assert nav_fail["ok"] is False
    assert mem.metacognition.active_taboo_zones()

    # Stale >0.75s _depth_rx_mono rejects even when _observation_rx_mono was refreshed by RGB-only frame.
    import time as _t
    now_mono = _t.monotonic()
    stale_mono = now_mono - 2.0
    agent_stale = SimpleNamespace(
        _robot_pos=(0.0, 0.0, 0.0),
        _observation_depth=unscaled_u16,
        _observation_depth_scale_m=0.001,
        _observation_rx_mono=now_mono,
        _depth_rx_mono=stale_mono,
        _latest_observation=obs_scaled,
        _backends=SimpleNamespace(
            scene_memory=mem,
            SemanticPlannerModule=SimpleNamespace(
                _latest_observation=obs_scaled,
                _latest_observation_rx_mono=stale_mono,
                world_memory=mem,
            ),
        ),
    )
    h_stale = AgentWorldToolAdapter(agent_stale).handlers(None, navigate_fn=fail_nav)
    res_stale = json.loads(asyncio.run(h_stale["query_pixel_depth"](160, 120)))
    assert res_stale["ok"] is False and res_stale["error"] == "depth_unavailable"

    # Owned planner CANCELLED/REJECTED/admission-refusal results do not record spatial taboo; FAILED result does.
    from decision.tasks.world_tools import parse_nav_failure

    assert parse_nav_failure({"accepted": False, "status": "REJECTED"}) == (True, False)
    assert parse_nav_failure({"accepted": False, "reason": "task_active"}) == (True, False)
    assert parse_nav_failure({"ok": False, "error": "depth_unavailable"}) == (True, False)

    mem_nav = OnlineSceneMemory()
    agent_nav = SimpleNamespace(
        _robot_pos=(0.0, 0.0, 0.0),
        _observation_depth=depth_f,
        _camera_intrinsics=k,
        _backends=SimpleNamespace(scene_memory=mem_nav),
    )

    async def cancel_nav(**kwargs):
        del kwargs
        return {"terminal": True, "success": False, "state": "CANCELLED"}

    h_cancel = AgentWorldToolAdapter(agent_nav).handlers(None, navigate_fn=cancel_nav)
    res_cancel = json.loads(asyncio.run(h_cancel["point_to_navigate"](160, 120, 0.85, "preempt")))
    assert res_cancel["ok"] is False and mem_nav.metacognition.active_taboo_zones() == []

    async def busy_nav(**kwargs):
        del kwargs
        return {"accepted": False, "reason": "task_active"}

    h_busy = AgentWorldToolAdapter(agent_nav).handlers(None, navigate_fn=busy_nav)
    res_busy = json.loads(asyncio.run(h_busy["point_to_navigate"](160, 120, 0.85, "busy")))
    assert res_busy["ok"] is False and mem_nav.metacognition.active_taboo_zones() == []

    async def rejected_nav(**kwargs):
        del kwargs
        return {"accepted": False, "state": "TARGET_UNCONFIRMED"}

    h_rej = AgentWorldToolAdapter(agent_nav).handlers(None, navigate_fn=rejected_nav)
    res_rej = json.loads(asyncio.run(h_rej["point_to_navigate"](160, 120, 0.85, "reject")))
    assert res_rej["ok"] is False and mem_nav.metacognition.active_taboo_zones() == []

    async def owned_fail_nav(**kwargs):
        del kwargs
        return {"terminal": True, "success": False, "state": "FAILED"}

    h_fail = AgentWorldToolAdapter(agent_nav).handlers(None, navigate_fn=owned_fail_nav)
    res_fail = json.loads(asyncio.run(h_fail["point_to_navigate"](160, 120, 0.85, "blocked")))
    assert res_fail["ok"] is False and len(mem_nav.metacognition.active_taboo_zones()) == 1

    assert parse_nav_failure({"state": "FAILED", "reason": "static_map_missing"}) == (True, False)
    assert parse_nav_failure({"state": "FAILED", "reason": "pose_unavailable"}) == (True, False)

    agent_unavail = SimpleNamespace(
        _robot_pos=(12.0, 8.0, 0.0),
        _current_robot_pose=None,
        _valid_map_pose=lambda p: p is not None,
        _backends=SimpleNamespace(scene_memory=mem),
    )
    blk = AgentWorldToolAdapter(agent_unavail).world_state_block()
    assert "(pose unavailable)" in blk["block"]

    # Plain unavailable strings fail cleanly without taboo, and point_to_navigate uses sensor clock without double-recording.
    assert parse_nav_failure("Navigation unavailable: navd offline") == (True, False)
    assert parse_nav_failure("Semantic navigation unavailable: no map") == (True, False)

    mem_clk = OnlineSceneMemory()
    agent_clk = SimpleNamespace(
        _robot_pos=(0.0, 0.0, 0.0),
        _observation_depth=depth_f,
        _camera_intrinsics=k,
        _observation_ts=42.0,
        _backends=SimpleNamespace(scene_memory=mem_clk),
    )
    h_unavail = AgentWorldToolAdapter(agent_clk).handlers(
        None, navigate_fn=lambda **kw: "Navigation unavailable: navd offline"
    )
    res_unavail = json.loads(asyncio.run(h_unavail["point_to_navigate"](160, 120, 0.85, "check")))
    assert res_unavail["ok"] is False and mem_clk.metacognition.active_taboo_zones() == []

    h_clk = AgentWorldToolAdapter(agent_clk).handlers(
        None, navigate_fn=lambda **kw: {"terminal": True, "success": False, "state": "FAILED"}
    )
    res_clk = json.loads(asyncio.run(h_clk["point_to_navigate"](160, 120, 0.85, "check")))
    rules_clk = mem_clk.metacognition.active_taboo_zones(now_ts=42.0)
    assert res_clk["ok"] is False and len(rules_clk) == 1 and rules_clk[0].created_ts == 42.0

    # When an owned planner already recorded (gx, gy), point_to_navigate does not double-record or overwrite expires_ts.
    mem_dup = OnlineSceneMemory()
    agent_dup = SimpleNamespace(
        _robot_pos=(0.0, 0.0, 0.0),
        _observation_depth=depth_f,
        _camera_intrinsics=k,
        _observation_ts=999.0,
        _backends=SimpleNamespace(scene_memory=mem_dup),
    )

    async def owned_pre_recorded(**kw):
        mem_dup.metacognition.record_failure((kw["x"], kw["y"]), ts=44.0, reason="stuck")
        return {"owned": True, "terminal": True, "success": False, "state": "FAILED", "ts": 44.0}

    h_dup = AgentWorldToolAdapter(agent_dup).handlers(None, navigate_fn=owned_pre_recorded)
    asyncio.run(h_dup["point_to_navigate"](160, 120, 0.85, "check"))
    rules_after = mem_dup.metacognition.active_taboo_zones(now_ts=44.0)
    assert len(rules_after) == 1 and rules_after[0].reason == "stuck" and rules_after[0].expires_ts == 224.0


# Restored _archive + _places with empty _snapshots derives sim clock across archive/places without wall-clock jump.
def test_freshness_archive_sim_clock() -> None:
    mem = OnlineSceneMemory()
    p_a = mem._places.upsert_zone("office", (0.0, 0.0), ("desk",), ts=10.0)
    mem._places.upsert_zone("kitchen", (8.0, 0.0), ("sofa",), ts=400.0)
    mem._archive.append(SimpleNamespace(ts=450.0))
    assert len(mem._snapshots) == 0

    world = WorldInterface(lambda: mem)
    res_w = world.query_place_freshness(p_a.place_id)
    assert res_w["ok"] is True and res_w["age_s"] == 440.0 and res_w["freshness"] < 1.0

    agent_idle = SimpleNamespace(_robot_pos=(0.0, 0.0, 0.0), _backends=SimpleNamespace(scene_memory=mem))
    h_idle = AgentWorldToolAdapter(agent_idle).handlers(None, navigate_fn=lambda **kw: {"accepted": True})
    res_idle = json.loads(h_idle["query_place_freshness"](place_or_room=p_a.place_id))
    assert res_idle["ok"] is True and res_idle["age_s"] == 440.0 and res_idle["freshness"] < 1.0

    agent_live = SimpleNamespace(
        _robot_pos=(0.0, 0.0, 0.0),
        _current_robot_pose=SimpleNamespace(x=0.0, y=0.0, z=0.0, ts=510.0),
        _backends=SimpleNamespace(scene_memory=mem),
    )
    h_live = AgentWorldToolAdapter(agent_live).handlers(None, navigate_fn=lambda **kw: {"accepted": True})
    res_live = json.loads(h_live["query_place_freshness"](place_or_room=p_a.place_id))
    assert res_live["ok"] is True and res_live["age_s"] == 500.0 and res_live["freshness"] < res_idle["freshness"]


# Live clock anchor advances monotonically once perception stops, while offline unreceived agents still use archive clocks.
def test_freshness_clock_mono_advance(monkeypatch: pytest.MonkeyPatch) -> None:
    import time as _t

    mono = {"t": 1000.0}
    monkeypatch.setattr(_t, "monotonic", lambda: mono["t"])

    mem = OnlineSceneMemory()
    p_a = mem._places.upsert_zone("office", (0.0, 0.0), ("desk",), ts=10.0)
    mem._archive.append(SimpleNamespace(ts=450.0))

    # Offline agent with zero rx_mono falls back to archive clock (450.0 -> age 440.0).
    agent_off = SimpleNamespace(
        _robot_pos=(0.0, 0.0, 0.0),
        _observation_ts=None,
        _observation_rx_mono=0.0,
        _pose_rx_mono=0.0,
        _backends=SimpleNamespace(scene_memory=mem),
    )
    h_off = AgentWorldToolAdapter(agent_off).handlers(None, navigate_fn=lambda **kw: {"accepted": True})
    res_off = json.loads(h_off["query_place_freshness"](place_or_room=p_a.place_id))
    assert res_off["age_s"] == 440.0

    # Live observation advances via monotonic clock once expired instead of freezing at 500.0.
    agent_live = SimpleNamespace(
        _robot_pos=(0.0, 0.0, 0.0),
        _observation_ts=500.0,
        _observation_rx_mono=1000.0,
        _pose_rx_mono=0.0,
        _backends=SimpleNamespace(scene_memory=mem),
    )
    h_live = AgentWorldToolAdapter(agent_live).handlers(None, navigate_fn=lambda **kw: {"accepted": True})
    mono["t"] = 1000.2
    res_fresh = json.loads(h_live["query_place_freshness"](place_or_room=p_a.place_id))
    assert res_fresh["age_s"] == 490.0

    mono["t"] = 1040.0
    res_exp1 = json.loads(h_live["query_place_freshness"](place_or_room=p_a.place_id))
    assert res_exp1["age_s"] == 530.0

    mono["t"] = 1060.0
    res_exp2 = json.loads(h_live["query_place_freshness"](place_or_room=p_a.place_id))
    assert res_exp2["age_s"] == 550.0


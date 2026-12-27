"""Unit and integration tests for 3000m2 office frontier memory, NBV, GSMem, GOAT, and glass grounding."""

from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np
import pytest

from decision.semantic_navigation.active_viewpoints import (
    MemorySiteHint,
    propose_nbv_verification_pose,
    score_frontiers_with_memory,
)
from decision.semantic_navigation.metacognition import MetacognitiveMonitor
from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.scene_memory import FrameObject, OnlineSceneMemory
from decision.semantic_navigation.visual_grounding import bbox_depth_quality, bbox_to_map_coords
from decision.semantic_navigation.world_interface import (
    plan_topdown_label_boxes,
    render_semantic_topdown,
)
from memory.modules.temporal import TemporalMemoryModule

_REPO_ROOT = Path(__file__).resolve().parents[2]
_OFFICE_LAYOUT = _REPO_ROOT / "sim" / "packages" / "worlds" / "office_floor_3000m2" / "layout_metadata.json"


def _textured_bgr(seed: int, size: tuple[int, int] = (320, 240)) -> np.ndarray:
    w, h = size
    rng = np.random.default_rng(seed)
    img = rng.integers(35, 190, size=(h, w, 3), dtype=np.uint8)
    cv2.rectangle(img, (40, 40), (w - 40, h - 40), (int(seed * 37 % 200), 140, 220), 3)
    return img


def _pinhole_k(w: int = 640, h: int = 480, fov_deg: float = 60.0) -> np.ndarray:
    f = (0.5 * w) / math.tan(math.radians(fov_deg * 0.5))
    return np.array([[f, 0.0, 0.5 * (w - 1)], [0.0, f, 0.5 * (h - 1)], [0.0, 0.0, 1.0]], dtype=np.float64)


def _cam_pose_from_robot(pose: tuple[float, float, float, float]) -> np.ndarray:
    x, y, z, yaw = (float(v) for v in pose)
    cy, sy = math.cos(yaw), math.sin(yaw)
    fwd = np.array([cy, sy, 0.0], dtype=np.float64)
    up_w = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    right = np.cross(fwd, up_w)
    right /= max(1e-8, float(np.linalg.norm(right)))
    cam_down = np.cross(fwd, right)
    cam_down /= max(1e-8, float(np.linalg.norm(cam_down)))
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.stack([right, cam_down, fwd], axis=1)
    T[:3, 3] = np.array([x + 0.30 * cy, y + 0.30 * sy, z + 0.45], dtype=np.float64)
    return T


def test_office_3000m2_layout_priors_and_ecrom_ranking() -> None:
    assert _OFFICE_LAYOUT.is_file()
    mem = OnlineSceneMemory()
    seeded = mem.seed_layout_metadata(_OFFICE_LAYOUT, ts=100.0)
    assert seeded["world_id"] == "office_floor_3000m2"
    assert seeded["zones"] >= 13
    assert seeded["pois"] >= 10
    assert seeded["edges"] > 0

    assert mem.query_places("cafe_pantry")
    assert mem.query_places("Horizon Boardroom")

    # Cafe Pantry vs Server Room semantic priors for catering vs electrical targets.
    cafe_xy = (10.0, 25.0)
    server_xy = (26.0, 42.0)
    design_xy = (52.0, 25.0)
    mailroom_xy = (52.0, 42.0)
    ceo_xy = (4.0, 42.0)

    assert mem.frontier_room_prior(*cafe_xy, "find coffee_cart") > mem.frontier_room_prior(*server_xy, "find coffee_cart")
    assert mem.frontier_room_prior(*cafe_xy, "找咖啡餐车") > 0.20
    assert mem.frontier_room_prior(*server_xy, "找配电箱") > mem.frontier_room_prior(*cafe_xy, "找配电箱")
    assert mem.frontier_room_prior(*design_xy, "find microscope") > mem.frontier_room_prior(*cafe_xy, "find microscope")
    assert mem.frontier_room_prior(*mailroom_xy, "find hand_truck") > mem.frontier_room_prior(*ceo_xy, "find hand_truck")

    # Combine ECROM searched suppression + DejaVenu staleness + MetaNav taboo inside rank_frontiers_with_memory.
    img = _textured_bgr(5)
    for i in range(6):
        mem.record_snapshot(
            img,
            cafe_xy[0],
            cafe_xy[1],
            0.3,
            0.05 * i,
            labels=("chalkboard", "waste_bin"),
            ts=200.0 + i * 2.0,
            sequence=i + 1,
            changed=True,
        )
    mon = MetacognitiveMonitor(taboo_radius_m=2.0, taboo_ttl_s=7200.0)
    mon.add_taboo(mailroom_xy, ts=250.0, reason="blocked_door")
    mem.attach_metacognition(mon)

    frontiers = [
        {"id": "cafe_searched", "x": cafe_xy[0], "y": cafe_xy[1], "score": 0.80},
        {"id": "design_stale", "x": design_xy[0], "y": design_xy[1], "score": 0.80},
        {"id": "mailroom_taboo", "x": mailroom_xy[0], "y": mailroom_xy[1], "score": 0.80},
    ]
    ranked = mem.rank_frontiers_with_memory(frontiers, "tool_chest", now_ts=4000.0)
    assert ranked[0]["id"] == "design_stale"
    assert "room_semantic_prior" in ranked[0]["memory_reason"]
    assert "stale_zone_revisit" in ranked[0]["memory_reason"]
    assert ranked[-1]["id"] == "mailroom_taboo"
    assert "taboo_zone" in ranked[-1]["memory_reason"]


def test_surprise_gate_and_persistence(tmp_path: Path) -> None:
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
        events2 = mem2.query_events()
        assert len(events2) >= 1
        assert events2[0]["labels_added"] == ["red_cup"]
    finally:
        t2.stop()


def test_metacognition_and_frontier_scoring_parity(monkeypatch: pytest.MonkeyPatch) -> None:
    mon = MetacognitiveMonitor(taboo_radius_m=1.6, taboo_ttl_s=60.0, stall_window_s=6.0, min_progress_m=0.35)
    diag1 = mon.step(robot_xy=(0.0, 0.0), goal_xy=(2.0, 0.0), ts=100.0)
    assert diag1.should_intervene is False

    diag2 = mon.step(robot_xy=(0.05, 0.0), goal_xy=(2.0, 0.0), ts=108.0)
    assert diag2.should_intervene is True
    assert diag2.action == "skip_waypoint"
    taboo_val = mon.penalty_at(2.0, 0.0, now_ts=110.0)
    assert taboo_val < -0.3

    frontiers = [
        {"id": "taboo_cand", "x": 2.0, "y": 0.0, "score": 0.85},
        {"id": "anchor_cand", "x": 6.0, "y": 0.0, "score": 0.65},
    ]
    hints = [MemorySiteHint(site="cup_1", label="cup", position=(0.0, 5.0, 0.8), state="clear", age_s=10.0)]

    kwargs = dict(
        anchor_positions=((6.1, 0.2),),
        room_priors=(0.0, 0.22),
        taboo_penalties=(taboo_val, 0.0),
        freshness_bonuses=(0.1, 0.6),
    )
    assert mon.penalty_at(2.0, 0.0, now_ts=175.0) == pytest.approx(0.0)
    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    res_default = score_frontiers_with_memory(frontiers, hints, "cup", **kwargs)
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    res_py = score_frontiers_with_memory(frontiers, hints, "cup", **kwargs)

    assert res_default[0]["id"] == res_py[0]["id"] == "anchor_cand"
    assert res_default[1]["id"] == res_py[1]["id"] == "taboo_cand"
    assert res_default[0]["score"] == pytest.approx(res_py[0]["score"], abs=1e-6)
    assert "taboo_zone" in res_py[1]["memory_reason"]
    assert "anchor_proximity" in res_py[0]["memory_reason"]
    assert "stale_zone_revisit" in res_py[0]["memory_reason"]


def test_foreground_bbox_glass_and_background_filter() -> None:
    k = _pinhole_k(640, 480, 65.0)
    cam_T = _cam_pose_from_robot((1.0, 2.0, 0.0, 0.0))

    depth = np.full((480, 640), 7.5, dtype=np.float32)  # Background rear wall.
    depth[210:250, 280:360] = 2.10  # Solid foreground object inside bbox.
    depth[210:215, 280:290] = 0.20  # Sparse specular near glare.
    glass_mask = np.zeros((480, 640), dtype=bool)
    glass_mask[215:245, 345:365] = True
    depth[glass_mask] = 9.20  # Glass IR pass-through depth leakage.

    res = bbox_to_map_coords(
        [270, 200, 370, 270],
        depth,
        k,
        cam_T,
        glass_mask=glass_mask,
        label="coffee_cart",
        standoff_m=0.85,
        robot_xy=(1.0, 2.0),
    )
    assert res["ok"] is True
    assert res["depth_m"] == pytest.approx(2.10, abs=0.06)
    assert res["glass_filtered_pixels"] > 0
    assert res["x"] == pytest.approx(1.0 + 0.30 + 2.10, abs=0.08)
    assert res["goal_xy"][0] < res["x"] - 0.70


def test_topdown_nonoverlapping_labels() -> None:
    mem = OnlineSceneMemory()
    for _ in range(3):
        mem.observe_landmark("coffee_cart", (1.0, 1.0, 0.8), conf=0.9)
        mem.observe_landmark("kettle", (1.05, 1.05, 0.8), conf=0.9)
        mem.observe_landmark("cup", (1.1, 1.0, 0.8), conf=0.9)
        mem.observe_landmark("chair", (1.0, 1.1, 0.5), conf=0.9)
        mem.observe_landmark("doorway", (1.2, 0.9, 1.0), conf=0.95)
    mem.record_pose(0.0, 0.0, 0.3, 0.0)
    mem.record_pose(1.0, 1.0, 0.3, 0.2)
    img = _textured_bgr(17)
    mem.record_snapshot(img, 1.02, 1.02, 0.3, 0.1, labels=("coffee_cart", "kettle"), ts=50.0, changed=True)

    # Verify placement boxes never overlap pairwise.
    reqs = [
        (256, 256, f"ITEM_{i}(1.0,1.0)", (200, 210, 220), 0.36, i)
        for i in range(10)
    ]
    placed = plan_topdown_label_boxes(reqs, 512, reserved_boxes=[(244, 244, 268, 268)])
    assert len(placed) >= 5
    for idx_a, a in enumerate(placed):
        bx0, by0, bx1, by1 = a["box"]
        for b in placed[idx_a + 1 :]:
            ox0, oy0, ox1, oy1 = b["box"]
            disjoint = bx1 <= ox0 or bx0 >= ox1 or by1 <= oy0 or by0 >= oy1
            assert disjoint

    bgr, meta = render_semantic_topdown(
        mem,
        (1.0, 1.0, 0.3, 0.2),
        size_px=512,
        frontier_xy=[(1.1, 1.1), (1.15, 0.95)],
    )
    assert bgr.shape == (512, 512, 3)
    assert meta.size_px == 512

    # Stress-test mixed room badges + densely clustered landmarks (matching final_world_topdown density).
    room_and_lm_reqs = [
        (310, 210, "OFFICE", (175, 225, 255), 0.42, 0),
        (240, 280, "LIVING_ROOM", (175, 225, 255), 0.42, 0),
        (308, 212, "potted_plant(6.4,1.3)", (200, 185, 135), 0.35, 3),
        (305, 214, "potted_plant(6.1,2.8)", (200, 185, 135), 0.35, 3),
        (242, 282, "sofa(4.5,9.7)", (80, 175, 255), 0.35, 3),
        (308, 200, "N8", (240, 225, 120), 0.36, 2),
        (250, 275, "N9", (240, 225, 120), 0.36, 2),
    ]
    mixed_placed = plan_topdown_label_boxes(
        room_and_lm_reqs,
        512,
        reserved_boxes=[(0, 0, 165, 24), (0, 0, 44, 512), (0, 490, 512, 512)],
    )
    assert len(mixed_placed) == len(room_and_lm_reqs)
    for idx_a, a in enumerate(mixed_placed):
        ax0, ay0, ax1, ay1 = a["box"]
        for b in mixed_placed[idx_a + 1 :]:
            bx0, by0, bx1, by1 = b["box"]
            # Require at least 4px open space between 1px pill borders.
            assert ax1 + 3 <= bx0 or ax0 >= bx1 + 3 or ay1 + 3 <= by0 or ay0 >= by1 + 3


def test_cross_room_curiosity_and_diagnostics(tmp_path: Path) -> None:
    """Swept zero-hit start rooms strongly push frontiers toward exit doorways and unvisited rooms."""
    mem = OnlineSceneMemory()
    for _ in range(3):
        mem.observe_landmark("reception desk", (3.0, 2.0, 0.8), conf=0.95)
        mem.observe_landmark("sofa", (4.0, 2.5, 0.5), conf=0.9)
    # Place a doorway leading out of the start reception room toward the corridor / adjacent room.
    mem.observe_landmark("doorway", (10.0, 2.0, 1.0), conf=0.95)

    img = _textured_bgr(13)
    for i in range(6):
        mem.record_snapshot(
            img,
            3.5,
            2.2,
            0.35,
            0.2 * i,
            labels=("sofa", "reception desk"),
            cleared_labels=("backpack",),
            ts=500.0 + i * 2.0,
            sequence=i + 1,
            changed=True,
        )

    frontiers = [
        {"id": "stay_reception", "x": 3.8, "y": 2.1, "score": 0.85},
        {"id": "exit_doorway", "x": 11.4, "y": 2.0, "score": 0.80},
        {"id": "unvisited_room", "x": 16.5, "y": 2.0, "score": 0.80},
    ]
    ranked = mem.rank_frontiers_with_memory(frontiers, "backpack", now_ts=520.0)
    assert ranked[0]["id"] in {"exit_doorway", "unvisited_room"}
    assert ranked[-1]["id"] == "stay_reception"
    assert ranked[0]["score"] > ranked[-1]["score"] + 0.35
    assert "cross_room_doorway_exit" in next(r for r in ranked if r["id"] == "exit_doorway")["memory_reason"]
    assert "unvisited_room_curiosity" in next(r for r in ranked if r["id"] == "unvisited_room")["memory_reason"]

    # Verify doorway exit frontier outscores swept room even via frontier_room_prior directly.
    assert mem.frontier_room_prior(11.4, 2.0, "find backpack") > mem.frontier_room_prior(3.8, 2.1, "find backpack") + 0.25

    diag = mem.memory_diagnostics()
    assert "grand_reception" in diag["visited_rooms"]
    assert diag["ecrom_observations"] >= 6
    assert diag["ecrom_zones"] >= 1
    assert diag["surprise_events"] >= 0
    assert diag["splat_sites"] >= 0


def test_gsmem_query_recollection() -> None:
    """GSMem recalls both surfel views and GOAT visited high-affinity rooms without moving."""
    k = _pinhole_k(320, 240, 60.0)
    mem = OnlineSceneMemory()
    pose = (10.0, 2.0, 0.3, 0.0)
    cam_t = _cam_pose_from_robot(pose)
    depth = np.full((240, 320), 2.1, dtype=np.float32)
    depth[70:170, 110:210] = 1.4

    # Part A: GOAT-Bench Goal 1 visits cafe_pantry observing counter & refrigerator (no kettle label).
    for _ in range(3):
        mem.observe_landmark("refrigerator", (12.0, 2.0, 1.0), conf=0.95)
        mem.observe_landmark("counter", (11.8, 2.2, 0.8), conf=0.90)
    cafe_bgr = _textured_bgr(31, (320, 240))
    mem.record_snapshot(
        cafe_bgr,
        pose[0],
        pose[1],
        pose[2],
        pose[3],
        labels=("refrigerator", "counter"),
        ts=100.0,
        sequence=1,
        changed=True,
        depth=depth,
        K=k,
        cam_to_world=cam_t,
    )

    goat_cands = mem.recollect_candidates_for_query(
        "find the electric kettle", max_views=3, render_size=(192, 144),
    )
    assert len(goat_cands) >= 1
    first = goat_cands[0]
    assert first["room"] == "cafe_pantry"
    assert first["source"] == "visited_room_snapshot"
    assert first["bgr_crop"].shape == (144, 192, 3)
    assert len(first["xyz"]) == 3
    assert len(first["view_pose"]) == 4

    # Unrelated absent target with zero room affinity should return empty recollection.
    assert mem.recollect_candidates_for_query("find the red bicycle") == []

    # Part B: Direct GSMem LocalSplatMemory ingestion recalls a surfel novel view; cleared sites are skipped.
    mem.ingest_region_splats("kettle_bar_1", _textured_bgr(44, (320, 240)), depth, k, cam_t)
    splat_cands = mem.recollect_candidates_for_query("kettle", max_views=3, render_size=(192, 144))
    assert any(c["source"] == "local_splat_memory" and c["site"] == "kettle_bar_1" for c in splat_cands)
    splat_c = next(c for c in splat_cands if c["site"] == "kettle_bar_1")
    assert splat_c["bgr_crop"].shape == (144, 192, 3)
    assert splat_c["coverage_ratio"] > 0.03

    cleared_obj = FrameObject(
        ObjectTarget("c1", "backpack", (11.5, 2.0, 0.5)), 0.9, box=(120, 80, 180, 160), site="cleared_pack",
    )
    mem.record_snapshot(
        cafe_bgr, 10.0, 2.0, 0.3, 0.0, labels=("backpack",), ts=110.0, sequence=2,
        objects=(cleared_obj.target,), regions=(cleared_obj,), changed=True,
    )
    mem.record_snapshot(
        cafe_bgr, 10.0, 2.0, 0.3, 0.0, labels=(), ts=120.0, sequence=3,
        reviews=(
            {
                "site": "cleared_pack",
                "label": "backpack",
                "state": "clear",
                "object_position": [11.5, 2.0, 0.5],
                "observed_ts": 110.0,
                "observed_sequence": 2,
            },
        ),
        changed=True,
    )
    pack_cands = mem.recollect_candidates_for_query("backpack", max_views=3, render_size=(192, 144))
    assert all(c["site"] != "cleared_pack" for c in pack_cands)


def test_nbv_verification_escape(monkeypatch: pytest.MonkeyPatch) -> None:
    """NBV verification escapes blocked/glass angles and clears intervening obstacles."""
    target = (14.0, 8.0, 0.8)
    failed_obs = (14.0, 6.55)  # directly south (-90 deg in target frame)
    base_az = math.atan2(failed_obs[1] - target[1], failed_obs[0] - target[0])

    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    free_pose = propose_nbv_verification_pose(target, failed_obs, standoff_m=1.45)
    assert free_pose is not None
    dist_t = math.hypot(free_pose.x - target[0], free_pose.y - target[1])
    assert dist_t == pytest.approx(1.45, abs=0.22)
    esc_az = math.atan2(free_pose.y - target[1], free_pose.x - target[0])
    ang_diff = abs(math.atan2(math.sin(esc_az - base_az), math.cos(esc_az - base_az)))
    assert ang_diff >= math.radians(25.0)
    expected_yaw = math.atan2(target[1] - free_pose.y, target[0] - free_pose.x)
    assert abs(math.atan2(math.sin(free_pose.yaw - expected_yaw), math.cos(free_pose.yaw - expected_yaw))) < 0.05

    # Block +45 deg and -45 deg sidesteps from south failed observer; NBV must escape to +/-90+ deg.
    blocked_xy = (
        (target[0] + 0.9 * math.cos(base_az + math.radians(45.0)), target[1] + 0.9 * math.sin(base_az + math.radians(45.0))),
        (target[0] + 0.9 * math.cos(base_az - math.radians(45.0)), target[1] + 0.9 * math.sin(base_az - math.radians(45.0))),
        (target[0] + 1.45 * math.cos(base_az + math.radians(45.0)), target[1] + 1.45 * math.sin(base_az + math.radians(45.0))),
    )
    esc_pose = propose_nbv_verification_pose(target, failed_obs, standoff_m=1.45, obstacles_xy=blocked_xy)
    assert esc_pose is not None
    for ox, oy in blocked_xy:
        assert math.hypot(esc_pose.x - ox, esc_pose.y - oy) >= 0.40

    # Complete ring wall around target returns None safely.
    ring = [
        (target[0] + 1.45 * math.cos(a), target[1] + 1.45 * math.sin(a))
        for a in np.linspace(0.0, math.tau, 20, endpoint=False)
    ]
    assert propose_nbv_verification_pose(target, failed_obs, standoff_m=1.45, obstacles_xy=ring) is None


def test_small_object_tight_bbox() -> None:
    """Small tabletop bboxes (<1.5% frame) reject surrounding desk and rear wall leakage."""
    k = _pinhole_k(640, 480, 65.0)
    cam_t = _cam_pose_from_robot((2.0, 3.0, 0.0, 0.0))

    # Loose 40x44 bbox (0.57% frame): outer ring sees 7.20m wall and 2.35m desk; core 55% is 1.95m kettle.
    depth = np.full((480, 640), 7.20, dtype=np.float32)
    depth[256:266, 298:342] = 2.35  # Desk behind/under bottom edge.
    depth[226:256, 309:331] = 1.95  # Kettle core centered in [300, 220, 340, 264].
    res = bbox_to_map_coords(
        [300, 220, 340, 264],
        depth,
        k,
        cam_t,
        label="electric_kettle",
        standoff_m=1.45,
        robot_xy=(2.0, 3.0),
    )
    assert res["ok"] is True
    assert res["depth_m"] == pytest.approx(1.95, abs=0.06)
    assert res["x"] == pytest.approx(2.0 + 0.30 + 1.95, abs=0.08)

    # Sparse central dropout fallback still succeeds without returning error.
    depth_sparse = np.full((480, 640), np.nan, dtype=np.float32)
    depth_sparse[220:225, 300:340] = 2.05
    res_fb = bbox_to_map_coords([300, 220, 340, 264], depth_sparse, k, cam_t, label="thermos")
    assert res_fb["ok"] is True
    assert res_fb["depth_m"] == pytest.approx(2.05, abs=0.05)


def test_glass_dropout_oversized_bbox() -> None:
    """Oversized CLIP sub-crop bboxes with >45% Orbbec glass IR dropout must not snap to glass speckles."""
    k = _pinhole_k(640, 480, 65.0)
    cam_t = _cam_pose_from_robot((14.4, 16.2, 0.48, 2.2))

    # Replicate quick_cone_corridor through-glass failure: [111,0,640,480] (82.7% frame) & 54% NaN holes.
    depth = np.full((480, 640), np.nan, dtype=np.float32)
    depth[0:220, 111:640] = 1.27
    glass_bbox = [111, 0, 640, 480]

    qual = bbox_depth_quality(depth, glass_bbox, img_shape=(480, 640))
    assert qual["area_frac"] > 0.55
    assert qual["invalid_frac"] > 0.45
    assert qual["glass_suspected"] is True
    assert qual["foreground_depth_m"] == pytest.approx(1.27, abs=0.05)

    res = bbox_to_map_coords(glass_bbox, depth, k, cam_t, label="traffic_cone", standoff_m=1.45)
    assert res["ok"] is False
    assert res["error"] == "glass_dropout_oversized_bbox"
    assert res["glass_suspected"] is True

    # Non-glass tight detection still projects cleanly.
    depth_tight = np.full((480, 640), 5.0, dtype=np.float32)
    depth_tight[220:320, 290:360] = 1.90
    tight_box = [290, 220, 360, 320]
    tight_q = bbox_depth_quality(depth_tight, tight_box)
    assert tight_q["glass_suspected"] is False
    assert tight_q["area_frac"] < 0.10
    assert tight_q["invalid_frac"] == pytest.approx(0.0)


def test_goat_unlabeled_keyframe_recall() -> None:
    """GOAT Goal 2 recalls sharp 640x480 room keyframes & unlabeled splats even after ring-buffer eviction."""
    k = _pinhole_k(640, 480, 65.0)
    mem = OnlineSceneMemory(max_snapshots=16, max_highres_snapshots=4)
    depth = np.full((480, 640), 2.4, dtype=np.float32)
    depth[180:340, 240:400] = 1.6

    # Goal 1 visits grand_reception, cafe_pantry, and server_room without detecting Goal 2's 'backpack'.
    for _ in range(3):
        mem.observe_landmark("reception desk", (3.0, 2.0, 0.8), conf=0.95)
        mem.observe_landmark("coffee cart", (10.0, 24.0, 1.0), conf=0.95)
        mem.observe_landmark("server rack", (26.0, 42.0, 1.2), conf=0.95)

    p_rec = (3.0, 2.2, 0.35, 0.1)
    mem.record_snapshot(
        _textured_bgr(71, (640, 480)), *p_rec,
        labels=("reception desk",), ts=10.0, sequence=1, changed=True,
        depth=depth, K=k, cam_to_world=_cam_pose_from_robot(p_rec),
    )
    p_cafe = (10.0, 24.2, 0.35, 0.4)
    mem.record_snapshot(
        _textured_bgr(72, (640, 480)), *p_cafe,
        labels=("coffee cart",), ts=15.0, sequence=2, changed=True,
        depth=depth, K=k, cam_to_world=_cam_pose_from_robot(p_cafe),
    )
    p_srv = (26.0, 42.2, 0.35, -0.5)
    mem.record_snapshot(
        _textured_bgr(73, (640, 480)), *p_srv,
        labels=("server rack",), ts=20.0, sequence=3, changed=True,
        depth=depth, K=k, cam_to_world=_cam_pose_from_robot(p_srv),
    )

    # Walk 22 more corridor snapshots so early snapshots get evicted past max_snapshots=16.
    for i in range(22):
        xp = 18.0 + (i * 1.1)
        pose_i = (xp, 10.0, 0.35, (i % 4) * 0.6)
        mem.record_snapshot(
            _textured_bgr(80 + i, (640, 480)), *pose_i,
            labels=("doorway",), ts=30.0 + i * 2.0, sequence=4 + i, changed=True,
            depth=depth, K=k, cam_to_world=_cam_pose_from_robot(pose_i),
        )

    cands = mem.recollect_candidates_for_query(
        "find the backpack",
        max_views=8,
        room_priors={"grand_reception": 0.28, "cafe_pantry": 0.14, "server_room": -0.25},
    )
    assert len(cands) >= 2
    assert cands[0]["room"] in {"grand_reception", "reception"}
    assert cands[0]["bgr_crop"].shape == (480, 640, 3)
    assert all(c["room"] != "server_room" for c in cands)
    assert any(c["room"] == "cafe_pantry" for c in cands)
    assert len(cands[0]["view_pose"]) == 4 and len(cands[0]["xyz"]) == 3

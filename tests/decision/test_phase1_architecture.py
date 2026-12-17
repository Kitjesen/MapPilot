"""Tests for Phase 1 architecture cleanup: persistence recovery, unified scorer, and public imports."""

from __future__ import annotations

import numpy as np

from decision.frontiers.scorer import FrontierScorer
from decision.frontiers.types import Frontier
from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.scene_memory import (
    _TARGET_SYNONYMS,
    FrameObject,
    LandmarkNode,
    ObjectReference,
    OnlineSceneMemory,
    ViewSnapshot,
    VisitedNode,
    _label_matches_query,
    _query_colour,
    _region_crop_bgr,
    _region_extent,
)
from memory.modules.temporal import TemporalMemoryModule
from memory.spatial.visibility import Surface


def _surf(pos: tuple[float, float, float], size: tuple[float, float, float]) -> Surface:
    px, py, pz = pos
    hx, hy, hz = size[0] * 0.5, size[1] * 0.5, size[2] * 0.5
    pts = np.array(
        [
            [px - hx, py - hy, pz - hz],
            [px + hx, py - hy, pz - hz],
            [px - hx, py + hy, pz - hz],
            [px + hx, py + hy, pz - hz],
            [px - hx, py + hy, pz + hz],
            [px + hx, py + hy, pz + hz],
        ],
        dtype=np.float64,
    )
    return Surface(pts, np.empty((0, 3), dtype=np.float64), 0.05)


# Public symbols stay exported from scene_memory after extraction to focused modules.
def test_scene_memory_reexports():
    assert all(
        obj is not None
        for obj in (
            _TARGET_SYNONYMS,
            FrameObject,
            LandmarkNode,
            ObjectReference,
            OnlineSceneMemory,
            ViewSnapshot,
            VisitedNode,
            _label_matches_query,
            _query_colour,
            _region_crop_bgr,
            _region_extent,
        )
    )


# Places and temporal relations survive SQLite frame eviction and process restart with zero landmark revival.
def test_cross_restart_place_and_rel(tmp_path):
    bgr = np.full((64, 96, 3), 80, dtype=np.uint8)
    temporal1 = TemporalMemoryModule(save_dir=str(tmp_path), max_records=6)
    temporal1.setup()
    temporal1.start()
    mem1 = OnlineSceneMemory(max_nodes=16, max_snapshots=8, max_highres_snapshots=2)
    mem1.use_history(temporal1, "s1")
    mem1.bind_context(("s1", "map-p1", 1))
    try:
        mem1.observe_landmark("refrigerator", (8.0, 1.0, 0.9), conf=0.95)
        mem1.observe_landmark("refrigerator", (8.0, 1.0, 0.9), conf=0.95)
        desk = FrameObject(ObjectTarget("d1", "desk", (1.0, 0.5, 0.37)), 0.98, (10, 20, 70, 55), site="site:d1")
        desk.surface = _surf((1.0, 0.5, 0.37), (1.0, 0.6, 0.74))
        cup = FrameObject(ObjectTarget("c1", "cup", (1.0, 0.5, 0.81)), 0.95, (30, 10, 50, 35), site="site:c1")
        cup.surface = _surf((1.0, 0.5, 0.81), (0.09, 0.09, 0.13))
        mem1.observe_frame([desk, cup], None, ts=10.0, sequence=1)
        mem1.record_snapshot(
            bgr, 1.0, -0.5, 0.0, 1.57, ts=10.0, sequence=1,
            labels=("desk", "cup"), objects=(desk.target, cup.target), regions=(desk, cup), changed=True,
        )
        mem1.remember_place("咖啡角", (8.2, 1.1, 0.0), room="kitchen", summary="靠墙咖啡台", ts=12.0)

        # Exceed both in-RAM snapshot window (8) and SQLite visual_frames cap (6).
        for step in range(2, 12):
            mem1.record_snapshot(
                bgr, 20.0 + step * 2.0, 0.0, 0.0, 0.0, ts=10.0 + step * 5.0, sequence=step,
                labels=("wall",), changed=True,
            )
    finally:
        mem1.finish_visit()
        temporal1.stop()

    temporal2 = TemporalMemoryModule(save_dir=str(tmp_path), max_records=6)
    temporal2.setup()
    temporal2.start()
    mem2 = OnlineSceneMemory(max_nodes=16, max_snapshots=8, max_highres_snapshots=2)
    mem2.use_history(temporal2, "s2")
    mem2.bind_context(("s2", "map-p1", 1))
    try:
        assert mem2.nodes == []
        spots = mem2.query_places("咖啡角")
        assert spots and spots[0]["source"] == "user_note"
        kitchens = mem2.query_places("厨房")
        assert kitchens and kitchens[0]["room_label"] == "kitchen"
        rels = mem2.query_relations(label="cup", active_only=True)
        assert rels and rels[0]["predicate"] == "on" and rels[0]["object_label"] == "desk"
    finally:
        temporal2.stop()


# Unified FrontierScorer uses bound OnlineSceneMemory priors, anchors, and absent support suppression.
def test_unified_frontier_scorer():
    mem = OnlineSceneMemory()
    mem.observe_landmark("refrigerator", (10.0, 0.0, 0.9), conf=0.95)
    mem.observe_landmark("refrigerator", (10.0, 0.0, 0.9), conf=0.95)
    mem.observe_landmark("toilet", (-10.0, 0.0, 0.5), conf=0.95)
    mem.observe_landmark("toilet", (-10.0, 0.0, 0.5), conf=0.95)
    mon = FrameObject(ObjectTarget("m1", "monitor", (0.5, 0.2, 1.1)), 0.95, site="site:mon")
    mon.surface = _surf((0.5, 0.2, 1.1), (0.5, 0.1, 0.4))
    mem.observe_frame([mon], None, ts=10.0, sequence=1)

    scorer = FrontierScorer()
    scorer.set_scene_memory(mem)
    scorer._frontiers = [
        Frontier(frontier_id=1, center_world=np.array([-10.0, 0.2]), distance=3.0),
        Frontier(frontier_id=2, center_world=np.array([10.0, 0.2]), distance=3.0),
    ]
    ranked = scorer.score_frontiers("水瓶", np.array([0.0, 0.0]))
    assert ranked[0].frontier_id == 2
    assert "room_semantic_prior" in ranked[0].memory_reason

    scorer._frontiers = [
        Frontier(frontier_id=3, center_world=np.array([5.0, 5.0]), distance=2.0),
        Frontier(frontier_id=4, center_world=np.array([0.6, 0.2]), distance=4.0),
    ]
    ranked_anchor = scorer.score_frontiers("显示器旁边的红杯子", np.array([0.0, 0.0]))
    assert ranked_anchor[0].frontier_id == 4
    assert "anchor_proximity" in ranked_anchor[0].memory_reason
    assert "memory_reason" in ranked_anchor[0].to_dict()

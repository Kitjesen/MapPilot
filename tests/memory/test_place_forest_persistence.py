"""Unit tests for downward support-plane grazing clearance and SQLite place/relation persistence."""

from __future__ import annotations

import math

import numpy as np

from memory.spatial.place_forest import SemanticPlaceForest
from memory.spatial.relations import LocatedEntity, TemporalRelationGraph
from memory.spatial.visibility import DepthView, Surface
from memory.storage.temporal_store import TemporalStore


def _downward_pose() -> np.ndarray:
    sin_a = 0.35
    cos_a = math.sqrt(1.0 - sin_a * sin_a)
    return np.array(
        [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, -sin_a, cos_a, 0.0],
            [0.0, -cos_a, -sin_a, 1.20],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


# Downward pitched view clears an emptied object even when bottom sample rays graze the support tabletop.
def test_downward_grazing_clearance(monkeypatch):
    pose = _downward_pose()
    k = np.array([[100.0, 0.0, 5.0], [0.0, 100.0, 5.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    pts = []
    depth_clear = np.full((10, 10), 1.90, dtype=np.float64)
    for r in range(5):
        yc = (r - 2.0) * 1.50 / 100.0
        for c in range(5):
            xc = (c - 2.0) * 1.50 / 100.0
            cam_pt = np.array([xc, yc, 1.50], dtype=np.float64)
            w_pt = pose[:3, :3] @ cam_pt + pose[:3, 3]
            pts.append(w_pt)
            if r == 4:
                iu = int(round(5.0 + 100.0 * xc / 1.50))
                iv = int(round(5.0 + 100.0 * yc / 1.50))
                depth_clear[iv, iu] = 1.55
    pts_arr = np.asarray(pts, dtype=np.float64)
    nearby = np.array([pose[:3, :3] @ np.array([0.04, 0.04, 1.50]) + pose[:3, 3]])
    # Nearby reference patch rests stably on the surrounding desk surface (depth=1.50).
    depth_clear[8, 8] = 1.50
    surf = Surface(pts_arr, nearby, 0.08)

    depth_short = depth_clear.copy()
    for c in range(5):
        xc = (c - 2.0) * 1.50 / 100.0
        yc = 2.0 * 1.50 / 100.0
        iu = int(round(5.0 + 100.0 * xc / 1.50))
        iv = int(round(5.0 + 100.0 * yc / 1.50))
        depth_short[iv, iu] = 1.50

    depth_blocked = depth_clear.copy()
    depth_blocked[5, 5] = 0.90

    depth_drift = np.full((10, 10), 1.88, dtype=np.float64)

    for disable in ("0", "1"):
        if disable == "1":
            monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
        else:
            monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
        res_clear = DepthView(depth_clear, 1.0, k, pose, (0.2, 8.0)).review_many([surf])[0][0]
        res_short = DepthView(depth_short, 1.0, k, pose, (0.2, 8.0)).review_many([surf])[0][0]
        res_blk = DepthView(depth_blocked, 1.0, k, pose, (0.2, 8.0)).review_many([surf])[0][0]
        res_drift = DepthView(depth_drift, 1.0, k, pose, (0.2, 8.0)).review_many([surf])[0][0]
        assert res_clear == "clear"
        assert res_short == "partial"
        assert res_blk == "partial"
        assert res_drift == "unresolved"


# Place forest resolves bilingual zones/spots, preserves sources, and isolates map/epoch rows in SQLite.
def test_place_and_relation_store(tmp_path):
    db_path = str(tmp_path / "temporal.db")
    forest = SemanticPlaceForest()
    z1 = forest.upsert_zone("kitchen", (10.0, 2.0), ["refrigerator", "sink"], ts=10.0, snapshot_id="snap_01")
    z2 = forest.upsert_zone("office", (1.0, 0.5), ["desk", "monitor"], ts=20.0, snapshot_id="snap_02")
    spot = forest.remember_spot("靠窗工位", (1.2, 0.8), summary="平时放红杯子的桌子", ts=25.0)
    assert spot.parent_place_id == z2.place_id and spot.source == "user_note"
    assert z1.source == "camera" and z2.place_id in z1.neighbors

    graph = TemporalRelationGraph()
    desk = LocatedEntity("s_desk", "desk", (1.0, 0.5, 0.37), (1.0, 0.6, 0.74))
    cup = LocatedEntity("s_cup", "cup", (1.1, 0.6, 0.80), (0.09, 0.09, 0.13))
    graph.observe_frame([desk, cup], "snap_02", 20.0)
    graph.retract_site("s_cup", ended_ts=40.0, snapshot_id="snap_05", reason="site_clear")

    store = TemporalStore(db_path)
    try:
        store.save_places("map-a", 1, forest.to_rows())
        store.save_relations("map-a", 1, graph.export_rows())
        assert store.load_places("map-a", 2) == []
        assert store.load_relations("map-b", 1) == []

        reloaded_forest = SemanticPlaceForest()
        reloaded_forest.load_rows(store.load_places("map-a", 1))
        assert reloaded_forest.query("茶水间")[0]["room_label"] == "kitchen"
        assert reloaded_forest.query("靠窗工位")[0]["source"] == "user_note"
        assert reloaded_forest.place_at(1.2, 0.8).name == "靠窗工位"
        assert reloaded_forest.place_at(10.2, 2.1).room_label == "kitchen"

        reloaded_graph = TemporalRelationGraph()
        reloaded_graph.load_rows(store.load_relations("map-a", 1))
        assert reloaded_graph.query(site="s_cup", as_of=25.0, active_only=True)[0].predicate == "on"
        assert reloaded_graph.query(site="s_cup", active_only=True) == []
        assert reloaded_graph.query(site="s_cup")[0].ended_ts == 40.0
    finally:
        store.close()


# Background-bleed rays at silhouette/handle edges are stripped identically by Rust and Python sampling.
def test_sample_strips_bg_bleed(monkeypatch):
    pose = np.array(
        [
            [0.0, 0.0, 1.0, 0.0],
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, -1.0, 0.0, 0.87],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    k = np.array([[260.0, 0.0, 160.0], [0.0, 260.0, 120.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    depth = np.full((240, 320), 1.45, dtype=np.float64)
    depth[90:180, 90:149] = 1.10

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    surf_rust = DepthView(depth, 1.0, k, pose, (0.25, 5.0)).sample((90, 90, 180, 180))

    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    surf_py = DepthView(depth, 1.0, k, pose, (0.25, 5.0)).sample((90, 90, 180, 180))

    assert surf_rust is not None and surf_py is not None
    assert len(surf_rust.points) == 20 and len(surf_py.points) == 20
    assert len(surf_rust.nearby) == 25 and len(surf_py.nearby) == 25
    assert np.allclose(surf_rust.points, surf_py.points)
    assert abs(surf_rust.margin_m - (0.05 + 0.02 * 1.10)) < 1e-6
    assert abs(surf_rust.margin_m - surf_py.margin_m) < 1e-9

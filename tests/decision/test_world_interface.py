"""Unit tests for persistent 3D scene memory, 3DWorld-Nav interface, dynamic standoffs, and MultiGoalEvaluator."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from sim.evaluation.ai2thor.bridge import MultiGoalEvaluator
from sim.scripts.mujoco.rgbd_visual_explore_acceptance import assess

from decision.semantic_navigation.observation import ObjectTarget, dynamic_standoff_radii
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from decision.semantic_navigation.visual_grounding import (
    VisualSearchCandidate,
    _project_patch_world_points,
    project_bbox_to_target,
    project_visual_point_to_target,
    render_frontier_snapshots,
    render_topdown_minimap,
)
from decision.semantic_navigation.world_interface import (
    WorldInterface,
    WorldTopdownMeta,
    render_semantic_topdown,
    render_snapshot_crop,
)
from decision.tasks.world_tools import AgentWorldToolAdapter
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.sensor import CameraIntrinsics


def test_persistent_scene_memory_context_and_snapshots(tmp_path: Path):
    mem = OnlineSceneMemory(max_nodes=32, max_snapshots=10, max_highres_snapshots=2)
    assert mem.bind_context(("boot-1", "map-a", 1)) is False

    mem.observe_landmark("sofa", (3.0, -1.5, 0.45), conf=0.82)
    mem.observe_landmark("sofa", (3.2, -1.4, 0.45), conf=0.90)
    mem.observe_landmark("doorway", (1.2, 0.0, 1.0), conf=0.75)

    frame = np.full((240, 320, 3), 90, dtype=np.uint8)
    s1 = mem.record_snapshot(frame, 0.0, 0.0, 0.85, 0.0, labels=("sofa",), ts=1.0)
    assert s1 is not None and s1.snapshot_id == "snap_01"
    # Deduplicated near identical pose
    assert mem.record_snapshot(frame, 0.1, 0.1, 0.85, 0.05, labels=("sofa",), ts=2.0) is None
    s2 = mem.record_snapshot(frame, 1.5, 0.0, 0.85, 0.2, labels=("chair",), ts=3.0)
    s3 = mem.record_snapshot(frame, 3.0, 0.2, 0.85, -0.4, labels=("dining table",), ts=4.0)
    assert s2 is not None and s3 is not None
    # High-res buffer kept only for newest 2 snapshots
    assert s1.full_bgr is None
    assert s2.full_bgr is not None and s3.full_bgr is not None

    # Same context does NOT wipe memory
    assert mem.bind_context(("boot-1", "map-a", 1)) is False
    hits = mem.query_landmarks("couch")
    assert len(hits) == 1
    assert hits[0]["hits"] == 2
    assert hits[0]["room"] == "living_room"
    assert len(mem.room_clusters()) >= 1
    assert len(mem.list_snapshots(room="living_room")) >= 1

    # Snapshot compatibility with render_frontier_snapshots
    cand = VisualSearchCandidate(
        label="A", x=2.5, y=0.0, z=0.85, yaw=0.0, route_cost_m=2.0,
        visible_cells=20, score=80.0, rel_bearing_deg=0.0, compass_dir="E",
    )
    collage = render_frontier_snapshots([cand], mem.snapshots)
    assert collage is not None and collage.ndim == 3

    # JSON roundtrip + mismatch context guard
    save_file = mem.save_json(tmp_path / "world_mem.json")
    loaded_same = OnlineSceneMemory.load_json(save_file, expected_context=("boot-1", "map-a", 1))
    assert len(loaded_same.query_landmarks("sofa")) == 1
    loaded_diff = OnlineSceneMemory.load_json(save_file, expected_context=("boot-1", "map-b", 1))
    assert loaded_diff.nodes == []

    # Context change wipes memory
    assert mem.bind_context(("boot-1", "map-b", 1)) is True
    assert mem.nodes == [] and mem.snapshots == []


def test_topdown_projection_and_unprojection_roundtrip():
    mem = OnlineSceneMemory()
    mem.observe_landmark("sofa", (4.0, 2.0, 0.5), conf=0.9)
    mem.observe_landmark("bed", (-3.5, 1.8, 0.6), conf=0.85)
    mem.observe_landmark("toilet", (-2.0, -3.2, 0.5), conf=0.9)
    mem.observe_landmark("refrigerator", (3.2, -2.8, 1.2), conf=0.8)

    robot = PoseStamped(Pose(Vector3(0.0, 0.0, 0.87), Quaternion.from_yaw(0.3)), frame_id="map", ts=1.0)
    bgr, meta = render_semantic_topdown(mem, robot, range_m=10.0, size_px=512)
    assert bgr.shape == (512, 512, 3)

    for wx, wy in ((4.0, 2.0), (-3.5, 1.8), (-2.0, -3.2), (3.2, -2.8), (0.0, 0.0)):
        u_norm, v_norm = meta.world_to_norm(wx, wy)
        ux, uy = meta.unproject_norm(u_norm, v_norm)
        assert math.hypot(ux - wx, uy - wy) < 0.05

    with pytest.raises(ValueError):
        meta.unproject_norm(-5.0, 500.0)
    with pytest.raises(ValueError):
        meta.unproject_norm(500.0, 1005.0)
    with pytest.raises(ValueError):
        WorldTopdownMeta(0.0, 0.0, 10.0, 512).unproject_norm(float("nan"), 100.0)


def test_snapshot_crop_and_world_interface_facade():
    mem = OnlineSceneMemory()
    live = np.full((480, 640, 3), 120, dtype=np.uint8)
    live[120:240, 200:360] = (40, 180, 230)
    snap = mem.record_snapshot(live, 1.0, -0.5, 0.87, 0.0, labels=("sofa",), ts=5.0)
    assert snap is not None

    panel_def, meta_def = render_snapshot_crop(live, None, title="default center")
    assert panel_def.shape == (240, 640, 3)
    assert meta_def["bbox_norm"] == [250.0, 200.0, 750.0, 800.0]

    panel_clamp, meta_clamp = render_snapshot_crop(live, [-50.0, 10.0, 1200.0, 990.0], title="clamped")
    assert panel_clamp.shape == (240, 640, 3)
    assert meta_clamp["bbox_norm"][0] >= 0.0 and meta_clamp["bbox_norm"][2] <= 1000.0

    world = WorldInterface(lambda: mem)
    with pytest.raises(ValueError):
        world.resolve_topdown_point(500.0, 500.0)

    td_bgr, td_payload = world.render_topdown((1.0, -0.5, 0.87, 0.0))
    assert td_bgr.shape[2] == 3 and "robot_uv_norm" in td_payload
    wx, wy = world.resolve_topdown_point(*td_payload["robot_uv_norm"])
    assert math.hypot(wx - 1.0, wy + 0.5) < 0.05

    snap_panel, snap_meta = world.inspect_view(live, source=snap.snapshot_id, bbox_norm=[300, 250, 580, 520])
    assert snap_panel is not None and snap_panel.shape == (240, 640, 3) and snap_meta["ok"] is True

    miss_panel, miss_meta = world.inspect_view(live, source="snap_99")
    assert miss_panel is None and miss_meta["ok"] is False


def test_dynamic_standoff_and_multigoal_evaluator():
    robot = PoseStamped(Pose(Vector3(0.0, 0.0, 0.87)), frame_id="map", ts=1.0)
    small = ObjectTarget("o1", "houseplant", (2.0, 0.0, 0.5))
    elevated_tv = ObjectTarget("o2", "television", (3.0, 1.0, 1.45))

    r_small = dynamic_standoff_radii(small, robot, 0.72)
    r_tv = dynamic_standoff_radii(elevated_tv, robot, 0.72)
    r_high_tv = dynamic_standoff_radii(ObjectTarget("o2b", "television", (3.0, 1.0, 1.89)), robot, 0.72)
    r_bed = dynamic_standoff_radii(ObjectTarget("o3", "bed", (3.0, 0.0, 0.45)), robot, 0.72)
    r_fridge = dynamic_standoff_radii(ObjectTarget("o4", "refrigerator", (3.0, 0.0, 1.35)), robot, 0.72)
    assert r_small[0] == pytest.approx(0.72)
    assert len(r_tv) == 4 and r_tv[0] == pytest.approx(0.98) and max(r_tv) <= 1.35
    assert r_high_tv[0] == pytest.approx(1.18) and r_high_tv[1] < r_high_tv[0] and max(r_high_tv) <= 1.35
    assert max(r_bed) <= 1.45 and max(r_fridge) <= 1.45

    stand_tv = ObjectTarget("o2c", "television", (3.0, 1.0, 1.03))
    r_stand_tv = dynamic_standoff_radii(stand_tv, robot, 0.72)
    assert len(r_stand_tv) == 4 and r_stand_tv[0] == pytest.approx(1.05) and 0.72 in r_stand_tv and max(r_stand_tv) <= 1.35

    high_lamp = ObjectTarget("o2d", "desklamp", (3.0, 1.0, 1.52))
    r_high_lamp = dynamic_standoff_radii(high_lamp, robot, 0.72)
    assert r_high_lamp[0] == pytest.approx(1.26) and max(r_high_lamp) <= 1.35
    tall_lamp = ObjectTarget("o2e", "desklamp", (3.0, 1.0, 1.17))
    r_tall_lamp = dynamic_standoff_radii(tall_lamp, robot, 0.72)
    assert r_tall_lamp[0] == pytest.approx(1.20) and max(r_tall_lamp) <= 1.35
    low_lamp = ObjectTarget("o2f", "desklamp", (3.0, 1.0, 0.92))
    r_low_lamp = dynamic_standoff_radii(low_lamp, robot, 0.72)
    assert r_low_lamp[0] == pytest.approx(0.72)

    reachable = [{"x": 0.0, "y": 0.0, "z": round(i * 0.25, 2)} for i in range(25)]
    objects = [
        {"objectId": "Bed|1", "objectType": "Bed", "position": {"x": 0.0, "y": 0.3, "z": 3.0}},
        {"objectId": "Chair|1", "objectType": "Chair", "position": {"x": 0.0, "y": 0.3, "z": 6.0}},
    ]
    evaluator = MultiGoalEvaluator(reachable, objects, ["Bed", "Chair"], {"x": 0.0, "y": 0.0, "z": 0.0})
    assert math.isfinite(evaluator.l_star_1_5) and evaluator.l_star_1_5 > 3.0

    scored = evaluator.score_episode(
        run_succeeded=True,
        subgoal_checkpoints=[
            {"pos_unity": {"x": 0.0, "y": 0.0, "z": 2.1}, "verified": True},
            {"pos_unity": {"x": 0.0, "y": 0.0, "z": 5.2}, "verified": True},
        ],
        total_path_length_m=6.0,
    )
    assert scored["all_success_1_5m"] is True
    assert scored["all_success_1_0m"] is True
    assert scored["subgoal_sr_1_5m"] == 1.0
    assert 0.0 < scored["spl_1_5m"] <= 1.0


def test_industrial_zone_inference_and_synonyms(tmp_path: Path):
    mem = OnlineSceneMemory()
    mem.observe_landmark("workbench", (52.0, 29.5, 0.9), conf=0.85)
    mem.observe_landmark("tool cart", (58.7, 32.5, 0.8), conf=0.88)
    mem.observe_landmark("storage rack", (72.5, 48.0, 1.8), conf=0.92)
    mem.observe_landmark("CNC machine", (46.5, 36.8, 1.6), conf=0.91)

    # Single-hit observations stay provisional and do not vote into room zones or disk persistence.
    single_cart = mem.query_landmarks("工具车")
    assert len(single_cart) == 1
    assert single_cart[0]["provisional"] is True and single_cart[0]["confirmed"] is False
    assert single_cart[0]["room"] == "unknown"
    saved_single = mem.save_json(tmp_path / "single.json")
    assert OnlineSceneMemory.load_json(saved_single).nodes == []

    # Second hit promotes landmarks to confirmed, enabling zone inference and disk persistence.
    mem.observe_landmark("workbench", (52.1, 29.6, 0.9), conf=0.86)
    mem.observe_landmark("tool cart", (58.6, 32.4, 0.8), conf=0.89)
    mem.observe_landmark("storage rack", (72.4, 48.1, 1.8), conf=0.93)
    mem.observe_landmark("CNC machine", (46.6, 36.7, 1.6), conf=0.92)

    cart_hits = mem.query_landmarks("工具车")
    assert len(cart_hits) == 1 and cart_hits[0]["confirmed"] is True and cart_hits[0]["room"] == "workbench_area"
    rack_hits = mem.query_landmarks("warehouse rack")
    assert len(rack_hits) == 1 and rack_hits[0]["room"] == "warehouse_racks"
    cnc_hits = mem.query_landmarks("machining")
    assert len(cnc_hits) == 1 and cnc_hits[0]["room"] == "machining_bay"
    saved_confirmed = mem.save_json(tmp_path / "confirmed.json")
    assert len(OnlineSceneMemory.load_json(saved_confirmed).nodes) == 4


def test_factory_workshop_assess_single_and_compound(tmp_path: Path):
    motion_rows = [
        {"x": 61.0, "y": 20.0, "driving": True},
        {"x": 58.7, "y": 31.2, "driving": True},
        {"x": 70.0, "y": 46.0, "driving": True},
    ]
    (tmp_path / "motion.jsonl").write_text(
        "\n".join(json.dumps(r) for r in motion_rows) + "\n",
        encoding="utf-8",
    )

    single_report = {
        "agent_mode": True,
        "found_verified": True,
        "accepted_goals": 1,
        "vlm_calls": 1,
        "frontiers_extracted_total": 0,
    }
    (tmp_path / "rgbd-explore-report.json").write_text(json.dumps(single_report), encoding="utf-8")
    # Put final robot right beside equip_cart_manual_east for single check.
    (tmp_path / "motion.jsonl").write_text(
        json.dumps({"x": 58.7, "y": 31.0, "driving": True}) + "\n",
        encoding="utf-8",
    )
    single_res = assess(tmp_path, target_preset="red_tool_cart")
    assert single_res["ok"] is True
    assert single_res["nearest_target_name"] == "equip_cart_manual_east"

    (tmp_path / "motion.jsonl").write_text(
        "\n".join(json.dumps(r) for r in motion_rows) + "\n",
        encoding="utf-8",
    )
    compound_report = {
        "agent_mode": True,
        "found_verified": True,
        "accepted_goals": 2,
        "vlm_calls": 2,
        "frontiers_extracted_total": 2,
        "completed_targets": [
            {"index": 0, "label": "red rolling tool cart", "x": 58.7, "y": 31.1, "z": 0.6, "yaw": 1.57},
            {"index": 1, "label": "orange storage rack", "x": 70.0, "y": 46.0, "z": 0.6, "yaw": 0.0},
        ],
    }
    (tmp_path / "rgbd-explore-report.json").write_text(json.dumps(compound_report), encoding="utf-8")
    comp_res = assess(tmp_path, target_preset="compound_cart_rack")
    assert comp_res["ok"] is True
    assert len(comp_res["subgoals"]) == 2
    assert comp_res["subgoals"][0]["nearest_target_name"] == "equip_cart_manual_east"
    assert comp_res["subgoals"][1]["nearest_target_name"] == "storage_0"
    assert comp_res["subgoals"][1]["verified"] is True

    # Recorded factory run: a drawer cart was reported as the warehouse rack.
    compound_report["completed_targets"][1].update(x=57.781, y=42.771)
    (tmp_path / "rgbd-explore-report.json").write_text(json.dumps(compound_report), encoding="utf-8")
    result = assess(tmp_path, target_preset="compound_cart_rack")
    rack = result["subgoals"][1]
    assert rack["surface_dist_m"] == 13.519
    assert rack["agent_confirmed"] is True
    assert rack["verified"] is False and result["ok"] is False
    assert "compound_subgoal_failed:storage_rack" in result["blockers"]


# Verify scene memory Rust vs Python parity, including MIN_CONFIRMED_HITS=2 gating.
def test_scene_memory_kernel_parity(monkeypatch: pytest.MonkeyPatch):
    def _run(disable_rust: bool):
        if disable_rust:
            monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
        else:
            monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
        mem = OnlineSceneMemory()
        mem.observe_landmark("bed", (1.0, 0.5, 0.5), conf=0.95)
        mem.observe_landmark("sink", (1.2, 0.6, 0.9), conf=0.70)
        mem.observe_landmark("sink", (1.25, 0.65, 0.9), conf=0.72)
        mem.observe_landmark("sofa", (-5.0, -3.0, 0.5), conf=0.88)
        mem.observe_landmark("doorway", (0.0, 0.0, 1.0), conf=0.80)

        mem.record_pose(0.0, 0.0, 0.85, 0.0, snapshot_id="snap_01")
        mem.record_pose(1.5, 0.0, 0.85, 0.1)
        mem.record_pose(3.2, 0.0, 0.85, 0.2, snapshot_id="snap_02")
        mem.record_pose(0.2, 0.1, 0.85, 3.0)
        return (
            mem.room_clusters(anchor_xy=(0.0, 0.0)),
            mem.visited_node_table((0.5, 0.2, 0.85, 0.3), limit=8),
            mem.summarize_for_prompt((0.0, 0.0)),
            [n.to_dict() for n in mem.nodes],
        )

    rs_clusters, rs_table, rs_summary, rs_nodes = _run(False)
    py_clusters, py_table, py_summary, py_nodes = _run(True)

    assert rs_clusters == py_clusters
    assert rs_table == py_table
    assert rs_summary == py_summary
    assert rs_nodes == py_nodes
    # Confirmed sink (2 hits) votes bathroom even with higher-conf 1-hit bed nearby;
    # single-hit sofa cluster remains unknown and provisional.
    assert rs_clusters[0]["room"] == "bathroom"
    assert rs_clusters[0]["provisional"] is False
    assert rs_clusters[0]["labels"][0] == "sink"
    assert rs_clusters[1]["room"] == "unknown"
    assert rs_clusters[1]["provisional"] is True


# Verify occupancy, frontier, and rejected overlays pass through WorldInterface and world tools.
def test_topdown_overlay_passthrough(monkeypatch: pytest.MonkeyPatch):
    mem = OnlineSceneMemory()
    mem.observe_landmark("sofa", (2.0, 1.0, 0.5), conf=0.9)
    mem.observe_landmark("sofa", (2.1, 1.0, 0.5), conf=0.9)

    occ = np.ones((40, 40), dtype=np.uint8)
    occ[20, 28:32] = 2
    frontiers = [(1.8, -0.5), (-1.2, 1.5)]
    rejected = [(0.8, 0.8, 0.4)]

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_bgr, rs_meta = render_semantic_topdown(
        mem,
        (0.0, 0.0, 0.85, 0.0),
        range_m=6.0,
        size_px=256,
        occ_grid=occ,
        occ_origin_x=-4.0,
        occ_origin_y=-4.0,
        occ_res_m=0.20,
        frontier_xy=frontiers,
        rejected_xy=rejected,
    )
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_bgr, py_meta = render_semantic_topdown(
        mem,
        (0.0, 0.0, 0.85, 0.0),
        range_m=6.0,
        size_px=256,
        occ_grid=occ,
        occ_origin_x=-4.0,
        occ_origin_y=-4.0,
        occ_res_m=0.20,
        frontier_xy=frontiers,
        rejected_xy=rejected,
    )
    assert rs_bgr.shape == py_bgr.shape == (256, 256, 3)
    assert rs_meta == py_meta
    assert int(np.all(rs_bgr == (195, 205, 215), axis=2).sum()) > 15
    assert int(np.all(py_bgr == (195, 205, 215), axis=2).sum()) > 15

    # WorldInterface + AgentWorldToolAdapter overlay hook passthrough.
    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    dmap_stub = SimpleNamespace(grid=occ, origin=-4.0, res=0.20)
    cmd_stub = SimpleNamespace(depth_map=dmap_stub)
    cand_stub = VisualSearchCandidate("A", 1.5, 0.0, 0.4, 0.0, 1.5, 20, 50.0, 0.0, "E")
    planner_stub = SimpleNamespace(
        world_memory=mem,
        _visual_search_pending={"projected": [cand_stub]},
        _visual_rejected_positions=rejected,
    )
    agent_stub = SimpleNamespace(
        _backends={"nav.commands": cmd_stub, "SemanticPlannerModule": planner_stub},
        _current_robot_pose=(0.0, 0.0, 0.85, 0.0),
    )
    adapter = AgentWorldToolAdapter(agent_stub)
    hooked_bgr, _ = adapter._world.render_topdown((0.0, 0.0, 0.85, 0.0), range_m=6.0, size_px=256)
    assert int(np.all(hooked_bgr == (195, 205, 215), axis=2).sum()) > 15


# Verify visual_grounding projection and minimap parity across Rust and Python backends.
def test_visual_grounding_parity(monkeypatch: pytest.MonkeyPatch):
    h, w = 480, 640
    intr = CameraIntrinsics(fx=520.0, fy=520.0, cx=320.0, cy=240.0, width=w, height=h)
    mat = np.array(
        [
            [0.0, 0.0, 1.0, 1.0],
            [-1.0, 0.0, 0.0, -0.5],
            [0.0, -1.0, 0.0, 0.6],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    depth = np.full((h, w), 6.0, dtype=np.float32)
    depth[230:250, 310:330] = 2.2
    cands = [VisualSearchCandidate("A", 4.0, 1.0, 0.5, 0.2, 4.1, 30, 40.0, 14.0, "NE", pixel_uv=(280, 240))]
    views = [{"x": 0.0, "y": 0.0, "yaw": 0.0, "range_m": 8.0, "horizontal_fov_rad": 1.1}]

    def _run(disable_rust: bool):
        if disable_rust:
            monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
        else:
            monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
        patch = _project_patch_world_points(320, 240, 8, depth, intr, mat, 0.35, 20.0)
        pt = project_visual_point_to_target(500.0, 500.0, depth, intr, mat, object_id="p1", label="chair")
        box = project_bbox_to_target((290, 210, 350, 270), depth, intr, mat, object_id="b1", label="chair")
        mini = render_topdown_minimap(
            (0.0, 0.0, 0.5, 0.0),
            cands,
            views=views,
            visited_goals=[(0.0, 0.0, 0.5, 0.0)],
            rejected_targets=[(2.0, 1.0, 0.5)],
            demoted_targets=[(-1.0, 1.0, 0.5)],
        )
        return patch, pt, box, mini

    rs_patch, rs_pt, rs_box, rs_mini = _run(False)
    py_patch, py_pt, py_box, py_mini = _run(True)
    np.testing.assert_allclose(rs_patch, py_patch, atol=1e-9)
    assert rs_pt is not None and py_pt is not None
    assert rs_pt[0].position == pytest.approx(py_pt[0].position, abs=1e-9)
    assert rs_pt[1] == py_pt[1]
    assert rs_box is not None and py_box is not None
    assert rs_box[0].position == pytest.approx(py_box[0].position, abs=1e-9)
    assert rs_box[1] == py_box[1]
    assert rs_mini.shape == py_mini.shape == (320, 320, 3)
    assert int((rs_mini != 24).sum()) > 1000


# Verify OnlineDepthMap.render_map_bgr parity across Rust and Python backends.
def test_online_grid_render_parity(monkeypatch: pytest.MonkeyPatch):
    from sim.evaluation.ai2thor.bridge import OnlineDepthMap, ai2thor_intrinsics, ai2thor_map_from_camera

    dmap = OnlineDepthMap(resolution=0.20, half_extent_m=8.0)
    intr = ai2thor_intrinsics(320, 240, 79.0)
    depth = np.full((240, 320), 2.5, dtype=np.float32)
    depth[60:180, 100:220] = 5.5
    mat = ai2thor_map_from_camera({"x": 0.0, "y": 0.85, "z": 0.0}, 0.0, 0.0)
    dmap.integrate_depth(depth, intr, mat, (0.0, 0.0), max_range=4.5)
    dmap.update_semantic_value((0.2, 0.8, 0.4), intr, mat, depth, (0.0, 0.0), max_range=5.0)
    dmap.mark_blocked(1.4, -0.4)
    path = [(0.0, 0.0), (1.0, 0.4), (2.2, 0.2)]

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_bgr = dmap.render_map_bgr((0.0, 0.0), 0.2, path=path, goal_xy=(2.2, 0.2), size=160)
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_bgr = dmap.render_map_bgr((0.0, 0.0), 0.2, path=path, goal_xy=(2.2, 0.2), size=160)

    assert rs_bgr.shape == py_bgr.shape == (160, 160, 3)
    assert rs_bgr.dtype == np.uint8
    # Semantic cells, occupied cells, goal cyan marker, and robot green dot must match closely.
    mean_diff = float(np.mean(np.abs(rs_bgr.astype(np.int16) - py_bgr.astype(np.int16))))
    assert mean_diff < 8.0
    assert int(np.all(rs_bgr == (32, 34, 150), axis=2).sum()) >= 1


# Verify render_native_navigation_video clears headless physics-only mode when building visual scene.
def test_video_render_disables_physics_only(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    from sim.scripts.mujoco import native_dds_sensors, native_navigation_video

    log_path = tmp_path / "motion.jsonl"
    log_path.write_text(
        json.dumps({"t": 0.0, "driving": True, "qpos": [0.0, 0.0, 0.48], "x": 0.0, "y": 0.0, "z": 0.48}) + "\n",
        encoding="utf-8",
    )
    seen_flags: list[str | None] = []

    class _AbortAfterCapture(RuntimeError):
        pass

    def _fake_build_engine(**kwargs):
        del kwargs
        seen_flags.append(os.environ.get("LINGTU_MUJOCO_HEADLESS_PHYSICS_ONLY"))
        raise _AbortAfterCapture("captured")

    monkeypatch.setattr(native_dds_sensors, "build_engine", _fake_build_engine)
    monkeypatch.setenv("LINGTU_MUJOCO_HEADLESS_PHYSICS_ONLY", "1")
    with pytest.raises(_AbortAfterCapture):
        native_navigation_video.render_native_navigation_video(
            world=tmp_path / "world.xml",
            policy_path=tmp_path / "policy.onnx",
            motion_log=log_path,
            output=tmp_path / "out.mp4",
            goal=[2.0, 0.0, 0.5],
        )
    assert seen_flags == ["0"]
    assert os.environ.get("LINGTU_MUJOCO_HEADLESS_PHYSICS_ONLY") == "1"


# Close-up changing_view re-observation prioritizes wider standoffs before base distance.
def test_changing_view_steps_back_when_close():
    import time

    from decision.modules.semantic_planner import SemanticPlannerModule
    from decision.semantic_navigation.observation import ObservationRequest
    from decision.semantic_navigation.verification import TargetVerification

    mod = SemanticPlannerModule(
        map_query=SimpleNamespace(),
        allow_live_mapless=True,
        visual_search=True,
        approach_distance=0.72,
        scene_graph_max_age_s=0.0,
    )
    now = time.time()
    target = ObjectTarget("tv-1", "television", (3.0, 0.0, 1.03))
    robot = PoseStamped(Pose(Vector3(2.28, 0.0, 0.87), Quaternion.from_yaw(0.0)), frame_id="map", ts=now)
    mod._current_instruction = "find the television"
    mod._current_robot_pose = robot
    mod._visual_grounded_targets["tv-1"] = target
    state = TargetVerification(
        "task-1",
        mod._symbolic_llm_instruction_epoch,
        "find the television",
        target,
        now,
        now + 60.0,
    )
    state.state = "repositioning"
    state.viewpoints = [(3.0, 0.72, 0.87)]
    mod._verification = state
    req = ObservationRequest(mod._symbolic_llm_instruction_epoch, "find the television", target, robot, "task-1")
    mod._pending_observation = req
    mod._finish_target_verification = lambda *_a, **_kw: None

    seen_dists: list[float] = []

    def _preview(px: float, py: float, _pz: float):
        seen_dists.append(round(math.hypot(px - 3.0, py - 0.0), 3))
        return {"feasible": False, "start_valid": True, "frame_id": "map", "path": []}

    mod._select_observation_goal(req, _preview)
    assert seen_dists and seen_dists[0] >= 1.05
    close_idx = min(i for i, d in enumerate(seen_dists) if d < 0.85)
    wide_idx = max(i for i, d in enumerate(seen_dists) if d >= 1.05)
    assert wide_idx < close_idx

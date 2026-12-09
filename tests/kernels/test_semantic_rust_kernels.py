"""Parity and benchmark suite for semantic navigation & simulation Rust kernels."""

from __future__ import annotations

import math
import os
import subprocess
import sys
import time

import numpy as np
import pytest
from sim.evaluation.ai2thor.bridge import (
    OnlineDepthMap,
    ai2thor_intrinsics,
    ai2thor_map_from_camera,
)
from sim.scripts.mujoco.rgbd_depth_noise import apply_depth_degradation

from decision.semantic_navigation import _rust_kernels as rk
from kernels.perception.vision_core import loader as vc_loader
from memory.modules.vector import VectorMemoryModule

pytestmark = pytest.mark.skipif(
    vc_loader._load_cached_module() is None,
    reason="lingtu_vision_core extension not built",
)


def _median_ms(fn, warmup: int = 2, iters: int = 10) -> float:
    for _ in range(warmup):
        fn()
    samples: list[float] = []
    for _ in range(iters):
        t0 = time.perf_counter()
        fn()
        samples.append((time.perf_counter() - t0) * 1000.0)
    samples.sort()
    return samples[len(samples) // 2]


def test_backend_binding():
    """Verify new Rust kernels register cleanly and LINGTU_VISION_CORE_DISABLE=1 falls back."""
    mod = vc_loader._load_cached_module()
    assert mod is not None
    expected = (
        "apply_depth_degradation",
        "online_grid_integrate",
        "online_grid_update_semantic",
        "online_grid_extract_frontiers",
        "online_grid_plan_path",
        "project_patch_world_points",
        "project_visual_point_coords",
        "project_bbox_target_coords",
        "render_topdown_minimap",
        "render_semantic_topdown_map",
        "match_landmark_2d",
        "cluster_room_nodes",
        "nearest_visited_node",
        "visited_node_metrics",
        "cosine_top_k",
        "vector_query_top_k",
    )
    for name in expected:
        assert hasattr(mod, name), f"missing kernel export: {name}"

    env = os.environ.copy()
    env["LINGTU_VISION_CORE_DISABLE"] = "1"
    proc = subprocess.run(
        [
            sys.executable,
            "-c",
            (
                "from kernels.perception.vision_core import vision_core_backend; "
                "assert vision_core_backend() == 'python'"
            ),
        ],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, proc.stderr


def test_depth_noise_parity(monkeypatch: pytest.MonkeyPatch):
    """Compare Rust vs Python depth degradation statistics, quantization, and projection."""
    h, w = 480, 640
    clean = np.full((h, w), 5.2, dtype=np.float32)
    rgb = np.full((h, w, 3), 180, dtype=np.uint8)
    clean[80:320, 260:380] = 2.40
    clean[320:430, 265:305] = 2.40
    clean[320:430, 335:375] = 2.40
    rgb[80:430, 260:380] = 35

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_none, rs_st_none = apply_depth_degradation(clean, rgb, "none", seed=7)
    rs_d435, rs_st_d435 = apply_depth_degradation(clean, rgb, "d435i", seed=7)
    rs_d435_2, _ = apply_depth_degradation(clean, rgb, "d435i", seed=7)
    _rs_harsh, rs_st_harsh = apply_depth_degradation(clean, rgb, "harsh", seed=7)

    # Seed determinism
    np.testing.assert_array_equal(rs_d435, rs_d435_2)

    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_none, py_st_none = apply_depth_degradation(clean, rgb, "none", seed=7)
    _py_d435, py_st_d435 = apply_depth_degradation(clean, rgb, "d435i", seed=7)
    _py_harsh, py_st_harsh = apply_depth_degradation(clean, rgb, "harsh", seed=7)

    np.testing.assert_allclose(rs_none, py_none)
    assert rs_st_none == py_st_none
    assert abs(rs_st_d435["hole_fraction"] - py_st_d435["hole_fraction"]) < 0.04
    assert abs(rs_st_d435["edge_fraction"] - py_st_d435["edge_fraction"]) < 0.015
    assert abs(rs_st_harsh["hole_fraction"] - py_st_harsh["hole_fraction"]) < 0.05
    assert rs_st_harsh["hole_fraction"] > rs_st_d435["hole_fraction"]
    assert float(np.mean(rs_d435[78:83, 258:382] == 0.0)) > 0.25

    # 1mm uint16 quantization parity
    valid_rs = rs_d435[rs_d435 > 0.0]
    np.testing.assert_allclose(valid_rs * 1000.0, np.round(valid_rs * 1000.0), atol=1e-3)

    mod = vc_loader._load_cached_module()
    assert mod is not None
    bbox = [245.0, 75.0, 395.0, 435.0]
    sample = mod.person_depth_sample(rs_d435, bbox, depth_scale=1.0, min_depth=0.3, max_depth=8.0)
    assert sample is not None
    assert abs(sample[2] - 2.40) < 0.12

    with pytest.raises(ValueError):
        apply_depth_degradation(clean, rgb, "bad_profile", seed=0)


def test_online_grid_parity(monkeypatch: pytest.MonkeyPatch):
    """Compare OnlineDepthMap integration, ray clearing, frontiers, and A* across backends."""
    w, h = 640, 480
    intr = ai2thor_intrinsics(w, h, 79.0)
    depth_wall = np.full((h, w), 1.8, dtype=np.float32)
    depth_open = np.full((h, w), 1.8, dtype=np.float32)
    depth_open[100:380, 220:420] = 6.5

    def _run_episode(disable_rust: bool):
        if disable_rust:
            monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
        else:
            monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
        dmap = OnlineDepthMap(resolution=0.20, half_extent_m=12.0)
        for rot_y in (0.0, 180.0):
            mat = ai2thor_map_from_camera({"x": 0.0, "y": 0.87, "z": 0.0}, rot_y, 0.0)
            dmap.integrate_depth(depth_wall, intr, mat, (0.0, 0.0), max_range=5.5)
        mat_l = ai2thor_map_from_camera({"x": 0.0, "y": 0.87, "z": 0.0}, 270.0, 0.0)
        dmap.integrate_depth(depth_open, intr, mat_l, (0.0, 0.0), max_range=5.5)
        dmap.update_semantic_value((0.92, 0.92, 0.92), intr, mat_l, depth_open, (0.0, 0.0), max_range=5.5)
        mat_r = ai2thor_map_from_camera({"x": 0.0, "y": 0.87, "z": 0.0}, 90.0, 0.0)
        dmap.integrate_depth(depth_open, intr, mat_r, (0.0, 0.0), max_range=5.5)
        dmap.update_semantic_value((0.08, 0.08, 0.08), intr, mat_r, depth_open, (0.0, 0.0), max_range=5.5)
        dmap.mark_blocked(0.6, 0.0)
        cands = dmap.extract_frontiers((0.0, 0.0), 0.0, 0.87)
        path = dmap.plan_path((0.0, 0.0), (cands[0]["x"], cands[0]["y"]), allow_unknown=True)
        blocked_path = dmap.plan_path((0.0, 0.0), (0.6, 0.0), allow_unknown=True)
        return dmap, cands, path, blocked_path

    rs_map, rs_cands, rs_path, rs_blk = _run_episode(False)
    py_map, py_cands, py_path, py_blk = _run_episode(True)

    assert rs_blk is None and py_blk is None
    assert len(rs_cands) >= 2 and len(py_cands) >= 2
    assert rs_cands[0]["y"] > 1.0 and py_cands[0]["y"] > 1.0
    assert abs(rs_cands[0]["x"] - py_cands[0]["x"]) <= 0.4
    assert abs(rs_cands[0]["y"] - py_cands[0]["y"]) <= 0.4
    assert abs(rs_cands[0]["semantic_value"] - py_cands[0]["semantic_value"]) < 0.02
    assert rs_path is not None and py_path is not None
    assert abs(len(rs_path) - len(py_path)) <= 2
    np.testing.assert_array_equal(rs_map.grid == 2, py_map.grid == 2)
    np.testing.assert_allclose(rs_map.value_sum, py_map.value_sum, atol=1e-4)
    np.testing.assert_allclose(rs_map.weight_sum, py_map.weight_sum, atol=1e-4)


def test_depth_grounding_parity(monkeypatch: pytest.MonkeyPatch):
    """Compare depth patch projection, visual point IQR grounding, and bbox grounding."""
    h, w = 480, 640
    intr = ai2thor_intrinsics(w, h, 79.0)
    mat = ai2thor_map_from_camera({"x": -1.2, "y": 0.87, "z": 0.5}, 45.0, 10.0)
    fg_bg = np.full((h, w), 9.0, dtype=np.float32)
    fg_bg[236:245, 316:325] = 2.4
    scattered = np.full((h, w), 8.5, dtype=np.float32)
    ramp = np.linspace(2.0, 8.5, 17, dtype=np.float32)
    scattered[232:249, 312:329] = np.broadcast_to(ramp, (17, 17))

    mat_flat = ai2thor_map_from_camera({"x": 0.0, "y": 0.5, "z": 0.0}, 0.0, 0.0)
    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_patch = rk.project_patch_world_points(320, 240, 12, fg_bg, intr.fx, intr.fy, intr.cx, intr.cy, mat, 0.35, 20.0)
    rs_pt = rk.project_visual_point(500.0, 500.0, fg_bg, intr.fx, intr.fy, intr.cx, intr.cy, mat, max_depth_iqr_m=0.6)
    rs_bleed = rk.project_visual_point(500.0, 500.0, scattered, intr.fx, intr.fy, intr.cx, intr.cy, mat_flat, max_depth_iqr_m=0.6)
    rs_bleed_tilt = rk.project_visual_point(500.0, 500.0, scattered, intr.fx, intr.fy, intr.cx, intr.cy, mat, max_depth_iqr_m=0.6)
    rs_bbox = rk.project_bbox_target(300, 220, 340, 260, fg_bg, intr.fx, intr.fy, intr.cx, intr.cy, mat)

    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_patch = rk.project_patch_world_points(320, 240, 12, fg_bg, intr.fx, intr.fy, intr.cx, intr.cy, mat, 0.35, 20.0)
    py_pt = rk.project_visual_point(500.0, 500.0, fg_bg, intr.fx, intr.fy, intr.cx, intr.cy, mat, max_depth_iqr_m=0.6)
    py_bleed = rk.project_visual_point(500.0, 500.0, scattered, intr.fx, intr.fy, intr.cx, intr.cy, mat_flat, max_depth_iqr_m=0.6)
    py_bleed_tilt = rk.project_visual_point(500.0, 500.0, scattered, intr.fx, intr.fy, intr.cx, intr.cy, mat, max_depth_iqr_m=0.6)
    py_bbox = rk.project_bbox_target(300, 220, 340, 260, fg_bg, intr.fx, intr.fy, intr.cx, intr.cy, mat)

    np.testing.assert_allclose(rs_patch, py_patch, atol=1e-9)
    assert rs_bleed is None and py_bleed is None
    assert rs_bleed_tilt is not None and py_bleed_tilt is not None
    np.testing.assert_allclose(rs_bleed_tilt[0], py_bleed_tilt[0], atol=1e-9)
    assert rs_pt is not None and py_pt is not None
    np.testing.assert_allclose(rs_pt[0], py_pt[0], atol=1e-9)
    assert rs_pt[1] == py_pt[1]
    assert rs_bbox is not None and py_bbox is not None
    np.testing.assert_allclose(rs_bbox[0], py_bbox[0], atol=1e-9)
    assert rs_bbox[1] == py_bbox[1]


def test_topdown_render_parity(monkeypatch: pytest.MonkeyPatch):
    """Compare Rust vs Python topdown minimap and semantic topdown BGR rasterization."""
    cand_xy = np.array([[4.0, 1.0], [-2.0, -3.0]], dtype=np.float64)
    cand_labels = ["A", "B"]
    views = np.array([[0.0, 0.0, 0.0, 8.0, 1.1], [1.0, 0.2, 0.1, 7.0, 1.1]], dtype=np.float64)
    vis = np.array([[1.0, 0.5]], dtype=np.float64)
    rej = np.array([[2.0, -1.0]], dtype=np.float64)
    dem = np.array([[-1.0, 1.5]], dtype=np.float64)

    snaps = np.array([[0.0, 0.0, 0.0], [1.5, 0.5, 0.2]], dtype=np.float64)
    clusters = np.array([[3.0, 1.0]], dtype=np.float64)
    lm_xy = np.array([[3.0, 1.0], [1.0, 0.0]], dtype=np.float64)
    lm_door = np.array([0, 1], dtype=np.uint8)
    lm_bgr = np.array([[80, 175, 255], [255, 220, 40]], dtype=np.uint8)
    v_xy = np.array([[0.0, 0.0]], dtype=np.float64)
    v_ids = np.array([0], dtype=np.int64)

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_mini = rk.render_topdown_minimap(0.0, 0.0, 0.0, cand_xy, cand_labels, views, vis, rej, dem, size=320, range_m=18.0)
    rs_sem = rk.render_semantic_topdown(
        0.0, 0.0, 0.2, 0.0, 0.0, 10.0, 512,
        snaps, ["S01", "S02"], clusters, ["LIVING_ROOM"],
        lm_xy, lm_door, lm_bgr, ["sofa(3.0,1.0)", "doorway(1.0,0.0)"], v_xy, v_ids,
    )

    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_mini = rk.render_topdown_minimap(0.0, 0.0, 0.0, cand_xy, cand_labels, views, vis, rej, dem, size=320, range_m=18.0)
    py_sem = rk.render_semantic_topdown(
        0.0, 0.0, 0.2, 0.0, 0.0, 10.0, 512,
        snaps, ["S01", "S02"], clusters, ["LIVING_ROOM"],
        lm_xy, lm_door, lm_bgr, ["sofa(3.0,1.0)", "doorway(1.0,0.0)"], v_xy, v_ids,
    )

    assert rs_mini.shape == py_mini.shape == (320, 320, 3) and rs_mini.dtype == np.uint8
    assert rs_sem.shape == py_sem.shape == (512, 512, 3) and rs_sem.dtype == np.uint8
    assert int((rs_mini != 24).sum()) > 1000
    assert int((rs_sem != 24).sum()) > 3000

    # Occupancy grid + frontier + rejected pin compositing parity.
    occ = np.ones((40, 40), dtype=np.uint8)
    occ[20, 28:32] = 2
    front_xy = np.array([[1.8, -0.5], [-1.0, 2.0]], dtype=np.float64)
    rej_xy = np.array([[-1.5, -1.5]], dtype=np.float64)
    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_occ = rk.render_semantic_topdown(
        0.0, 0.0, 0.0, 0.0, 0.0, 6.0, 256,
        snaps, ["S01", "S02"], clusters, ["LIVING_ROOM"],
        lm_xy, lm_door, lm_bgr, ["sofa(3.0,1.0)", "doorway(1.0,0.0)"], v_xy, v_ids,
        occ_grid=occ, occ_origin_x=-4.0, occ_origin_y=-4.0, occ_res_m=0.20,
        frontier_xy=front_xy, rejected_xy=rej_xy,
    )
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_occ = rk.render_semantic_topdown(
        0.0, 0.0, 0.0, 0.0, 0.0, 6.0, 256,
        snaps, ["S01", "S02"], clusters, ["LIVING_ROOM"],
        lm_xy, lm_door, lm_bgr, ["sofa(3.0,1.0)", "doorway(1.0,0.0)"], v_xy, v_ids,
        occ_grid=occ, occ_origin_x=-4.0, occ_origin_y=-4.0, occ_res_m=0.20,
        frontier_xy=front_xy, rejected_xy=rej_xy,
    )
    assert rs_occ.shape == py_occ.shape == (256, 256, 3)
    rs_walls = int(np.all(rs_occ == (195, 205, 215), axis=2).sum())
    py_walls = int(np.all(py_occ == (195, 205, 215), axis=2).sum())
    assert rs_walls > 20 and abs(rs_walls - py_walls) <= 10
    # Signed int8 ROS OccupancyGrid (-1=unknown, 0=free, 100=occupied) parity.
    occ_i8 = np.zeros((40, 40), dtype=np.int8)
    occ_i8[20, 28:32] = 100
    occ_i8[:5, :] = -1
    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_i8 = rk.render_semantic_topdown(
        0.0, 0.0, 0.0, 0.0, 0.0, 6.0, 256,
        snaps, ["S01", "S02"], clusters, ["LIVING_ROOM"],
        lm_xy, lm_door, lm_bgr, ["sofa(3.0,1.0)", "doorway(1.0,0.0)"], v_xy, v_ids,
        occ_grid=occ_i8, occ_origin_x=-4.0, occ_origin_y=-4.0, occ_res_m=0.20,
    )
    assert int(np.all(rs_i8 == (195, 205, 215), axis=2).sum()) > 20


def test_semantic_mem_parity(monkeypatch: pytest.MonkeyPatch):
    """Compare landmark matching, room clustering/voting, and visited node metrics."""
    rng = np.random.default_rng(19)
    n = 64
    xy = rng.uniform(-10.0, 10.0, size=(n, 2))
    match = rng.integers(0, 2, size=n, dtype=np.uint8)
    confs = rng.uniform(0.4, 0.95, size=n)
    hits = rng.integers(1, 5, size=n, dtype=np.int64)
    doors = (rng.random(n) < 0.15).astype(np.uint8)
    weights = rng.uniform(0.0, 2.4, size=(n, 5))

    n_vis = 24
    v_xyz = rng.uniform(-8.0, 8.0, size=(n_vis, 3))
    v_xyz[:, 2] = 0.8
    v_xyz[0, 2] = 3.5
    p_idx = np.sort(rng.integers(0, 180, size=n_vis, dtype=np.int64))
    traj = np.cumsum(rng.normal(0.0, 0.25, size=(200, 2)), axis=0)

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_lm = rk.match_landmark_2d(xy, match, 1.5, -2.0, 2.5)
    rs_cl = rk.cluster_room_nodes(xy, confs, hits, doors, weights, 5, 0.0, 0.0, 3.5)
    rs_nv = rk.nearest_visited_node(v_xyz, 0.5, -0.5, 0.85, 0.6)
    rs_vm = rk.visited_node_metrics(v_xyz, p_idx, traj, 1.0, -1.0, 0.3)

    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_lm = rk.match_landmark_2d(xy, match, 1.5, -2.0, 2.5)
    py_cl = rk.cluster_room_nodes(xy, confs, hits, doors, weights, 5, 0.0, 0.0, 3.5)
    py_nv = rk.nearest_visited_node(v_xyz, 0.5, -0.5, 0.85, 0.6)
    py_vm = rk.visited_node_metrics(v_xyz, p_idx, traj, 1.0, -1.0, 0.3)

    assert rs_lm == py_lm
    assert len(rs_cl) == len(py_cl)
    for r_g, p_g in zip(rs_cl, py_cl):
        assert r_g[0] == p_g[0]
        assert math.isclose(r_g[1], p_g[1], abs_tol=1e-10)
        assert math.isclose(r_g[2], p_g[2], abs_tol=1e-10)
        assert r_g[3] == p_g[3]
        assert r_g[4] == p_g[4]
    assert rs_nv is not None and py_nv is not None
    assert rs_nv[0] == py_nv[0]
    assert math.isclose(rs_nv[1], py_nv[1], abs_tol=1e-10)
    for a, b in zip(rs_vm, py_vm):
        np.testing.assert_allclose(a, b, atol=1e-10)


def test_vector_search_parity(monkeypatch: pytest.MonkeyPatch):
    """Compare cosine_top_k and VectorMemoryModule._numpy_query across backends."""
    rng = np.random.default_rng(101)
    vecs = rng.normal(size=(300, 512)).astype(np.float32)
    vecs /= np.linalg.norm(vecs, axis=1, keepdims=True)
    pos = rng.uniform(-10.0, 10.0, size=(300, 2))
    q = vecs[17].copy()

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_top = rk.cosine_top_k(vecs, q, k=5, min_score=0.1, positions_xy=pos, center_xy=(0.0, 0.0), max_radius=6.0)
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_top = rk.cosine_top_k(vecs, q, k=5, min_score=0.1, positions_xy=pos, center_xy=(0.0, 0.0), max_radius=6.0)
    assert [i for i, _ in rs_top] == [i for i, _ in py_top]
    np.testing.assert_allclose([s for _, s in rs_top], [s for _, s in py_top], atol=1e-5)

    vm = VectorMemoryModule(max_np_entries=1000)
    vm._use_chromadb = False
    vm._encoder_type = "clip"
    vm._embedding_dim = 512
    for i in range(300):
        vm._np_embeddings.append(vecs[i])
        enc = "clip" if i % 7 != 0 else "lexical_hash"
        vm._np_metadata.append({"x": float(i), "y": 0.0, "z": 0.0, "encoder_type": enc, "embedding_dim": 512, "labels": "obj"})

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_hits = vm._numpy_query(q, 5)
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_hits = vm._numpy_query(q, 5)
    assert [h["x"] for h in rs_hits] == [h["x"] for h in py_hits]
    np.testing.assert_allclose([h["score"] for h in rs_hits], [h["score"] for h in py_hits], atol=1e-5)


def test_kernel_benchmarks(monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]):
    """Benchmark Python vs Rust median latency across all accelerated kernels."""
    rng = np.random.default_rng(7)
    depth_640 = rng.uniform(0.5, 5.5, size=(480, 640)).astype(np.float32)
    depth_640[100:250, 200:350] = 2.0
    rgb_640 = rng.integers(0, 255, size=(480, 640, 3), dtype=np.uint8)
    intr = ai2thor_intrinsics(640, 480, 79.0)
    mat0 = ai2thor_map_from_camera({"x": 0.0, "y": 0.87, "z": 0.0}, 0.0, 0.0)

    def _run_depth_noise():
        apply_depth_degradation(depth_640, rgb_640, "d435i", seed=3)

    dmap_py = OnlineDepthMap(resolution=0.20, half_extent_m=20.0)
    dmap_rs = OnlineDepthMap(resolution=0.20, half_extent_m=20.0)
    depth_sim = np.full((480, 640), 2.2, dtype=np.float32)
    depth_sim[120:360, 200:440] = 5.0
    for step in range(25):
        x = (step % 5) * 0.4
        y = (step // 5) * 0.4
        m = ai2thor_map_from_camera({"x": -y, "y": 0.87, "z": x}, (step * 30) % 360, 0.0)
        dmap_py.integrate_depth(depth_sim, intr, m, (x, y), max_range=4.5)
        dmap_rs.integrate_depth(depth_sim, intr, m, (x, y), max_range=4.5)

    cand_xy = np.array([[2.0 + i, -1.0 + 0.5 * i] for i in range(6)], dtype=np.float64)
    cand_labels = [chr(65 + i) for i in range(6)]
    views = np.array([[0.1 * i, 0.05 * i, 0.1 * i, 6.0, 1.1] for i in range(48)], dtype=np.float64)
    vis = np.array([[1.0, 1.0]] * 10, dtype=np.float64)
    rej = np.array([[2.0, -1.0]] * 5, dtype=np.float64)
    dem = np.array([[0.5, 0.5]] * 5, dtype=np.float64)

    vm = VectorMemoryModule(max_np_entries=5000)
    vm._use_chromadb = False
    vm._encoder_type = "clip"
    vm._embedding_dim = 512
    vecs = rng.normal(size=(2000, 512)).astype(np.float32)
    vecs /= np.linalg.norm(vecs, axis=1, keepdims=True)
    for i in range(2000):
        vm._np_embeddings.append(vecs[i])
        vm._np_metadata.append({"x": float(i), "y": 0.0, "z": 0.0, "encoder_type": "clip", "embedding_dim": 512, "labels": "chair"})
    q = vecs[0].copy()

    lm_xy = rng.uniform(-8.0, 8.0, size=(96, 2))
    lm_confs = rng.uniform(0.4, 0.9, size=96)
    lm_hits = rng.integers(1, 5, size=96, dtype=np.int64)
    lm_doors = (rng.random(96) < 0.1).astype(np.uint8)
    lm_weights = rng.uniform(0.0, 2.0, size=(96, 8))

    snaps = np.array([[0.1 * i, 0.05 * i, 0.1 * i] for i in range(40)], dtype=np.float64)
    snap_tags = [f"S{i:02d}" for i in range(40)]
    clusters = np.array([[float(i), float(i)] for i in range(6)], dtype=np.float64)
    cluster_tags = ["LIVING_ROOM", "KITCHEN", "BEDROOM", "BATHROOM", "OFFICE", "DINING"]
    lm_bgr = np.full((32, 3), 180, dtype=np.uint8)
    lm_tags = [f"obj{i}" for i in range(32)]
    v_xyz = rng.uniform(-5.0, 5.0, size=(32, 3))
    p_idx = np.sort(rng.integers(0, 480, size=32, dtype=np.int64))
    traj = np.cumsum(rng.normal(0.0, 0.25, size=(500, 2)), axis=0)

    rows = []
    benchmarks = [
        ("depth_noise_640x480", _run_depth_noise, 1, 5),
        ("online_integrate", lambda: dmap_rs.integrate_depth(depth_sim, intr, mat0, (0.5, 0.5), 4.5), 2, 10),
        ("online_semantic", lambda: dmap_rs.update_semantic_value((0.8, 0.5, 0.2), intr, mat0, depth_sim, (0.5, 0.5), 5.5), 2, 10),
        ("online_frontiers", lambda: dmap_rs.extract_frontiers((0.5, 0.5), 0.0, 0.87), 2, 10),
        ("online_astar", lambda: dmap_rs.plan_path((0.5, 0.5), (3.5, 3.5), allow_unknown=True), 2, 10),
        ("project_visual_point", lambda: rk.project_visual_point(500.0, 500.0, depth_640, intr.fx, intr.fy, intr.cx, intr.cy, mat0), 3, 20),
        ("render_minimap", lambda: rk.render_topdown_minimap(0.0, 0.0, 0.2, cand_xy, cand_labels, views, vis, rej, dem, size=320), 2, 15),
        ("render_sem_topdown", lambda: rk.render_semantic_topdown(0.0, 0.0, 0.2, 0.0, 0.0, 12.0, 512, snaps, snap_tags, clusters, cluster_tags, lm_xy[:32], lm_doors[:32], lm_bgr, lm_tags, v_xyz[:, :2], np.arange(32, dtype=np.int64)), 2, 15),
        ("render_sem_occ", lambda: rk.render_semantic_topdown(0.0, 0.0, 0.2, 0.0, 0.0, 12.0, 512, snaps, snap_tags, clusters, cluster_tags, lm_xy[:32], lm_doors[:32], lm_bgr, lm_tags, v_xyz[:, :2], np.arange(32, dtype=np.int64), occ_grid=dmap_rs.grid, occ_origin_x=dmap_rs.origin, occ_origin_y=dmap_rs.origin, occ_res_m=dmap_rs.res, frontier_xy=cand_xy, rejected_xy=rej), 2, 15),
        ("room_clusters_96", lambda: rk.cluster_room_nodes(lm_xy, lm_confs, lm_hits, lm_doors, lm_weights, 8, 0.0, 0.0, 3.5), 2, 15),
        ("visited_metrics_500", lambda: rk.visited_node_metrics(v_xyz, p_idx, traj, 0.0, 0.0, 0.2), 2, 15),
        ("vector_query_2000", lambda: vm._numpy_query(q, 5), 2, 10),
    ]

    for name, fn, warm, it in benchmarks:
        monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
        py_ms = _median_ms(fn, warmup=warm, iters=it)
        monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
        rs_ms = _median_ms(fn, warmup=warm, iters=it)
        speedup = py_ms / max(rs_ms, 1e-6)
        rows.append((name, py_ms, rs_ms, speedup))

    with capsys.disabled():
        print("\n=== Semantic & Simulation Rust Kernel Benchmarks (median ms) ===")
        for name, py_ms, rs_ms, speedup in rows:
            print(f"{name:22s}: {py_ms:8.3f} ms -> {rs_ms:7.3f} ms ({speedup:6.1f}x)")

    # Verify major bottlenecks achieve substantial speedups.
    by_name = {name: sp for name, _, _, sp in rows}
    assert by_name["depth_noise_640x480"] > 5.0
    assert by_name["online_astar"] > 5.0
    assert by_name["online_frontiers"] > 4.0
    assert by_name["vector_query_2000"] > 4.0

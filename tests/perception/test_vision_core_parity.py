"""Parity and backend-binding suite for `lingtu_vision_core` (all 22 PyO3 functions)."""

from __future__ import annotations

import inspect
import os
import subprocess
import sys

import numpy as np
import pytest

from decision.frontiers import scorer
from decision.goals import resolver
from kernels.perception.vision_core import loader as vc_loader
from memory.knowledge.belief import propagation
from perception.detection import bpu_detector, yolo_trt
from perception.reconstruction import color_projector, semantic_labeler, splat_io, structural_mesh
from perception.tracking import instance_tracker, native_byte_tracker, projection, scene_graph_builder
from runtime.msgs.sensor import CameraIntrinsics

pytestmark = pytest.mark.skipif(
    vc_loader._load_cached_module() is None,
    reason="lingtu_vision_core extension not built",
)

_BOUND_FUNCTIONS = (
    ("mask_to_pointcloud", projection, "mask_to_pointcloud", "_py_mask_to_pointcloud"),
    ("person_depth_sample", projection, "person_depth_sample", "_py_person_depth_sample"),
    ("project_rgbd_frame", color_projector, "_project_rgbd_frame", "_py_project_rgbd_frame"),
    ("unpack_colored_cloud", color_projector, "_unpack_colored_cloud", "_py_unpack_colored_cloud"),
    (
        "build_structural_glb",
        structural_mesh,
        "_build_structural_glb_kernel",
        "_py_build_structural_glb",
    ),
    (
        "build_structural_glb_from_pcd",
        structural_mesh,
        "_build_structural_glb_from_pcd_kernel",
        "_py_build_structural_glb_from_pcd",
    ),
    ("ply_to_splat", splat_io, "_ply_to_splat_kernel", "_py_ply_to_splat"),
    ("label_cloud_nearest", semantic_labeler, "_label_cloud_nearest", "_py_label_cloud_nearest"),
    ("associate_boxes", native_byte_tracker, "_associate_boxes", "_py_associate_boxes"),
    ("nms_by_class", bpu_detector, "_nms_by_class", "_py_nms_by_class"),
    ("nms_by_class", yolo_trt, "_nms_by_class", "_py_nms_by_class"),
    ("decode_yoloe_detections", bpu_detector, "_decode_yoloe_detections", "_py_decode_yoloe_detections"),
    ("decode_dfl_heads", bpu_detector, "_decode_dfl_heads", "_py_decode_dfl_heads"),
    ("decode_proto_masks", bpu_detector, "_decode_proto_masks", "_py_decode_proto_masks"),
    ("extract_frontier_clusters", scorer, "_extract_frontier_clusters", "_py_extract_frontier_clusters"),
    ("tsp_sort_order", scorer, "_tsp_sort_order", "_py_tsp_sort_order"),
    ("score_frontiers_numeric", scorer, "_score_frontiers_numeric", "_py_score_frontiers_numeric"),
    ("select_next_target_index", resolver, "_select_next_target_index", "_py_select_next_target_index"),
    ("propagate_beliefs_step", propagation, "_propagate_beliefs_step", "_py_propagate_beliefs_step"),
    ("geometric_similarity", instance_tracker, "_geometric_similarity_kernel", "_py_geometric_similarity"),
    ("match_detections_3d", instance_tracker, "_match_detections_3d", "_py_match_detections_3d"),
    ("dbscan_regions_3d", scene_graph_builder, "_dbscan_regions_3d", "_py_dbscan_regions_3d"),
    (
        "compute_spatial_relations_3d",
        scene_graph_builder,
        "_compute_spatial_relations_3d",
        "_py_compute_spatial_relations_3d",
    ),
)


def _rust_module():
    mod = vc_loader._load_cached_module()
    assert mod is not None, "lingtu_vision_core extension must be built and discoverable"
    return mod


def test_backend_binding_matches_env():
    disabled = vc_loader.is_vision_core_disabled()
    assert vc_loader.vision_core_backend() == ("python" if disabled else "rust")

    mod = _rust_module()
    assert isinstance(mod.vision_core_version(), str)
    assert mod.vision_core_version()

    for rust_name, py_mod, attr, py_ref_attr in _BOUND_FUNCTIONS:
        bound_fn = getattr(py_mod, attr)
        py_ref = getattr(py_mod, py_ref_attr)
        rust_fn = getattr(mod, rust_name)
        assert inspect.isbuiltin(rust_fn) is True
        assert inspect.isbuiltin(py_ref) is False
        if disabled:
            assert bound_fn is py_ref
            assert inspect.isbuiltin(bound_fn) is False
        else:
            assert inspect.isbuiltin(bound_fn) is True


def test_disable_env_subprocess_falls_back_to_python():
    env = os.environ.copy()
    env["LINGTU_VISION_CORE_DISABLE"] = "1"
    code = (
        "import inspect; "
        "from kernels.perception.vision_core import vision_core_backend; "
        "from perception.tracking import projection, native_byte_tracker, instance_tracker, scene_graph_builder; "
        "from perception.reconstruction import color_projector; "
        "from perception.detection import bpu_detector, yolo_trt; "
        "from decision.frontiers import scorer; "
        "from decision.goals import resolver; "
        "from memory.knowledge.belief import propagation; "
        "assert vision_core_backend() == 'python'; "
        "fns = [projection.mask_to_pointcloud, projection.person_depth_sample, "
        "color_projector._project_rgbd_frame, color_projector._unpack_colored_cloud, "
        "native_byte_tracker._associate_boxes, bpu_detector._nms_by_class, "
        "yolo_trt._nms_by_class, bpu_detector._decode_yoloe_detections, "
        "bpu_detector._decode_dfl_heads, bpu_detector._decode_proto_masks, "
        "scorer._extract_frontier_clusters, scorer._tsp_sort_order, "
        "scorer._score_frontiers_numeric, resolver._select_next_target_index, "
        "propagation._propagate_beliefs_step, instance_tracker._geometric_similarity_kernel, "
        "instance_tracker._match_detections_3d, scene_graph_builder._dbscan_regions_3d, "
        "scene_graph_builder._compute_spatial_relations_3d]; "
        "assert all(not inspect.isbuiltin(fn) for fn in fns)"
    )
    proc = subprocess.run(
        [sys.executable, "-c", code],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, proc.stderr


def test_parity_mask_to_pointcloud():
    rust_fn = _rust_module().mask_to_pointcloud
    py_fn = projection._py_mask_to_pointcloud
    intr = CameraIntrinsics(fx=520.0, fy=518.0, cx=320.0, cy=240.0, width=640, height=480)
    tf = np.array(
        [
            [0.0, -0.2, 0.98, 1.25],
            [-1.0, 0.0, 0.0, -0.4],
            [0.0, -0.98, -0.2, 0.85],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )

    rng = np.random.default_rng(7)
    depth_u16 = rng.integers(800, 4200, size=(480, 640), dtype=np.uint16)
    mask = np.zeros((480, 640), dtype=bool)
    mask[180:260, 260:340] = True

    # Seeded dense mask (> 4 * max_points) exercises pre-cap + voxel downsample parity.
    np.random.seed(1234)
    ref = py_fn(mask, depth_u16, intr, tf, depth_scale=0.001, max_points=256, voxel_size=0.02)
    np.random.seed(1234)
    got = rust_fn(mask, depth_u16, intr, tf, depth_scale=0.001, max_points=256, voxel_size=0.02)
    assert ref is not None and got is not None
    assert got.shape == ref.shape and got.dtype == ref.dtype
    np.testing.assert_allclose(got, ref, rtol=1e-12, atol=1e-12)

    # Float32 depth with NaN/Inf and out-of-range values.
    depth_f32 = rng.uniform(0.1, 7.0, size=(120, 160)).astype(np.float32)
    depth_f32[20:25, 20:25] = np.nan
    depth_f32[25:30, 20:25] = np.inf
    small_mask = np.zeros((120, 160), dtype=bool)
    small_mask[15:45, 15:45] = True
    np.random.seed(99)
    ref_f = py_fn(small_mask, depth_f32, intr, tf, depth_scale=1.0, voxel_size=0.0)
    np.random.seed(99)
    got_f = rust_fn(small_mask, depth_f32, intr, tf, depth_scale=1.0, voxel_size=0.0)
    assert ref_f is not None and got_f is not None
    np.testing.assert_allclose(got_f, ref_f, rtol=1e-12, atol=1e-12)

    # Edge cases: None, shape mismatch, sparse mask, invalid focal length.
    assert rust_fn(None, depth_u16, intr, tf) is None
    assert rust_fn(small_mask, depth_u16, intr, tf) is None
    tiny_mask = np.zeros((120, 160), dtype=bool)
    tiny_mask[0, :5] = True
    assert rust_fn(tiny_mask, depth_f32, intr, tf, depth_scale=1.0) is None

    bad_intr = CameraIntrinsics(fx=0.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480)
    with pytest.raises(ValueError, match="focal lengths"):
        rust_fn(mask, depth_u16, bad_intr, tf)


def test_parity_person_depth_sample():
    rust_fn = _rust_module().person_depth_sample
    py_fn = projection._py_person_depth_sample

    # Scene 1: person torso + shoulders at 2.1m in front of 4.6m wall + isolated near noise.
    depth = np.full((480, 640), 4600, dtype=np.uint16)
    depth[80:360, 240:380] = 2100
    depth[165:168, 305:308] = 500  # 9 isolated near-noise pixels (<12)
    bbox = np.array([220.0, 60.0, 400.0, 420.0], dtype=np.float64)

    assert rust_fn(depth, bbox) == pytest.approx(py_fn(depth, bbox), abs=1e-12)

    # Scene 2: occluded torso (furniture at 1.0m) with visible shoulder layer at 2.4m.
    occ = np.full((480, 640), 2400, dtype=np.uint16)
    occ[150:320, 260:360] = 1000
    assert rust_fn(occ, bbox) == pytest.approx(py_fn(occ, bbox), abs=1e-12)

    # Scene 3: explicit instance mask with mixed foreground/background depths.
    mask = np.zeros((480, 640), dtype=bool)
    mask[100:300, 260:350] = True
    assert rust_fn(depth, bbox, mask=mask) == pytest.approx(py_fn(depth, bbox, mask=mask), abs=1e-12)

    # Scene 4: cropped head (no valid shoulder depth -> falls back to nearest torso layer).
    cropped = depth.copy()
    cropped[:140, :] = 0
    assert rust_fn(cropped, bbox) == pytest.approx(py_fn(cropped, bbox), abs=1e-12)

    # Edge cases: None, bad ndim, non-finite bbox, empty box, mismatched mask shape.
    assert rust_fn(None, bbox) is None
    assert rust_fn(np.zeros((10, 10, 3), dtype=np.uint16), bbox) is None
    assert rust_fn(depth, np.array([np.nan, 0.0, 100.0, 100.0])) is None
    assert rust_fn(depth, np.array([100.0, 100.0, 50.0, 50.0])) is None
    assert rust_fn(depth, bbox, mask=np.ones((10, 10), dtype=bool)) is None


def test_parity_project_rgbd_frame():
    rust_fn = _rust_module().project_rgbd_frame
    py_fn = color_projector._py_project_rgbd_frame

    rng = np.random.default_rng(19)
    color_bgr = rng.integers(0, 256, size=(480, 640, 3), dtype=np.uint8)
    depth_u16 = rng.integers(400, 5500, size=(480, 640), dtype=np.uint16)
    depth_u16[::16, ::16] = 0  # invalid depth
    c2w = np.array(
        [
            [0.866, -0.5, 0.0, 2.0],
            [0.5, 0.866, 0.0, -1.5],
            [0.0, 0.0, 1.0, 0.5],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    exclude = np.array([[100.0, 80.0, 220.0, 260.0], [np.nan, 0.0, 10.0, 10.0]], dtype=np.float64)

    ref_k, ref_c, ref_n = py_fn(color_bgr, depth_u16, 600.0, 600.0, 320.0, 240.0, c2w, 0.05, exclude, 0.001)
    got_k, got_c, got_n = rust_fn(color_bgr, depth_u16, 600.0, 600.0, 320.0, 240.0, c2w, 0.05, exclude, 0.001)
    assert got_n == ref_n and got_n > 0
    np.testing.assert_array_equal(got_k, ref_k)
    np.testing.assert_array_equal(got_c, ref_c)

    # Float32 depth + large voxel_size to stress last-pixel-wins collisions.
    depth_f32 = (depth_u16.astype(np.float32) * 0.001)
    depth_f32[0:12, 0:12] = np.nan
    rk2, rc2, rn2 = py_fn(color_bgr, depth_f32, 600.0, 600.0, 320.0, 240.0, c2w, 0.5, None, 1.0)
    gk2, gc2, gn2 = rust_fn(color_bgr, depth_f32, 600.0, 600.0, 320.0, 240.0, c2w, 0.5, None, 1.0)
    assert gn2 == rn2
    np.testing.assert_array_equal(gk2, rk2)
    np.testing.assert_array_equal(gc2, rc2)

    # Edge cases: None, bad voxel_size, bad transform.
    ek, ec, en = rust_fn(None, depth_u16, 600.0, 600.0, 320.0, 240.0, c2w, 0.05)
    assert (len(ek), ec.shape, en) == (0, (0, 3), 0)
    ek2, ec2, en2 = rust_fn(color_bgr, depth_u16, 600.0, 600.0, 320.0, 240.0, c2w, 0.0)
    assert (len(ek2), ec2.shape, en2) == (0, (0, 3), 0)


def test_parity_unpack_colored_cloud():
    rust_fn = _rust_module().unpack_colored_cloud
    py_fn = color_projector._py_unpack_colored_cloud

    bias = 1 << 20
    rng = np.random.default_rng(23)
    ix = rng.integers(-5000, 5000, size=2048, dtype=np.int64)
    iy = rng.integers(-5000, 5000, size=2048, dtype=np.int64)
    iz = rng.integers(-200, 500, size=2048, dtype=np.int64)
    keys = ((ix + bias) << 42) | ((iy + bias) << 21) | (iz + bias)
    colors = rng.integers(0, 256, size=(2048, 3), dtype=np.uint8)

    ref = py_fn(keys, colors, 0.05)
    got = rust_fn(keys, colors, 0.05)
    assert got.dtype == np.float32 and got.shape == ref.shape
    np.testing.assert_array_equal(got, ref)

    # Edge cases: mismatched lengths, extra color channel, empty, invalid voxel_size.
    ref_trim = py_fn(keys[:10], np.hstack([colors[:15], np.zeros((15, 1), dtype=np.uint8)]), 0.1)
    got_trim = rust_fn(keys[:10], np.hstack([colors[:15], np.zeros((15, 1), dtype=np.uint8)]), 0.1)
    np.testing.assert_array_equal(got_trim, ref_trim)

    empty = rust_fn(np.empty((0,), dtype=np.int64), np.empty((0, 3), dtype=np.uint8), 0.05)
    assert empty.shape == (0, 6) and empty.dtype == np.float32
    assert rust_fn(keys, colors, -1.0).shape == (0, 6)


def test_parity_associate_boxes():
    rust_fn = _rust_module().associate_boxes
    py_fn = native_byte_tracker._py_associate_boxes

    rng = np.random.default_rng(31)
    for _ in range(25):
        nt = int(rng.integers(1, 20))
        nd = int(rng.integers(1, 22))
        tx1 = rng.uniform(0, 500, size=nt)
        ty1 = rng.uniform(0, 400, size=nt)
        t_boxes = np.stack([tx1, ty1, tx1 + rng.uniform(20, 120, size=nt), ty1 + rng.uniform(20, 140, size=nt)], axis=1).astype(np.float32)
        t_cls = rng.integers(0, 4, size=nt, dtype=np.int32)

        # Mix jittered copies of tracks with new random boxes.
        keep_n = min(nt, nd) // 2
        d_boxes = np.zeros((nd, 4), dtype=np.float32)
        d_cls = rng.integers(0, 4, size=nd, dtype=np.int32)
        if keep_n > 0:
            d_boxes[:keep_n] = t_boxes[:keep_n] + rng.normal(0.0, 8.0, size=(keep_n, 4)).astype(np.float32)
            d_cls[:keep_n] = t_cls[:keep_n]
        dx1 = rng.uniform(0, 500, size=nd - keep_n)
        dy1 = rng.uniform(0, 400, size=nd - keep_n)
        d_boxes[keep_n:] = np.stack(
            [dx1, dy1, dx1 + rng.uniform(20, 120, size=nd - keep_n), dy1 + rng.uniform(20, 140, size=nd - keep_n)],
            axis=1,
        ).astype(np.float32)

        ref = py_fn(t_boxes, t_cls, d_boxes, d_cls, 0.8)
        got = rust_fn(t_boxes, t_cls, d_boxes, d_cls, 0.8)
        assert got == ref

    # Edge cases: empty, non-finite max_cost, non-finite boxes.
    empty_b = np.empty((0, 4), dtype=np.float32)
    empty_c = np.empty((0,), dtype=np.int32)
    assert rust_fn(empty_b, empty_c, d_boxes, d_cls, 0.8) == ([], [], list(range(len(d_boxes))))
    with pytest.raises(ValueError, match="max_cost"):
        rust_fn(t_boxes, t_cls, d_boxes, d_cls, float("inf"))
    bad_boxes = t_boxes.copy()
    bad_boxes[0, 0] = np.nan
    with pytest.raises(ValueError, match="finite"):
        rust_fn(bad_boxes, t_cls, d_boxes, d_cls, 0.8)


def test_parity_nms_by_class():
    rust_fn = _rust_module().nms_by_class
    py_fn = bpu_detector._py_nms_by_class

    rng = np.random.default_rng(41)
    x1 = rng.uniform(0, 500, size=250)
    y1 = rng.uniform(0, 350, size=250)
    boxes = np.stack([x1, y1, x1 + rng.uniform(20, 160, size=250), y1 + rng.uniform(20, 160, size=250)], axis=1).astype(np.float32)
    scores = rng.uniform(0.1, 0.99, size=250).astype(np.float32)
    # Inject exact score ties to verify deterministic tie-breaking.
    scores[10:15] = scores[10]
    classes = rng.integers(0, 6, size=250, dtype=np.int64)

    for thr in (0.0, 0.45, 0.7, 1.0):
        assert rust_fn(boxes, scores, classes, thr) == py_fn(boxes, scores, classes, thr)

    # Edge cases: empty, None, non-finite inputs.
    assert rust_fn(None, scores, classes, 0.45) == []
    assert rust_fn(np.empty((0, 4), dtype=np.float32), np.empty((0,), dtype=np.float32), np.empty((0,), dtype=np.int64), 0.45) == []
    bad_scores = scores.copy()
    bad_scores[3] = np.nan
    assert rust_fn(boxes, bad_scores, classes, 0.45) == []


def test_parity_decode_yoloe_detections():
    rust_fn = _rust_module().decode_yoloe_detections
    py_fn = bpu_detector._py_decode_yoloe_detections

    rng = np.random.default_rng(53)
    det_f32 = np.zeros((300, 38), dtype=np.float32)
    x1 = rng.uniform(-20, 580, size=300)
    y1 = rng.uniform(-20, 580, size=300)
    det_f32[:, 0] = x1
    det_f32[:, 1] = y1
    det_f32[:, 2] = x1 + rng.uniform(4, 180, size=300)
    det_f32[:, 3] = y1 + rng.uniform(4, 180, size=300)
    det_f32[:, 4] = rng.uniform(0.05, 0.98, size=300)
    det_f32[:, 5] = rng.integers(0, 12, size=300)
    det_f32[7, 0] = np.nan
    det_f32[8, 5] = 2e9  # exceeds 1e9 guard

    for det in (det_f32, det_f32.astype(np.float64)):
        for allowed in (set(), {0, 2, 5, 9}):
            for proto_dims in ((160, 160), (0, 0)):
                ref = py_fn(det, allowed, 1.0, 0, 80, 480, 640, 0.25, 12, 64, proto_dims[0], proto_dims[1])
                got = rust_fn(det, allowed, 1.0, 0, 80, 480, 640, 0.25, 12, 64, proto_dims[0], proto_dims[1])
                assert got == ref

    # Edge cases: invalid scale / None.
    assert rust_fn(None, set(), 1.0, 0, 0, 480, 640, 0.25, 12, 64, 160, 160) == ([], [], (0, 0, 0, 0))
    assert rust_fn(det_f32, set(), 0.0, 0, 0, 480, 640, 0.25, 12, 64, 160, 160) == ([], [], (0, 0, 0, 0))


def test_parity_extract_frontier_clusters():
    rust_fn = _rust_module().extract_frontier_clusters
    py_fn = scorer._py_extract_frontier_clusters

    grid = np.full((80, 100), -1, dtype=np.int8)
    grid[15:45, 10:40] = 0
    grid[20:30, 20:30] = 100
    grid[55:70, 60:88] = 0
    grid[60:64, 68:72] = -1  # internal unknown pocket

    for arr in (grid, grid.astype(np.int32), grid.astype(np.float32)):
        for radius in (1, 3):
            ref = py_fn(arr, radius, 5)
            got = rust_fn(arr, radius, 5)
            assert got == ref

    # Edge cases: tiny grid, wrong ndim, negative radius.
    assert rust_fn(np.zeros((2, 2), dtype=np.int8), 2, 1) == []
    assert rust_fn(np.zeros((10,), dtype=np.int8), 2, 1) == []
    assert rust_fn(grid, -1, 1) == py_fn(grid, -1, 1)


def test_parity_tsp_sort_order():
    rust_fn = _rust_module().tsp_sort_order
    py_fn = scorer._py_tsp_sort_order

    rng = np.random.default_rng(67)
    grid = np.full((100, 100), -1, dtype=np.int8)
    grid[20:80, 20:80] = 0
    grid[40:60, 50:75] = -1

    n = 12
    centers_rc = rng.uniform(5.0, 95.0, size=(n, 2))
    centers_rc[3, 0] = np.nan  # exercise non-finite center fallback
    centers_xy = rng.uniform(-10.0, 10.0, size=(n, 2))
    sizes = rng.integers(5, 80, size=n, dtype=np.int64)
    robot_xy = np.array([0.5, -0.25], dtype=np.float64)

    for g in (grid, grid.astype(np.int32), None):
        ref = py_fn(centers_rc, centers_xy, sizes, robot_xy, g, 20, 10)
        got = rust_fn(centers_rc, centers_xy, sizes, robot_xy, g, 20, 10)
        assert got == ref

    # Edge cases: over limit, n < 2, negative ig radius.
    assert rust_fn(centers_rc, centers_xy, sizes, robot_xy, grid, 5, 10) == list(range(n))
    assert rust_fn(centers_rc[:1], centers_xy[:1], sizes[:1], robot_xy, grid, 20, 10) == [0]
    assert rust_fn(centers_rc, centers_xy, sizes, robot_xy, grid, 20, -1) == py_fn(
        centers_rc, centers_xy, sizes, robot_xy, grid, 20, -1
    )


def test_parity_score_frontiers_numeric():
    rust_fn = _rust_module().score_frontiers_numeric
    py_fn = scorer._py_score_frontiers_numeric

    rng = np.random.default_rng(71)
    f_xy = rng.uniform(-10.0, 10.0, size=(24, 2))
    f_dists = np.linalg.norm(f_xy - np.array([1.0, -0.5]), axis=1)
    robot_xy = np.array([1.0, -0.5], dtype=np.float64)
    visited = rng.uniform(-10.0, 10.0, size=(30, 2))
    obj_xy = rng.uniform(-10.0, 10.0, size=(80, 2))
    obj_kw = rng.integers(0, 2, size=80, dtype=np.uint8)
    obj_cooc = rng.choice([0.0, 0.25], size=80)
    obj_rel = rng.integers(0, 5, size=80, dtype=np.int64)
    failed = rng.uniform(-10.0, 10.0, size=(6, 2))
    sticky_xy = rng.uniform(-10.0, 10.0, size=(8, 2))
    sticky_ages = rng.uniform(0.0, 90.0, size=8)

    args = (
        f_xy,
        f_dists,
        robot_xy,
        visited,
        obj_xy,
        obj_kw,
        obj_cooc,
        obj_rel,
        failed,
        sticky_xy,
        sticky_ages,
    )
    ref = py_fn(*args)
    got = rust_fn(*args)
    for idx in range(7):
        np.testing.assert_allclose(got[idx], ref[idx], rtol=1e-12, atol=1e-12)
    assert got[7] == ref[7]

    # Empty optional inputs.
    ref_empty = py_fn(f_xy, f_dists, robot_xy)
    got_empty = rust_fn(f_xy, f_dists, robot_xy)
    for idx in range(7):
        np.testing.assert_allclose(got_empty[idx], ref_empty[idx], rtol=1e-12, atol=1e-12)
    assert got_empty[7] == ref_empty[7]


def test_parity_select_next_target_index():
    rust_fn = _rust_module().select_next_target_index
    py_fn = resolver._py_select_next_target_index

    rng = np.random.default_rng(73)
    positions = rng.uniform(-8.0, 8.0, size=(60, 3))
    object_ids = np.arange(60, dtype=np.int64)
    object_ids[5] = object_ids[4]  # duplicate id edge case
    posteriors = rng.uniform(0.01, 1.0, size=60)
    posteriors /= posteriors.sum()
    robot_xy = np.array([0.5, -1.25], dtype=np.float64)

    for r_xy in (robot_xy, None):
        assert rust_fn(positions, object_ids, posteriors, r_xy, 0.5, 0.2, 3.0, 0.3) == py_fn(
            positions, object_ids, posteriors, r_xy, 0.5, 0.2, 3.0, 0.3
        )
    assert rust_fn(np.empty((0, 3)), np.empty((0,), dtype=np.int64), np.empty((0,))) is None


def test_parity_propagate_beliefs_step():
    rust_fn = _rust_module().propagate_beliefs_step
    py_fn = propagation._py_propagate_beliefs_step

    rng = np.random.default_rng(79)
    n_obj = 65  # > 30 exercises 2D spatial hash lateral path
    n_regions = 6
    n_rt = 12
    n_lbl = 15

    positions_2d = rng.uniform(0.0, 12.0, size=(n_obj, 2))
    label_ids = rng.integers(0, n_lbl, size=n_obj, dtype=np.int64)
    det_counts = rng.integers(1, 6, size=n_obj, dtype=np.int64)
    alpha = rng.uniform(1.0, 5.0, size=n_obj)
    beta = rng.uniform(0.5, 2.0, size=n_obj)
    kg_alpha = rng.uniform(0.0, 1.0, size=n_obj)
    cred = rng.uniform(0.2, 0.95, size=n_obj)

    offsets = [0]
    indices = []
    for r in range(n_regions):
        chunk = list(range(r * 10, min((r + 1) * 10, n_obj)))
        indices.extend(chunk)
        offsets.append(len(indices))
    expected_mat = rng.integers(0, 2, size=(n_rt, n_lbl), dtype=np.uint8)

    args = (
        positions_2d,
        label_ids,
        det_counts,
        alpha,
        beta,
        kg_alpha,
        cred,
        np.array(offsets, dtype=np.int64),
        np.array(indices, dtype=np.int64),
        expected_mat,
        22,
    )
    ref = py_fn(*args)
    got = rust_fn(*args)

    for idx in (0, 1, 2, 5, 6, 9):
        np.testing.assert_allclose(got[idx], ref[idx], rtol=1e-12, atol=1e-12)
    assert got[3] == ref[3]
    assert got[4] == ref[4]
    assert got[7] == ref[7]
    assert got[8] == ref[8]
    assert len(got[10]) == len(ref[10])
    for gm, rm in zip(got[10], ref[10], strict=True):
        assert gm[:2] == rm[:2]
        np.testing.assert_allclose(gm[2:], rm[2:], rtol=1e-12, atol=1e-12)


def test_parity_geometric_similarity():
    rust_fn = _rust_module().geometric_similarity
    py_fn = instance_tracker._py_geometric_similarity

    rng = np.random.default_rng(83)
    for nb in (16, 150):  # both direct scan (<=32) and 3D spatial hash (>32)
        cloud_b = rng.uniform(-2.0, 2.0, size=(nb, 3))
        cloud_a = np.vstack(
            [
                cloud_b[: min(10, nb)] + rng.normal(0.0, 0.04, size=(min(10, nb), 3)),
                rng.uniform(5.0, 8.0, size=(20, 3)),
            ]
        )
        for tau in (0.0, 0.05, 0.15, 0.5):
            assert rust_fn(cloud_a, cloud_b, tau) == pytest.approx(py_fn(cloud_a, cloud_b, tau), abs=1e-12)
    assert rust_fn(None, np.zeros((4, 3)), 0.1) == 0.0
    assert rust_fn(np.empty((0, 3)), np.zeros((4, 3)), 0.1) == 0.0


def test_parity_match_detections_3d():
    rust_fn = _rust_module().match_detections_3d
    py_fn = instance_tracker._py_match_detections_3d

    rng = np.random.default_rng(89)
    for n_det, n_cand in ((12, 18), (20, 11), (15, 15)):
        cand_pos = rng.uniform(-5.0, 5.0, size=(n_cand, 3))
        cand_feat = rng.normal(0.0, 1.0, size=(n_cand, 64))
        k = min(n_det, n_cand) // 2
        det_pos = rng.uniform(-5.0, 5.0, size=(n_det, 3))
        det_feat = rng.normal(0.0, 1.0, size=(n_det, 64))
        det_pos[:k] = cand_pos[:k] + rng.normal(0.0, 0.1, size=(k, 3))
        det_feat[:k] = cand_feat[:k] + rng.normal(0.0, 0.05, size=(k, 64))
        det_feat[n_det - 1] = 0.0  # zero-norm feature edge case

        ref = py_fn(det_pos, det_feat, cand_pos, cand_feat, 1.2)
        got = rust_fn(det_pos, det_feat, cand_pos, cand_feat, 1.2)
        assert got == ref

    # Without features (None)
    assert rust_fn(det_pos, None, cand_pos, None, 1.2) == py_fn(det_pos, None, cand_pos, None, 1.2)


def test_parity_dbscan_regions_3d():
    rust_fn = _rust_module().dbscan_regions_3d
    py_fn = scene_graph_builder._py_dbscan_regions_3d

    rng = np.random.default_rng(97)
    for dim in (2, 3):
        for n in (20, 120):  # exercises both direct and spatial-hash paths
            centers = rng.uniform(0.0, 20.0, size=(4, dim))
            pts = np.vstack([c + rng.normal(0.0, 0.7, size=(n // 4, dim)) for c in centers])
            for min_samples in (1, 3):
                assert rust_fn(pts, 1.8, min_samples) == py_fn(pts, 1.8, min_samples)
    assert rust_fn(np.empty((0, 3)), 1.5, 1) == []


def test_parity_compute_spatial_relations_3d():
    rust_fn = _rust_module().compute_spatial_relations_3d
    py_fn = scene_graph_builder._py_compute_spatial_relations_3d

    rng = np.random.default_rng(101)
    n = 140
    ids = np.arange(100, 100 + n, dtype=np.int64)
    pos = np.column_stack(
        [rng.uniform(0.0, 20.0, size=n), rng.uniform(0.0, 20.0, size=n), rng.uniform(0.0, 2.5, size=n)]
    )
    ext = rng.uniform(0.1, 0.4, size=(n, 3))

    for strategy in ("bruteforce", "hash", "auto"):
        ref = py_fn(ids, pos, ext, 1.5, 0.3, 2.5, 100, strategy)
        got = rust_fn(ids, pos, ext, 1.5, 0.3, 2.5, 100, strategy)
        assert got == ref

    with pytest.raises(ValueError, match="unknown strategy"):
        rust_fn(ids, pos, ext, 1.5, 0.3, 2.5, 100, "invalid")


def test_parity_decode_dfl_heads():
    rust_fn = _rust_module().decode_dfl_heads
    py_fn = bpu_detector._py_decode_dfl_heads

    rng = np.random.default_rng(103)
    heads = []
    for stride, gs in ((8, 20), (16, 10), (32, 5)):
        cls = rng.normal(-3.5, 1.8, size=(gs, gs, 12)).astype(np.float32)
        cls[0, 0, 2] = np.float32(30.0)
        cls[0, 0, 5] = np.float32(40.0)  # tiebreak at saturated sigmoid == 1.0
        bbox = rng.normal(0.0, 1.0, size=(gs, gs, 64)).astype(np.float32)
        bscale = rng.uniform(0.8, 1.2, size=(64,)).astype(np.float32)
        mc = rng.normal(0.0, 1.0, size=(gs, gs, 32)).astype(np.float32)
        heads.append((stride, cls, bbox, bscale, mc))

    for thr in (0.0, 0.25, 0.9999999, 1.0, float("nan")):
        rb, rs, rc, rm = py_fn(heads, 1.0, 0, 80, 480, 640, thr)
        gb, gs_arr, gc, gm = rust_fn(heads, 1.0, 0, 80, 480, 640, thr)
        # Rust f32::exp is IEEE 0-ULP; NumPy 1.26 AVX2 expf has up to 2-ULP error (~1e-4 px at stride 32).
        np.testing.assert_allclose(gb, rb, rtol=1e-4, atol=1e-4)
        np.testing.assert_allclose(gs_arr, rs, rtol=1e-5, atol=1e-5)
        np.testing.assert_array_equal(gc, rc)
        if rm is None:
            assert gm is None
        else:
            np.testing.assert_allclose(gm, rm, rtol=1e-6, atol=1e-6)


def test_parity_decode_proto_masks():
    rust_fn = _rust_module().decode_proto_masks
    py_fn = bpu_detector._py_decode_proto_masks

    rng = np.random.default_rng(107)
    proto_hwc = rng.standard_normal((160, 160, 32)).astype(np.float32)
    proto_chw = np.ascontiguousarray(np.transpose(proto_hwc, (2, 0, 1)))
    boxes = np.array(
        [
            [20.0, 20.0, 120.0, 110.0],
            [200.0, 80.0, 360.0, 260.0],
            [700.0, 50.0, 740.0, 100.0],  # out-of-frame -> None
        ],
        dtype=np.float64,
    )
    coeffs = rng.standard_normal((len(boxes), 32)).astype(np.float32)

    for proto, is_chw in ((proto_hwc, False), (proto_chw, True)):
        ref = py_fn(proto, coeffs, boxes, 1.0, 0, 80, is_chw)
        got = rust_fn(proto, coeffs, boxes, 1.0, 0, 80, is_chw)
        assert len(got) == len(ref)
        for g, r in zip(got, ref, strict=True):
            if r is None:
                assert g is None
            else:
                assert g is not None and g.shape == r.shape and g.dtype == np.float32
                np.testing.assert_allclose(g, r, rtol=1e-5, atol=1e-5)


def test_parity_structural_glb_and_from_pcd(tmp_path):
    import json
    import struct

    mod = _rust_module()
    rng = np.random.default_rng(109)
    fx, fy = np.meshgrid(np.linspace(0.0, 5.0, 40), np.linspace(0.0, 4.0, 30))
    floor = np.column_stack([fx.ravel(), fy.ravel(), rng.normal(0.0, 0.01, fx.size)])
    wx, wz = np.meshgrid(np.linspace(0.0, 5.0, 45), np.linspace(0.15, 2.0, 14))
    wall = np.column_stack([wx.ravel(), np.zeros(wx.size), wz.ravel()])
    pts = np.concatenate([floor, wall], axis=0).astype(np.float32)
    rgb = rng.uniform(0.0, 1.0, size=pts.shape).astype(np.float32)

    def _read_glb_bin(path):
        raw = path.read_bytes()
        json_len = struct.unpack_from("<I", raw, 12)[0]
        gltf = json.loads(raw[20 : 20 + json_len].decode("utf-8"))
        bin_off = 20 + json_len
        bin_len = struct.unpack_from("<I", raw, bin_off)[0]
        return gltf, raw[bin_off + 8 : bin_off + 8 + bin_len]

    for tag, opt_rgb in (("xyz", None), ("rgb", rgb)):
        py_glb = tmp_path / f"py_{tag}.glb"
        rs_glb = tmp_path / f"rs_{tag}.glb"
        ref = structural_mesh._py_build_structural_glb(
            pts, opt_rgb, str(py_glb), 0.16, 0.50, 0.14, 2.60, 0.25, 0.65, 3, 0.04, True
        )
        got = mod.build_structural_glb(
            pts, opt_rgb, str(rs_glb), 0.16, 0.50, 0.14, 2.60, 0.25, 0.65, 3, 0.04, True
        )
        assert got[:6] == ref[:6]
        assert abs(got[6] - ref[6]) < 1e-6
        np.testing.assert_allclose(got[7], ref[7], rtol=1e-6, atol=1e-6)
        np.testing.assert_allclose(got[8], ref[8], rtol=1e-6, atol=1e-6)
        g_py, b_py = _read_glb_bin(py_glb)
        g_rs, b_rs = _read_glb_bin(rs_glb)
        assert g_rs["accessors"][0]["count"] == g_py["accessors"][0]["count"]
        assert b_rs == b_py

    # Direct PCD -> GLB parity (binary XYZ fast path).
    pcd_path = tmp_path / "room.pcd"
    hdr = (
        f"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(pts)}\nHEIGHT 1\nPOINTS {len(pts)}\nDATA binary\n"
    ).encode("ascii")
    pcd_path.write_bytes(hdr + np.ascontiguousarray(pts, dtype="<f4").tobytes())

    py_pcd_glb = tmp_path / "py_pcd.glb"
    rs_pcd_glb = tmp_path / "rs_pcd.glb"
    ref_p = structural_mesh._py_build_structural_glb_from_pcd(
        str(pcd_path), str(py_pcd_glb), 0.16, 0.50, 0.14, 2.60, 0.25, 0.65, 3, 0.04, True
    )
    got_p = mod.build_structural_glb_from_pcd(
        str(pcd_path), str(rs_pcd_glb), 0.16, 0.50, 0.14, 2.60, 0.25, 0.65, 3, 0.04, True
    )
    assert got_p[:6] == ref_p[:6]
    assert abs(got_p[6] - ref_p[6]) < 1e-6
    assert _read_glb_bin(rs_pcd_glb)[1] == _read_glb_bin(py_pcd_glb)[1]


def test_parity_ply_to_splat_and_label_cloud_nearest(tmp_path):
    mod = _rust_module()
    rng = np.random.default_rng(113)

    # 1) ply_to_splat parity (with Sim(3) transform, Y-up conversion, opacity filter, top-K cap).
    n = 150
    pos = rng.uniform(-3.0, 3.0, size=(n, 3)).astype(np.float32)
    scales = rng.uniform(0.02, 0.25, size=(n, 3)).astype(np.float32)
    rgb = rng.uniform(0.0, 1.0, size=(n, 3)).astype(np.float32)
    op = rng.uniform(-5.0, 4.0, size=(n,)).astype(np.float32)
    rot = rng.normal(0.0, 1.0, size=(n, 4)).astype(np.float32)
    ply_path = splat_io.write_3dgs_ply_for_test(tmp_path / "gs.ply", pos, scales, rgb, op, rot)

    ang = 0.42
    sim3 = np.eye(4, dtype=np.float64)
    sim3[:3, :3] = 1.35 * np.array(
        [[np.cos(ang), -np.sin(ang), 0.0], [np.sin(ang), np.cos(ang), 0.0], [0.0, 0.0, 1.0]]
    )
    sim3[:3, 3] = [0.5, -1.2, 0.3]

    py_out = tmp_path / "py.splat"
    rs_out = tmp_path / "rs.splat"
    ref_s = splat_io._py_ply_to_splat(str(ply_path), str(py_out), sim3, True, 0.08, 60)
    got_s = mod.ply_to_splat(str(ply_path), str(rs_out), sim3, True, 0.08, 60)
    assert got_s[:4] == ref_s[:4]
    np.testing.assert_allclose(got_s[4], ref_s[4], rtol=1e-6, atol=1e-6)
    np.testing.assert_allclose(got_s[5], ref_s[5], rtol=1e-6, atol=1e-6)
    # Rust f64::exp is IEEE 0-ULP while NumPy 1.26 AVX2 exp can differ by 1 ULP in float32 scales.
    u_py = splat_io.read_splat_file(py_out)
    u_rs = splat_io.read_splat_file(rs_out)
    np.testing.assert_allclose(u_rs["positions"], u_py["positions"], rtol=1e-6, atol=1e-6)
    np.testing.assert_allclose(u_rs["scales"], u_py["scales"], rtol=1e-6, atol=1e-6)
    np.testing.assert_allclose(u_rs["rgba"], u_py["rgba"], atol=1.0 / 255.0 + 1e-6)
    np.testing.assert_allclose(u_rs["rotations"], u_py["rotations"], atol=1.0 / 128.0 + 1e-4)

    # 2) label_cloud_nearest parity across (N, 3) and (N, 6) point clouds.
    pts6 = np.hstack([rng.uniform(-4.0, 4.0, size=(400, 3)), np.zeros((400, 3))]).astype(np.float32)
    centers = rng.uniform(-3.0, 3.0, size=(16, 3)).astype(np.float64)
    radii = rng.uniform(0.5, 2.0, size=(16,)).astype(np.float64)
    for arr in (pts6, pts6[:, :3]):
        ref_ids = semantic_labeler._py_label_cloud_nearest(arr, centers, radii)
        got_ids = mod.label_cloud_nearest(arr, centers, radii)
        np.testing.assert_array_equal(got_ids, ref_ids)

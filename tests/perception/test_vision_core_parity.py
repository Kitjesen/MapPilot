"""Parity and backend-binding suite for `lingtu_vision_core` (including frame geometry)."""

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
from perception.detection import bpu_detector, laplacian_filter, yolo_trt
from perception.reconstruction import splat_io, structural_mesh
from perception.tracking import instance_tracker, native_byte_tracker, projection, scene_graph_builder
from runtime.msgs.sensor import CameraIntrinsics

pytestmark = pytest.mark.skipif(
    vc_loader._load_cached_module() is None,
    reason="lingtu_vision_core extension not built",
)

_BOUND_FUNCTIONS = (
    ("pinhole_ray", projection, "_pinhole_ray", "_py_pinhole_ray"),
    ("bbox_depth_stats", projection, "_bbox_depth_stats", "_py_bbox_depth_stats"),
    ("voxel_first_indices", projection, "_voxel_first_indices", "_py_voxel_first_indices"),
    ("match_box_3d", instance_tracker, "_match_box_3d", "_py_match_box_3d"),
    ("mask_to_pointcloud", projection, "mask_to_pointcloud", "_py_mask_to_pointcloud"),
    ("person_depth_sample", projection, "person_depth_sample", "_py_person_depth_sample"),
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
    ("associate_boxes", native_byte_tracker, "_associate_boxes", "_py_associate_boxes"),
    ("byte_tracker_step", native_byte_tracker, "_byte_tracker_step", "_py_byte_tracker_step"),
    ("nms_by_class", bpu_detector, "_nms_by_class", "_py_nms_by_class"),
    ("nms_by_class", yolo_trt, "_nms_by_class", "_py_nms_by_class"),
    ("decode_yoloe_detections", bpu_detector, "_decode_yoloe_detections", "_py_decode_yoloe_detections"),
    ("decode_dfl_heads", bpu_detector, "_decode_dfl_heads", "_py_decode_dfl_heads"),
    ("decode_proto_masks", bpu_detector, "_decode_proto_masks", "_py_decode_proto_masks"),
    ("laplacian_variance", laplacian_filter, "_laplacian_variance", "_py_laplacian_variance"),
    ("letterbox_resize", bpu_detector, "_letterbox_resize", "_py_letterbox_resize"),
    ("letterbox_nv12", bpu_detector, "_letterbox_nv12", "_py_letterbox_nv12"),
    ("letterbox_bgr_to_nv12", bpu_detector, "_letterbox_bgr_to_nv12", "_py_letterbox_bgr_to_nv12"),
    (
        "letterbox_bgr_to_nchw_f32",
        yolo_trt,
        "_letterbox_bgr_to_nchw_f32",
        "_py_letterbox_bgr_to_nchw_f32",
    ),
    ("extract_frontier_clusters", scorer, "_extract_frontier_clusters", "_py_extract_frontier_clusters"),
    ("tsp_sort_order", scorer, "_tsp_sort_order", "_py_tsp_sort_order"),
    ("score_frontiers_numeric", scorer, "_score_frontiers_numeric", "_py_score_frontiers_numeric"),
    ("select_next_target_index", resolver, "_select_next_target_index", "_py_select_next_target_index"),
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
        "from perception.detection import bpu_detector, laplacian_filter, yolo_trt; "
        "from decision.frontiers import scorer; "
        "from decision.goals import resolver; "
        "assert vision_core_backend() == 'python'; "
        "fns = [projection.mask_to_pointcloud, projection.person_depth_sample, "
        "native_byte_tracker._associate_boxes, native_byte_tracker._byte_tracker_step, "
        "bpu_detector._nms_by_class, yolo_trt._nms_by_class, "
        "bpu_detector._decode_yoloe_detections, bpu_detector._decode_dfl_heads, "
        "bpu_detector._decode_proto_masks, laplacian_filter._laplacian_variance, "
        "bpu_detector._letterbox_resize, bpu_detector._letterbox_nv12, "
        "bpu_detector._letterbox_bgr_to_nv12, yolo_trt._letterbox_bgr_to_nchw_f32, "
        "scorer._extract_frontier_clusters, scorer._tsp_sort_order, "
        "scorer._score_frontiers_numeric, resolver._select_next_target_index, "
        "instance_tracker._geometric_similarity_kernel, "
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


def test_parity_ply_to_splat(tmp_path):
    mod = _rust_module()
    rng = np.random.default_rng(113)

    # ply_to_splat parity (with Sim(3) transform, Y-up conversion, opacity filter, top-K cap).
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


def test_orphaned_kernels_are_removed():
    mod = _rust_module()
    for removed in (
        "project_rgbd_frame",
        "unpack_colored_cloud",
        "label_cloud_nearest",
        "propagate_beliefs_step",
    ):
        assert not hasattr(mod, removed)


def test_parity_byte_tracker_step():
    rust_fn = _rust_module().byte_tracker_step
    py_fn = native_byte_tracker._py_byte_tracker_step

    rng = np.random.default_rng(131)
    # Run a 6-frame multi-object sequence (high, low, occlusion, camera pan, expiry).
    st_py = (
        np.empty((0, 4), dtype=np.float32),
        np.empty((0, 4), dtype=np.float32),
        np.empty((0, 4), dtype=np.float32),
        np.empty((0,), dtype=np.int64),
        np.empty((0,), dtype=np.float32),
        np.empty((0,), dtype=np.int32),
        np.empty((0,), dtype=np.int32),
        np.empty((0,), dtype=np.float64),
        np.empty((0,), dtype=np.int64),
        1,
    )
    st_rs = tuple(x.copy() if isinstance(x, np.ndarray) else x for x in st_py)

    frames = [
        (
            np.array([[10, 10, 50, 110], [200, 30, 260, 140]], dtype=np.float32),
            np.array([0.9, 0.85], dtype=np.float32),
            np.array([0, 1], dtype=np.int32),
            0.1,
            None,
        ),
        (
            np.array([[22, 10, 62, 110], [205, 30, 265, 140]], dtype=np.float32),
            np.array([0.2, 0.9], dtype=np.float32),
            np.array([0, 1], dtype=np.int32),
            0.1,
            np.array([[1.0, 0.0, 5.0], [0.0, 1.0, 0.0]], dtype=np.float32),
        ),
        (
            np.empty((0, 4), dtype=np.float32),
            np.empty((0,), dtype=np.float32),
            np.empty((0,), dtype=np.int32),
            0.2,
            None,
        ),
        (
            np.array([[40, 10, 80, 110], [400, 100, 450, 200]], dtype=np.float32),
            np.array([0.88, 0.92], dtype=np.float32),
            np.array([0, 0], dtype=np.int32),
            0.1,
            None,
        ),
        (
            rng.uniform(0, 400, size=(3, 4)).astype(np.float32) + np.array([0, 0, 50, 50], dtype=np.float32),
            np.array([0.15, 0.6, 0.95], dtype=np.float32),
            np.array([0, 1, 0], dtype=np.int32),
            1.5,
            None,
        ),
    ]

    for det_boxes, det_scores, det_classes, dt, cam_xf in frames:
        orig_idx = np.arange(len(det_scores), dtype=np.int32)
        out_py = py_fn(
            *st_py[:9], det_boxes, det_scores, det_classes, orig_idx,
            dt, cam_xf, st_py[9], 0.5, 0.1, 0.5, 0.8, 0.5, 1.0,
        )
        out_rs = rust_fn(
            *st_rs[:9], det_boxes, det_scores, det_classes, orig_idx,
            dt, cam_xf, st_rs[9], 0.5, 0.1, 0.5, 0.8, 0.5, 1.0,
        )
        np.testing.assert_allclose(out_rs[0], out_py[0], rtol=1e-5, atol=1e-5)
        for i in (1, 2, 3, 5):
            np.testing.assert_allclose(out_rs[i], out_py[i], rtol=1e-5, atol=1e-5)
        for i in (4, 6, 7, 9, 10):
            np.testing.assert_array_equal(out_rs[i], out_py[i])
        np.testing.assert_allclose(out_rs[8], out_py[8], rtol=1e-12, atol=1e-12)
        assert out_rs[11] == out_py[11]
        st_py = (*out_py[1:10], out_py[11])
        st_rs = (*out_rs[1:10], out_rs[11])


def test_parity_laplacian_variance():
    rust_fn = _rust_module().laplacian_variance
    py_fn = laplacian_filter._py_laplacian_variance

    rng = np.random.default_rng(137)
    gray = rng.integers(0, 256, size=(120, 160), dtype=np.uint8)
    bgr = rng.integers(0, 256, size=(120, 160, 3), dtype=np.uint8)
    grad = np.tile(np.arange(256, dtype=np.uint8), (80, 1))[:, :120]
    uniform = np.full((64, 64), 128, dtype=np.uint8)

    for img in (gray, bgr, grad, uniform, gray.astype(np.float32)):
        assert rust_fn(img) == pytest.approx(py_fn(img), rel=1e-10, abs=1e-10)


def test_parity_letterbox_and_nv12():
    mod = _rust_module()
    rng = np.random.default_rng(139)

    for shape in ((480, 640, 3), (720, 1280, 3), (640, 480, 3)):
        bgr = rng.integers(0, 256, size=shape, dtype=np.uint8)
        c_py, s_py, px_py, py_py = bpu_detector._py_letterbox_resize(bgr, 640, 114)
        c_rs, s_rs, px_rs, py_rs = mod.letterbox_resize(bgr, 640, 114)
        assert (s_rs, px_rs, py_rs) == (s_py, px_py, py_py)
        assert c_rs.shape == c_py.shape and c_rs.dtype == np.uint8
        tol = 0 if s_py == 1.0 else 1
        np.testing.assert_allclose(c_rs.astype(np.int16), c_py.astype(np.int16), atol=tol)

        y_py, uv_py, sy_py, pxy_py, pyy_py = bpu_detector._py_letterbox_bgr_to_nv12(bgr, 640, 114)
        y_rs, uv_rs, sy_rs, pxy_rs, pyy_rs = mod.letterbox_bgr_to_nv12(bgr, 640, 114)
        assert (sy_rs, pxy_rs, pyy_rs) == (sy_py, pxy_py, pyy_py)
        assert y_rs.shape == y_py.shape and uv_rs.shape == uv_py.shape
        np.testing.assert_allclose(y_rs.astype(np.int16), y_py.astype(np.int16), atol=2)
        np.testing.assert_allclose(uv_rs.astype(np.int16), uv_py.astype(np.int16), atol=2)

        t_py, st_py, lt_py, tp_py = yolo_trt._py_letterbox_bgr_to_nchw_f32(bgr, 640, 114)
        t_rs, st_rs, lt_rs, tp_rs = mod.letterbox_bgr_to_nchw_f32(bgr, 640, 114)
        assert (st_rs, lt_rs, tp_rs) == (st_py, lt_py, tp_py)
        assert t_rs.shape == t_py.shape and t_rs.dtype == np.float32
        np.testing.assert_allclose(t_rs, t_py, atol=1.0 / 255.0 + 1e-6)

    for h0, w0 in ((480, 640), (720, 1280)):
        nv12 = rng.integers(0, 256, size=(h0 * 3 // 2, w0), dtype=np.uint8)
        y_py, uv_py, s_py, px_py, py_py = bpu_detector._py_letterbox_nv12(nv12, h0, w0, 640, 114, 128)
        y_rs, uv_rs, s_rs, px_rs, py_rs = mod.letterbox_nv12(nv12, h0, w0, 640, 114, 128)
        assert (s_rs, px_rs, py_rs) == (s_py, px_py, py_py)
        tol = 0 if s_py == 1.0 else 1
        np.testing.assert_allclose(y_rs.astype(np.int16), y_py.astype(np.int16), atol=tol)
        np.testing.assert_allclose(uv_rs.astype(np.int16), uv_py.astype(np.int16), atol=tol)


def test_frame_projection():
    native = _rust_module()
    for fx in (520.0, 601.5):
        args = (318.5, 176.75, 2.1, fx, 607.0, 300.0, 240.0)
        np.testing.assert_allclose(native.pinhole_ray(*args), projection._py_pinhole_ray(*args))
    for fn in (native.pinhole_ray, projection._py_pinhole_ray):
        with pytest.raises(ValueError, match="focal"):
            fn(1, 2, 3, 0, 600, 320, 240)
    rng = np.random.default_rng(17)
    for roi in (rng.integers(0, 6000, (81, 122), dtype=np.uint16)[:, ::2],
                np.array([[np.nan, np.inf, 0.0]]),
                np.array([[300, 0, 6000, 9000]], dtype=np.float32)):
        args = (roi, 0.001, 0.3, 6.0)
        assert native.bbox_depth_stats(*args) == projection._py_bbox_depth_stats(*args)


def test_voxel_representatives(monkeypatch):
    rng = np.random.default_rng(8)
    points = rng.normal(size=(4000, 6)).astype(np.float32)[:, ::2]
    points[40, 2] = np.nan
    for cap in (64, 1800):
        outputs = []
        for fn in (projection._py_voxel_first_indices, _rust_module().voxel_first_indices):
            monkeypatch.setattr(projection, "_voxel_first_indices", fn)
            np.random.seed(192)
            outputs.append(projection._voxel_downsample(points, 0.5, cap))
        np.testing.assert_array_equal(*outputs)
        assert outputs[0].dtype == outputs[1].dtype == np.float32


def test_box_assignment():
    rng = np.random.default_rng(192)
    rows = rng.uniform(0.1, 1.0, (90, 7))
    for center in rng.random((16, 3)):
        for radius, threshold in ((0., 0.5), (0.8, 0.15), (0.8, 1.0)):
            args = (center, [0.25, 0.5, 0.3], 0.04, rows[::2], radius, threshold)
            assert _rust_module().match_box_3d(*args) == instance_tracker._py_match_box_3d(*args)


@pytest.mark.parametrize("strategy", ["bruteforce", "hash"])
def test_nested_boxes(strategy):
    ids = np.array([91, 15, 82, 33])
    positions = np.array([[0., 0, 0], [7, 0, 0], [0, 0, 0], [0, 0, 8.25]])
    extents = np.array([[8., 8, 8], [1, 1, 1], [8, 8, 8], [0.25, 0.25, 0.25]])
    args = (ids, positions, extents, 1.5, 0.3, 1.0, 2, strategy)
    expected = scene_graph_builder._py_compute_spatial_relations_3d(*args)
    assert _rust_module().compute_spatial_relations_3d(*args) == expected
    assert [r for r in expected if r[1] == "inside"] == [
        (15, "inside", 91, 0.0), (15, "inside", 82, 0.0)
    ]
    assert (33, "on", 91, 0.0) in expected
    assert (91, "near", 15, 7.0) in expected

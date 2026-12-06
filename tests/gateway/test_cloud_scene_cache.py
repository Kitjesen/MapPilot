"""Precision, parity, and throttling tests for CloudSceneCache and CloudViewerService."""

from __future__ import annotations

import numpy as np
import pytest

from gateway.services.viewer.cloud_scene_cache import _VOXEL_KEY_BIAS, CloudSceneCache
from gateway.services.viewer.cloud_viewer import (
    CloudViewerService,
    _fallback_label_color,
    _parse_color,
    _semantic_colors,
    _semantic_layer_info,
)
from runtime.msgs.sensor import PointCloud2


def _ref_voxel_downsample(pts: np.ndarray, voxel: float) -> tuple[np.ndarray, np.ndarray]:
    if len(pts) == 0:
        return pts, np.empty((0,), dtype=np.int64)
    keys = (pts[:, :3] / voxel).astype(np.int32)
    _, indices = np.unique(keys, axis=0, return_index=True)
    indices = np.sort(indices).astype(np.int64, copy=False)
    return pts[indices], indices


# Packed int64 downsampling must match reference axis=0 unique on normal, negative, and overflow coords.
def test_voxel_downsample_parity() -> None:
    rng = np.random.default_rng(123)
    pts = rng.uniform(-30.0, 30.0, size=(5000, 3)).astype(np.float32)
    pts = np.vstack([pts, pts[:200] + np.float32(0.01)])

    got_pts, got_idx = CloudSceneCache.voxel_downsample_with_indices(pts, 0.15)
    ref_pts, ref_idx = _ref_voxel_downsample(pts, 0.15)
    np.testing.assert_array_equal(got_idx, ref_idx)
    np.testing.assert_array_equal(got_pts, ref_pts)

    # Coordinates exceeding +/- BIAS voxels must fall back cleanly instead of wrapping.
    far_x = float((_VOXEL_KEY_BIAS + 500) * 0.15)
    overflow_pts = np.array(
        [
            [0.0, 0.0, 0.0],
            [far_x, 0.0, 0.0],
            [-far_x, 0.0, 0.0],
            [far_x + 0.01, 0.0, 0.0],
        ],
        dtype=np.float32,
    )
    got_ov, got_ov_idx = CloudSceneCache.voxel_downsample_with_indices(overflow_pts, 0.15)
    ref_ov, ref_ov_idx = _ref_voxel_downsample(overflow_pts, 0.15)
    np.testing.assert_array_equal(got_ov_idx, ref_ov_idx)
    np.testing.assert_array_equal(got_ov, ref_ov)
    assert len(got_ov) == 3


# Vectorized merge, XY-column refresh, stale-grace eviction, and max_stale_drops cap.
def test_merge_and_stale_eviction() -> None:
    cache = CloudSceneCache()
    cache.set_voxel_size(0.2)
    cache._map_viewer_stale_grace = 2
    cache._map_viewer_max_stale_drops = 2

    base = np.array(
        [
            [-1.0, -1.0, 0.0],  # stays refreshed
            [-1.0, -1.0, 1.0],  # same XY column, missing -> stale
            [-1.0, -1.0, 2.0],  # same XY column, missing -> stale
            [-1.0, -1.0, 3.0],  # same XY column, missing -> stale (3rd exceeds max_stale_drops=2)
            [5.0, 5.0, 0.0],    # untouched XY column -> never marked stale
        ],
        dtype=np.float32,
    )
    cache.replace_points(base.copy())

    fresh = np.array(
        [
            [-1.05, -1.05, 0.05],  # same voxel (-5,-5,0) as base[0], updates coords
            [2.0, 2.0, 0.0],       # brand new voxel
        ],
        dtype=np.float32,
    )
    # First miss: stale count reaches 1 (< grace=2), nothing evicted yet; fresh voxel appended.
    cache.merge_points(fresh, replace_xy_columns=True)
    snap1 = cache.snapshot_points()
    assert snap1 is not None
    assert len(snap1) == 6
    np.testing.assert_allclose(snap1[0], fresh[0])
    np.testing.assert_allclose(snap1[-1], fresh[1])

    # Second miss: 3 rows hit grace=2, but max_stale_drops=2 evicts only the first two (indices 1, 2).
    cache.merge_points(fresh, replace_xy_columns=True)
    snap2 = cache.snapshot_points()
    assert snap2 is not None
    assert len(snap2) == 4
    np.testing.assert_allclose(snap2[0], fresh[0])
    np.testing.assert_allclose(snap2[1], base[3])
    np.testing.assert_allclose(snap2[2], base[4])
    np.testing.assert_allclose(snap2[3], fresh[1])


# record_hits counts unique voxel hits per frame and guards out-of-range pack_voxel_keys.
def test_record_hits_and_overflow_guard() -> None:
    cache = CloudSceneCache()
    cache.set_voxel_size(0.1)
    pts = np.array([[0.01, 0.01, 0.01], [0.02, 0.02, 0.02], [-0.55, 0.25, -0.15]], dtype=np.float32)
    cache.record_hits(pts)
    cache.record_hits(pts[:1])

    hits = cache._voxel_hits
    k0 = int(cache.pack_voxel_keys(pts[:1])[0])
    k1 = int(cache.pack_voxel_keys(pts[2:3])[0])
    assert hits[k0] == 2
    assert hits[k1] == 1

    # Out-of-range and non-finite coordinates clamp safely instead of wrapping into origin keys.
    huge = np.array([[1e12, -1e12, np.nan]], dtype=np.float64)
    packed = cache.pack_voxel_keys(huge)
    assert packed.dtype == np.int64
    assert int(packed[0]) != k0


# Semantic layer parsing and LUT coloring must match scalar fallback bit-for-bit.
def test_semantic_colors_lut_parity() -> None:
    labels = [0, 1, 2, 15, 360, 361, 5000, 65535]
    palette = {
        1: {"name": "ground", "color": "#112233"},
        "2": {"name": "wall", "color": "#445566"},
        "15": {"name": "no_color"},
    }
    layer = {
        "labels": np.array(labels, dtype=np.uint16),
        "confidence": [-0.5, 0.0, 0.42, 1.0, 2.5, float("nan"), float("inf"), "bad"],
        "palette": palette,
    }
    info = _semantic_layer_info(layer, len(labels))
    assert info is not None
    assert isinstance(info["labels"], np.ndarray)
    np.testing.assert_array_equal(info["labels"], np.array(labels, dtype=np.int32))
    np.testing.assert_allclose(info["confidence"], [0.0, 0.0, 0.42, 1.0, 1.0, 0.0, 0.0, 0.0])

    got = _semantic_colors(info)
    assert got is not None
    expected = np.zeros((len(labels), 3), dtype=np.uint8)
    parsed_pal = info["palette"]
    for idx, lbl in enumerate(labels):
        entry = parsed_pal.get(lbl) or parsed_pal.get(str(lbl))
        color = _parse_color(entry.get("color")) if isinstance(entry, dict) else None
        expected[idx] = color or _fallback_label_color(lbl)
    np.testing.assert_array_equal(got, expected)

    # Also accepts raw list labels and rejects out-of-range labels cleanly.
    got_list = _semantic_colors({"labels": labels, "palette": palette})
    np.testing.assert_array_equal(got_list, expected)
    assert _semantic_layer_info({"labels": [-1, 0]}, 2) is None
    assert _semantic_layer_info({"labels": [0, 70000]}, 2) is None


# Throttled handle_view_cloud skips snapshot copy and coarse downsampling while updating cache.
def test_throttled_publish_skips_downsample(monkeypatch: pytest.MonkeyPatch) -> None:
    clock = [100.0]
    monkeypatch.setattr("gateway.services.viewer.cloud_viewer.time.time", lambda: clock[0])
    svc = CloudViewerService(
        queue_put_latest=lambda q, d, l, r: q.put_nowait(d),
        current_loop=lambda: None,
        push_event=lambda e: None,
        session_mode=lambda: "mapping",
        active_session_map=lambda: None,
        saved_active_map=lambda: None,
    )
    svc.configure(cloud_viewer_min_interval_s=1.0, cloud_viewer_force_interval_s=2.0)

    rng = np.random.default_rng(7)
    base_pts = rng.uniform(-15.0, 15.0, size=(70_000, 3)).astype(np.float32)
    svc.handle_view_cloud(PointCloud2(points=base_pts, frame_id="map"), source="mapd", authoritative=True)
    assert svc.cloud_published_frames() == 1

    snapshot_calls = 0
    orig_snapshot = svc._map_cache.snapshot_points

    def counted_snapshot():
        nonlocal snapshot_calls
        snapshot_calls += 1
        return orig_snapshot()

    monkeypatch.setattr(svc._map_cache, "snapshot_points", counted_snapshot)

    # Within min_interval_s: throttled frame must NOT call snapshot_points() at all.
    clock[0] += 0.1
    inc_pts = np.array([[20.0, 20.0, 0.5]], dtype=np.float32)
    svc.handle_view_cloud(PointCloud2(points=inc_pts, frame_id="map"), source="mapd", authoritative=True)
    assert snapshot_calls == 0
    assert svc.cloud_published_frames() == 1

    # After force interval: publish proceeds and calls snapshot_points() once.
    clock[0] += 2.5
    svc.handle_view_cloud(PointCloud2(points=inc_pts, frame_id="map"), source="mapd", authoritative=True)
    assert snapshot_calls == 1
    assert svc.cloud_published_frames() == 2


# Throttled replace_snapshot must not call _fetch_native_points or snapshot_points.
def test_throttled_replace_skips_native_fetch(monkeypatch: pytest.MonkeyPatch) -> None:
    clock = [100.0]
    monkeypatch.setattr("gateway.services.viewer.cloud_viewer.time.time", lambda: clock[0])
    svc = CloudViewerService(
        queue_put_latest=lambda q, d, l, r: q.put_nowait(d),
        current_loop=lambda: None,
        push_event=lambda e: None,
        session_mode=lambda: "mapping",
        active_session_map=lambda: None,
        saved_active_map=lambda: None,
    )
    svc.configure(cloud_viewer_min_interval_s=10.0)
    pts = np.array([[0.0, 0.0, 0.0], [1.0, 2.0, 3.0]], dtype=np.float32)
    cloud = PointCloud2(points=pts, frame_id="map", ts=100.0)
    svc._handle_view_cloud_locked(cloud, source="maps.voxel_cloud", authoritative=True, replace_snapshot=True)
    assert svc.cloud_published_frames() == 1

    fetch_calls = 0
    orig_fetch = svc._map_cache._fetch_native_points

    def counted_fetch():
        nonlocal fetch_calls
        fetch_calls += 1
        return orig_fetch()

    monkeypatch.setattr(svc._map_cache, "_fetch_native_points", counted_fetch)
    clock[0] += 0.1
    svc._handle_view_cloud_locked(cloud, source="maps.voxel_cloud", authoritative=True, replace_snapshot=True)
    assert fetch_calls == 0
    assert svc.cloud_published_frames() == 1


# Throttled on_map_observation skips map_points() transform while preserving freshness tracking.
def test_throttled_obs_skips_transform(monkeypatch: pytest.MonkeyPatch) -> None:
    import math

    from runtime.msgs.geometry import Pose, Quaternion, Transform, Vector3
    from runtime.msgs.map import MapObservationFrame

    clock = [100.0]
    monkeypatch.setattr("gateway.services.viewer.cloud_viewer.time.time", lambda: clock[0])
    svc = CloudViewerService(
        queue_put_latest=lambda q, d, l, r: q.put_nowait(d),
        current_loop=lambda: None,
        push_event=lambda e: None,
        session_mode=lambda: "navigating",
        active_session_map=lambda: None,
        saved_active_map=lambda: None,
    )
    svc.configure(scan_viewer_min_interval_s=1.0)
    svc.scan_subscribe()

    tr = Transform(Vector3(1.0, 2.0, 0.0), Quaternion.from_euler(0.0, 0.0, math.pi / 2), frame_id="map", child_frame_id="body", ts=100.0)
    obs1 = MapObservationFrame(
        points=np.array([[1.0, 0.0, 0.0]], dtype=np.float32),
        sequence=1,
        reset_epoch=1,
        ts=100.0,
        frame_id="map",
        sensor_frame_id="body",
        sensor_origin=tr.translation,
        map_sensor_pose=Pose(tr.translation, tr.rotation),
        map_sensor_transform=tr,
    )
    svc.on_map_observation(obs1)
    assert svc.scan_published_frames() == 1

    obs2 = MapObservationFrame(
        points=np.array([[2.0, 0.0, 0.0]], dtype=np.float32),
        sequence=2,
        reset_epoch=1,
        ts=100.05,
        frame_id="map",
        sensor_frame_id="body",
        sensor_origin=tr.translation,
        map_sensor_pose=Pose(tr.translation, tr.rotation),
        map_sensor_transform=tr,
    )
    transform_calls = 0

    def fail_if_called():
        nonlocal transform_calls
        transform_calls += 1
        raise AssertionError("throttled observation must not call map_points()")

    monkeypatch.setattr(obs2, "map_points", fail_if_called)
    clock[0] += 0.05
    svc.on_map_observation(obs2)
    assert transform_calls == 0
    assert svc._observation_sequence == 2
    assert svc.scan_published_frames() == 1


# Clean float32 (N, 3) clouds pass through _filter_valid_xyz with zero copy; NaN/Inf/outliers filter out.
def test_filter_valid_xyz_zero_copy() -> None:
    from gateway.services.viewer.cloud_viewer import _filter_valid_xyz

    clean = np.array([[1.0, 2.0, 3.0], [-4.0, 5.0, -6.0]], dtype=np.float32)
    out, mask = _filter_valid_xyz(clean, 1000.0)
    assert out is clean
    assert mask is None

    dirty = np.array(
        [[1.0, 2.0, 3.0], [np.nan, 0.0, 0.0], [np.inf, 0.0, 0.0], [1500.0, 0.0, 0.0], [-2.0, 0.5, 1.0]],
        dtype=np.float32,
    )
    filtered, mask2 = _filter_valid_xyz(dirty, 1000.0)
    assert mask2 is not None
    assert filtered.shape == (2, 3)
    np.testing.assert_array_equal(filtered, [[1.0, 2.0, 3.0], [-2.0, 0.5, 1.0]])

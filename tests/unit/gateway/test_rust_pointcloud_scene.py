"""Parity and 60k-point benchmark suite for the Rust pointcloud_codec + LtCloudSceneCache kernel."""

from __future__ import annotations

import ctypes
import statistics
import struct
import time
import types
from contextlib import contextmanager
from typing import Iterator

import numpy as np
import pytest

from drivers.sim import endpoint as sim_endpoint
from drivers.sim.endpoint import SimEndpointDriverModule
from drivers.sim.mujoco import sensors as mujoco_sensors
from drivers.sim.mujoco.sensors import (
    make_livox_custom_msg,
    make_pointcloud2,
    pack_livox_custom_points,
    pack_pointcloud2_bytes,
)
from gateway.services import cloud_scene_cache, cloud_viewer
from gateway.services.cloud_scene_cache import (
    _VOXEL_KEY_BIAS,
    CloudSceneCache,
    scene_cache_backend,
)
from gateway.services.cloud_viewer import (
    _downsample_min_observed_z,
    _fallback_label_color,
    _occupancy_grid_contract,
    _semantic_colors,
)
from runtime.utils import binary_codec
from runtime.utils.binary_codec import (
    HEADER_SIZE,
    decode_pointcloud,
    decode_pointcloud_frame,
    encode_pointcloud,
    encoder_backend,
    load_pointcloud_codec_cdll,
)

pytestmark = pytest.mark.skipif(
    load_pointcloud_codec_cdll() is None,
    reason="lingtu_pointcloud_codec shared library not built",
)


@contextmanager
def _force_python_codec(monkeypatch: pytest.MonkeyPatch) -> Iterator[None]:
    with monkeypatch.context() as mp:
        mp.setattr(binary_codec, "_load_native_codec", lambda: None)
        yield


@contextmanager
def _force_python_scene_cache(monkeypatch: pytest.MonkeyPatch) -> Iterator[None]:
    with monkeypatch.context() as mp:
        mp.setattr(cloud_scene_cache, "_load_native_scene_lib", lambda: None)
        yield


def _rand_cloud(n: int, seed: int, span: float = 45.0) -> np.ndarray:
    rng = np.random.default_rng(seed)
    return rng.uniform(-span, span, size=(n, 3)).astype(np.float32)


# Verify the Cargo cdylib is actually loaded on the current platform (not falling back).
def test_rust_library_loaded() -> None:
    binary_codec.load_pointcloud_codec_cdll.cache_clear()
    binary_codec._load_native_codec.cache_clear()
    cloud_scene_cache._load_native_scene_lib.cache_clear()

    lib = load_pointcloud_codec_cdll()
    assert lib is not None, "lingtu_pointcloud_codec shared library was not discovered"
    assert lib.lt_pointcloud_codec_abi_version() == 3
    assert lib.lt_pointcloud_codec_sizeof_header() == 296
    assert lib.lt_scene_cache_sizeof_config() == 24
    assert lib.lt_viewer_ops_sizeof_min_z_stats() == 24
    assert lib.lt_viewer_ops_sizeof_occupancy_summary() == 24
    assert lib.lt_sim_pack_pointcloud2_step() == 24
    assert lib.lt_sim_pack_livox_point_bytes() == 19
    assert encoder_backend() == "rust"
    assert scene_cache_backend() == "rust"

    cache = CloudSceneCache()
    assert cache.is_native is True


# Rust PCLD v1 encode and decode must match pure-Python fallback byte-for-byte and bit-for-bit.
def test_v1_encode_decode_parity(monkeypatch: pytest.MonkeyPatch) -> None:
    rng = np.random.default_rng(101)
    half_boundary = np.array(
        [
            [-1.0, -2.0, -3.0],
            [-1.0 + 0.0025, -2.0 + 0.0075, -3.0 + 0.0125],
            [1.0, 2.0, 3.0],
        ],
        dtype=np.float32,
    )
    non_contig = rng.uniform(-20.0, 20.0, size=(300, 6)).astype(np.float32)[:, ::2]
    cases = [
        ("empty", np.empty((0, 3), dtype=np.float32), None, 0.005),
        ("xyz_2k", _rand_cloud(2000, seed=11), None, 0.005),
        (
            "xyz_rgb",
            _rand_cloud(512, seed=12),
            rng.integers(0, 256, size=(512, 3), dtype=np.uint8),
            0.005,
        ),
        ("xyzi_4col", rng.uniform(-30.0, 30.0, size=(256, 4)).astype(np.float32), None, 0.004),
        ("non_contiguous", non_contig, None, 0.005),
        ("ties_to_even", half_boundary, None, 0.005),
        (
            "large_outdoor_extent",
            np.array([[-600.0, -50.0, -5.0], [600.0, 80.0, 15.0], [12.34, -9.87, 1.5]], dtype=np.float32),
            None,
            0.005,
        ),
    ]

    for name, pts, colors, scale in cases:
        rust_buf = encode_pointcloud(pts, scale=scale, colors=colors)
        with _force_python_codec(monkeypatch):
            py_buf = encode_pointcloud(pts, scale=scale, colors=colors)
        assert rust_buf == py_buf, f"v1 byte mismatch on {name}"

        rust_pts, rust_rgb = decode_pointcloud(rust_buf)
        with _force_python_codec(monkeypatch):
            py_pts, py_rgb = decode_pointcloud(py_buf)
        np.testing.assert_array_equal(rust_pts, py_pts)
        if py_rgb is None:
            assert rust_rgb is None
        else:
            assert rust_rgb is not None
            np.testing.assert_array_equal(rust_rgb, py_rgb)


# Rust PCLD v2 encode and decode must match pure-Python fallback across metadata and UTF-8 frames.
def test_v2_encode_decode_parity(monkeypatch: pytest.MonkeyPatch) -> None:
    rng = np.random.default_rng(202)
    cases = [
        ("empty_reset", np.empty((0, 3), dtype=np.float32), None, "map", 1, 0.0, 0, "reset", 0.005),
        ("odd_fid", _rand_cloud(1024, seed=21), None, "map", 9, 42.125, 77, "scan", 0.005),
        (
            "even_fid_rgb",
            _rand_cloud(768, seed=22),
            rng.integers(0, 256, size=(768, 3), dtype=np.uint8),
            "odom",
            12,
            98765.4321,
            333,
            "map",
            0.005,
        ),
        ("utf8_cjk", _rand_cloud(128, seed=23), None, "园区/地图_v2", 5, 1.5, 8, "cloud", 0.005),
        ("empty_fid", _rand_cloud(64, seed=24), None, "", 0, 0.0, 1, "cloud", 0.005),
        ("max_fid", _rand_cloud(32, seed=25), None, "z" * 255, 0xFFFFFFFF, -3.25, 0xFFFFFFFF, "scan", 0.01),
    ]

    for name, pts, colors, fid, epoch, stamp_s, seq, kind, scale in cases:
        rust_buf = encode_pointcloud(
            pts,
            scale=scale,
            colors=colors,
            frame_id=fid,
            epoch=epoch,
            stamp_s=stamp_s,
            sequence=seq,
            stream_kind=kind,
        )
        with _force_python_codec(monkeypatch):
            py_buf = encode_pointcloud(
                pts,
                scale=scale,
                colors=colors,
                frame_id=fid,
                epoch=epoch,
                stamp_s=stamp_s,
                sequence=seq,
                stream_kind=kind,
            )
        assert rust_buf == py_buf, f"v2 byte mismatch on {name}"

        rust_frame = decode_pointcloud_frame(rust_buf)
        with _force_python_codec(monkeypatch):
            py_frame = decode_pointcloud_frame(py_buf)

        np.testing.assert_array_equal(rust_frame.points, py_frame.points)
        assert rust_frame.frame_id == py_frame.frame_id
        assert rust_frame.epoch == py_frame.epoch
        assert rust_frame.sequence == py_frame.sequence
        assert rust_frame.stamp_s == py_frame.stamp_s
        assert rust_frame.stream_kind == py_frame.stream_kind
        if py_frame.colors is None:
            assert rust_frame.colors is None
        else:
            assert rust_frame.colors is not None
            np.testing.assert_array_equal(rust_frame.colors, py_frame.colors)


# Non-finite coordinates and malformed frames must raise ValueError cleanly on Rust path.
def test_codec_nan_inf_and_errors(monkeypatch: pytest.MonkeyPatch) -> None:
    for bad_val in (float("nan"), float("inf"), float("-inf")):
        bad_pts = np.array([[0.0, 1.0, 2.0], [bad_val, 0.0, 0.0]], dtype=np.float32)
        with pytest.raises(ValueError, match="non-finite"):
            encode_pointcloud(bad_pts)
        with pytest.raises(ValueError, match="non-finite"):
            encode_pointcloud(bad_pts, frame_id="map")

    valid_v2 = bytearray(
        encode_pointcloud(_rand_cloud(8, seed=31), frame_id="map", epoch=1, stamp_s=2.0, sequence=3)
    )

    # Truncated buffer, bad magic, unsupported version, corrupt huge count, bad UTF-8 frame_id.
    corrupt_huge_count = bytearray(encode_pointcloud(np.empty((0, 3), dtype=np.float32)))
    corrupt_huge_count[8:12] = (0xFFFFFFFF).to_bytes(4, "little")

    bad_utf8 = bytearray(valid_v2)
    bad_utf8[48] = 0xFF

    malformed_buffers = [
        b"PCLD\x01",
        b"XXXX" + b"\x00" * (HEADER_SIZE - 4),
        b"PCLD\x09" + b"\x00" * (HEADER_SIZE - 5),
        bytes(corrupt_huge_count),
        bytes(bad_utf8),
        bytes(valid_v2[:-1]),
        bytes(valid_v2) + b"\x00",
    ]
    for bad_buf in malformed_buffers:
        with pytest.raises(ValueError):
            decode_pointcloud_frame(bad_buf)
        with _force_python_codec(monkeypatch):
            with pytest.raises(ValueError):
                decode_pointcloud_frame(bad_buf)


# Voxel key packing and downsampling must match Python fallback across dtypes and overflow coords.
def test_voxel_keys_and_downsample(monkeypatch: pytest.MonkeyPatch) -> None:
    rng = np.random.default_rng(404)
    pts_f32 = rng.uniform(-40.0, 40.0, size=(8000, 3)).astype(np.float32)
    pts_f32 = np.vstack([pts_f32, pts_f32[:500] + np.float32(0.005)])
    pts_f64 = pts_f32.astype(np.float64)
    pts_4col = np.column_stack([pts_f32, np.arange(len(pts_f32), dtype=np.float32)])

    far = float((_VOXEL_KEY_BIAS + 2000) * 0.15)
    extreme = np.array(
        [
            [0.0, 0.0, 0.0],
            [far, -far, 1.0],
            [far + 0.01, -far, 1.0],
            [float("nan"), float("inf"), float("-inf")],
        ],
        dtype=np.float64,
    )

    rust_cache = CloudSceneCache()
    with _force_python_scene_cache(monkeypatch):
        py_cache = CloudSceneCache()

    for arr in (pts_f32, pts_f64, extreme, extreme.astype(np.float32)):
        np.testing.assert_array_equal(rust_cache.pack_voxel_keys(arr), py_cache.pack_voxel_keys(arr))
        np.testing.assert_array_equal(rust_cache.pack_xy_voxel_keys(arr), py_cache.pack_xy_voxel_keys(arr))

    for arr in (pts_f32, pts_f64, pts_4col, extreme[:3].astype(np.float32)):
        r_pts, r_idx = CloudSceneCache.voxel_downsample_with_indices(arr, 0.15)
        with _force_python_scene_cache(monkeypatch):
            p_pts, p_idx = CloudSceneCache.voxel_downsample_with_indices(arr, 0.15)
        np.testing.assert_array_equal(r_idx, p_idx)
        np.testing.assert_array_equal(r_pts, p_pts)


# Multi-frame scene accumulation, XY-column stale aging, capped drops, and max_points cap match Python.
def test_scene_cache_multiframe_parity(monkeypatch: pytest.MonkeyPatch) -> None:
    rust_cache = CloudSceneCache()
    with _force_python_scene_cache(monkeypatch):
        py_cache = CloudSceneCache()

    assert rust_cache.is_native is True
    assert py_cache.is_native is False

    for c in (rust_cache, py_cache):
        c.set_voxel_size(0.2)
        c._map_viewer_stale_grace = 2
        c._map_viewer_max_stale_drops = 25
        c._map_viewer_max_points = 1200

    rng = np.random.default_rng(505)
    # Seed initial ground + vertical obstacle columns that will partially disappear.
    xy_grid = rng.uniform(-8.0, 8.0, size=(300, 2)).astype(np.float32)
    z_ground = np.zeros((300, 1), dtype=np.float32)
    z_tall = rng.uniform(0.6, 2.4, size=(120, 1)).astype(np.float32)
    frame0 = np.vstack([np.hstack([xy_grid, z_ground]), np.hstack([xy_grid[:120], z_tall])])

    rust_cache.replace_points(frame0.copy())
    py_cache.replace_points(frame0.copy())

    for step in range(14):
        # Observe moving subset of XY columns at ground height + new perimeter points + jitter.
        observed_xy = xy_grid[(step * 15) % 200 : ((step * 15) % 200) + 90] + np.float32(0.01)
        ground_obs = np.hstack([observed_xy, np.full((len(observed_xy), 1), 0.02, dtype=np.float32)])
        new_ring = rng.uniform(-12.0 - step, 12.0 + step, size=(220, 3)).astype(np.float32)
        frame = np.vstack([ground_obs, new_ring])

        if step == 7:
            for c in (rust_cache, py_cache):
                c.set_voxel_size(0.25)

        if step % 3 == 0:
            rust_cache.update_clean_points(frame)
            py_cache.update_clean_points(frame)
        else:
            rep_xy = (step % 2) == 1
            rust_cache.merge_points(frame, replace_xy_columns=rep_xy)
            py_cache.merge_points(frame, replace_xy_columns=rep_xy)

        rust_cache.record_hits(frame)
        py_cache.record_hits(frame)

        assert rust_cache.point_count() == py_cache.point_count(), f"count mismatch at step {step}"
        r_snap = rust_cache.snapshot_points()
        p_snap = py_cache.snapshot_points()
        assert r_snap is not None and p_snap is not None
        np.testing.assert_array_equal(r_snap, p_snap, err_msg=f"points mismatch at step {step}")
        assert rust_cache._map_point_keys == py_cache._map_point_keys
        assert rust_cache._map_point_stale_counts == py_cache._map_point_stale_counts
        assert rust_cache._voxel_hits == py_cache._voxel_hits

    rust_cache.clear()
    py_cache.clear()
    assert rust_cache.snapshot_points() is None
    assert py_cache.snapshot_points() is None
    assert rust_cache.point_count() == 0
    assert rust_cache._voxel_hits == {}


# Multi-frame min_hits promotion and direct C ABI handle lifecycle match Python fallback.
def test_scene_cache_hit_promotion(monkeypatch: pytest.MonkeyPatch) -> None:
    rust_cache = CloudSceneCache()
    with _force_python_scene_cache(monkeypatch):
        py_cache = CloudSceneCache()

    for c in (rust_cache, py_cache):
        c.set_voxel_size(0.15)
        c._voxel_min_hits = 3
        c._map_viewer_stale_grace = 2
        c._map_viewer_max_stale_drops = 32
        c._map_viewer_max_points = 400

    rng = np.random.default_rng(606)
    static_surface = rng.uniform(-6.0, 6.0, size=(260, 3)).astype(np.float32)

    for step in range(6):
        transient_noise = rng.uniform(-15.0, 15.0, size=(150, 3)).astype(np.float32)
        jitter = rng.uniform(-0.005, 0.005, size=static_surface.shape).astype(np.float32)
        frame = np.vstack([static_surface + jitter, transient_noise])

        rc = rust_cache.ingest_promoted(frame, replace_xy_columns=(step >= 3))
        pc = py_cache.ingest_promoted(frame, replace_xy_columns=(step >= 3))
        assert rc == pc
        if step < 2:
            assert rc == 0
        else:
            r_snap = rust_cache.snapshot_points()
            p_snap = py_cache.snapshot_points()
            assert r_snap is not None and p_snap is not None
            np.testing.assert_array_equal(r_snap, p_snap)

    # Also verify direct C ABI opaque handle create -> ingest -> points -> destroy.
    lib = load_pointcloud_codec_cdll()
    assert lib is not None
    handle = lib.lt_scene_cache_create(
        ctypes.c_double(0.15),
        ctypes.c_uint32(500),
        ctypes.c_int32(2),
        ctypes.c_int32(3),
        ctypes.c_uint32(64),
    )
    assert handle
    try:
        cnt = ctypes.c_uint32(0)
        pts = np.ascontiguousarray(static_surface[:20], dtype=np.float32)
        assert lib.lt_scene_cache_ingest(
            ctypes.c_void_p(handle), ctypes.c_void_p(pts.ctypes.data), 20, 5, ctypes.byref(cnt)
        ) == 0
        assert cnt.value == 0
        assert lib.lt_scene_cache_ingest(
            ctypes.c_void_p(handle), ctypes.c_void_p(pts.ctypes.data), 20, 5, ctypes.byref(cnt)
        ) == 0
        assert cnt.value > 0
        out = np.empty((cnt.value, 3), dtype=np.float32)
        got = ctypes.c_uint32(0)
        assert lib.lt_scene_cache_points(
            ctypes.c_void_p(handle), ctypes.c_void_p(out.ctypes.data), cnt.value, ctypes.byref(got)
        ) == 0
        assert got.value == cnt.value
    finally:
        lib.lt_scene_cache_destroy(ctypes.c_void_p(handle))


# Measure 60k-point PCLD v2 encode/decode and 60k-point CloudSceneCache ingest speedups.
def test_benchmark_60k_speedup(monkeypatch: pytest.MonkeyPatch) -> None:
    rng = np.random.default_rng(707)
    pts_60k = rng.uniform(-35.0, 35.0, size=(60_000, 3)).astype(np.float32)
    rgb_60k = rng.integers(0, 256, size=(60_000, 3), dtype=np.uint8)

    # Warmup both backends.
    rust_wire = encode_pointcloud(
        pts_60k, colors=rgb_60k, frame_id="map", epoch=1, stamp_s=10.0, sequence=1, stream_kind="map"
    )
    _ = decode_pointcloud_frame(rust_wire)
    with _force_python_codec(monkeypatch):
        py_wire = encode_pointcloud(
            pts_60k, colors=rgb_60k, frame_id="map", epoch=1, stamp_s=10.0, sequence=1, stream_kind="map"
        )
        _ = decode_pointcloud_frame(py_wire)
    assert rust_wire == py_wire

    runs = 15
    rust_enc_ms: list[float] = []
    rust_dec_ms: list[float] = []
    py_enc_ms: list[float] = []
    py_dec_ms: list[float] = []

    for i in range(runs):
        t0 = time.perf_counter()
        buf = encode_pointcloud(
            pts_60k, colors=rgb_60k, frame_id="map", epoch=1, stamp_s=10.0, sequence=i, stream_kind="map"
        )
        rust_enc_ms.append((time.perf_counter() - t0) * 1000.0)

        t0 = time.perf_counter()
        _ = decode_pointcloud_frame(buf)
        rust_dec_ms.append((time.perf_counter() - t0) * 1000.0)

    with _force_python_codec(monkeypatch):
        for i in range(runs):
            t0 = time.perf_counter()
            buf = encode_pointcloud(
                pts_60k, colors=rgb_60k, frame_id="map", epoch=1, stamp_s=10.0, sequence=i, stream_kind="map"
            )
            py_enc_ms.append((time.perf_counter() - t0) * 1000.0)

            t0 = time.perf_counter()
            _ = decode_pointcloud_frame(buf)
            py_dec_ms.append((time.perf_counter() - t0) * 1000.0)

    # Prepare realistic 60k-point LiDAR frames (ground + walls + dynamic obstacles, 0.3m/frame motion).
    angles = rng.uniform(0.0, 2.0 * np.pi, size=60_000).astype(np.float32)
    radii = rng.uniform(1.0, 28.0, size=60_000).astype(np.float32)
    scan_x = np.cos(angles) * radii
    scan_y = np.sin(angles) * radii
    scan_z = np.where(radii > 22.0, rng.uniform(0.0, 2.2, size=60_000), rng.normal(0.0, 0.02, size=60_000)).astype(
        np.float32
    )
    base_lidar_60k = np.column_stack([scan_x, scan_y, scan_z])
    frames_60k = [
        base_lidar_60k + np.array([k * 0.35, k * 0.15, 0.0], dtype=np.float32)
        for k in range(1, 7)
    ]

    def _bench_ingest(use_rust: bool) -> tuple[float, float]:
        ctx = _force_python_scene_cache(monkeypatch) if not use_rust else _noop_ctx()
        ingest_samples_ms: list[float] = []
        ds_samples_ms: list[float] = []
        with ctx:
            for _ in range(5):
                t_ds = time.perf_counter()
                _ = CloudSceneCache.voxel_downsample(base_lidar_60k, 0.15)
                ds_samples_ms.append((time.perf_counter() - t_ds) * 1000.0)

                cache = CloudSceneCache()
                cache._map_viewer_max_points = 120_000
                sampled0 = CloudSceneCache.voxel_downsample(base_lidar_60k, 0.15)
                cache.replace_points(sampled0)
                cache.record_hits(base_lidar_60k)
                t0 = time.perf_counter()
                for f in frames_60k:
                    sampled = CloudSceneCache.voxel_downsample(f, 0.15)
                    cache.merge_points(sampled, replace_xy_columns=True)
                    cache.record_hits(f)
                elapsed_per_frame = ((time.perf_counter() - t0) * 1000.0) / len(frames_60k)
                ingest_samples_ms.append(elapsed_per_frame)
        return statistics.median(ingest_samples_ms), statistics.median(ds_samples_ms)

    rust_ingest_ms, rust_ds_ms = _bench_ingest(use_rust=True)
    py_ingest_ms, py_ds_ms = _bench_ingest(use_rust=False)

    med_r_enc = statistics.median(rust_enc_ms)
    med_p_enc = statistics.median(py_enc_ms)
    med_r_dec = statistics.median(rust_dec_ms)
    med_p_dec = statistics.median(py_dec_ms)

    enc_speedup = med_p_enc / max(med_r_enc, 1e-6)
    dec_speedup = med_p_dec / max(med_r_dec, 1e-6)
    ds_speedup = py_ds_ms / max(rust_ds_ms, 1e-6)
    ingest_speedup = py_ingest_ms / max(rust_ingest_ms, 1e-6)

    print(
        f"\n[60k bench] encode_v2: py={med_p_enc:.3f}ms vs rust={med_r_enc:.3f}ms ({enc_speedup:.2f}x) | "
        f"decode_v2: py={med_p_dec:.3f}ms vs rust={med_r_dec:.3f}ms ({dec_speedup:.2f}x) | "
        f"voxel_downsample: py={py_ds_ms:.3f}ms vs rust={rust_ds_ms:.3f}ms ({ds_speedup:.2f}x) | "
        f"scene_cache_ingest: py={py_ingest_ms:.3f}ms vs rust={rust_ingest_ms:.3f}ms ({ingest_speedup:.2f}x)"
    )

    assert med_r_enc < med_p_enc
    assert rust_ingest_ms < py_ingest_ms


@contextmanager
def _noop_ctx() -> Iterator[None]:
    yield


@contextmanager
def _disable_v3_native(monkeypatch: pytest.MonkeyPatch) -> Iterator[None]:
    with monkeypatch.context() as mp:
        mp.setenv("LINGTU_POINTCLOUD_CODEC_DISABLE", "1")
        yield


@contextmanager
def _enable_v3_native(monkeypatch: pytest.MonkeyPatch) -> Iterator[None]:
    with monkeypatch.context() as mp:
        mp.delenv("LINGTU_POINTCLOUD_CODEC_DISABLE", raising=False)
        mp.delenv("LINGTU_DISABLE_NATIVE_CODEC", raising=False)
        yield


class _FakePointField:
    FLOAT32 = 7
    UINT16 = 4

    def __init__(self, *, name: str, offset: int, datatype: int, count: int) -> None:
        self.name = name
        self.offset = offset
        self.datatype = datatype
        self.count = count


class _FakePointCloud2Msg:
    def __init__(self) -> None:
        self.header = types.SimpleNamespace(stamp=None, frame_id="")
        self.height = 0
        self.width = 0
        self.is_dense = False
        self.is_bigendian = False
        self.fields: list[_FakePointField] = []
        self.point_step = 0
        self.row_step = 0
        self.data = b""


class _FakeLivoxPoint:
    __slots__ = ("line", "offset_time", "reflectivity", "tag", "x", "y", "z")


class _FakeLivoxMsg:
    def __init__(self) -> None:
        self.header = types.SimpleNamespace(stamp=None, frame_id="")
        self.timebase = 0
        self.point_num = 0
        self.lidar_id = 0
        self.rsvd = [0, 0, 0]
        self.points: list[_FakeLivoxPoint] = []


def _occ_layer_and_frame(grid: np.ndarray) -> tuple[dict, dict]:
    layer = {
        "id": "maps.occupancy",
        "type": "grid",
        "topic": "/maps/occupancy",
        "source": "mapd",
        "metadata": {
            "height": grid.shape[0],
            "width": grid.shape[1],
            "resolution": 0.05,
            "origin": {"x": -5.0, "y": -3.0, "z": 0.25, "yaw": 0.2},
        },
        "grid": grid,
    }
    frame = {
        "ts": 100.0,
        "frame_id": "map",
        "metadata": {
            "producer_boot_id": "boot-1",
            "reset_epoch": 2,
            "generation": 15,
            "observation_sequence": 10,
            "live": True,
        },
    }
    return layer, frame


# Verify LINGTU_POINTCLOUD_CODEC_DISABLE=1 disables all v3 native loaders cleanly.
def test_disable_env_flag_honored(monkeypatch: pytest.MonkeyPatch) -> None:
    with _enable_v3_native(monkeypatch):
        assert cloud_viewer._native_viewer_ops_lib() is not None
        assert mujoco_sensors._native_sim_pack_lib() is not None
        assert sim_endpoint._native_sim_unpack_lib() is not None
    with _disable_v3_native(monkeypatch):
        assert cloud_viewer._native_viewer_ops_lib() is None
        assert mujoco_sensors._native_sim_pack_lib() is None
        assert sim_endpoint._native_sim_unpack_lib() is None


# Rust _downsample_min_observed_z must match NumPy fallback bit-for-bit across factors and NaNs.
def test_viewer_min_z_downsample_parity(monkeypatch: pytest.MonkeyPatch) -> None:
    rng = np.random.default_rng(801)
    grid_513 = rng.uniform(-10.0, 20.0, size=(513, 513)).astype(np.float32)
    grid_513[rng.random((513, 513)) < 0.15] = np.nan
    grid_513[0, 1] = np.inf
    grid_513[1, 0] = -np.inf
    grid_513[10:14, 10:14] = np.nan

    cases = [
        ("factor1_f64", np.array([[-1.25, np.nan], [np.inf, 3.5]], dtype=np.float64), 1),
        ("all_nan", np.full((7, 9), np.nan, dtype=np.float32), 2),
        ("non_contig", grid_513[:101, ::2], 3),
        ("oversized_513", grid_513, 2),
    ]
    for name, src, factor in cases:
        with _enable_v3_native(monkeypatch):
            rust_out = _downsample_min_observed_z(src, factor)
        with _disable_v3_native(monkeypatch):
            py_out = _downsample_min_observed_z(src, factor)
        assert rust_out.dtype == py_out.dtype
        assert rust_out.shape == py_out.shape
        np.testing.assert_array_equal(np.isnan(rust_out), np.isnan(py_out), err_msg=name)
        valid = ~np.isnan(py_out)
        np.testing.assert_array_equal(rust_out[valid], py_out[valid], err_msg=name)


# Rust _occupancy_grid_contract must match NumPy fallback across dtypes, edges, and bad cells.
def test_viewer_occupancy_contract_parity(monkeypatch: pytest.MonkeyPatch) -> None:
    rng = np.random.default_rng(802)
    vals = np.array([-1, 0, 100], dtype=np.int8)
    grid_i8 = vals[rng.integers(0, 3, size=(513, 513))]
    grid_i8[0, 0] = 100
    grid_i8[-1, -1] = 100
    grid_i8[2:10, 2:10] = 0

    valid_cases = [
        ("small_f32", np.array([[-1.0, 0.0, 100.0], [100.0, -1.0, 0.0]], dtype=np.float32)),
        ("small_i64", np.array([[-1, 0, 100], [0, 0, -1]], dtype=np.int64)),
        ("budget_exact", np.zeros((256, 512), dtype=np.float32)),
        ("oversized_i8", grid_i8),
        ("oversized_f32", grid_i8.astype(np.float32)),
        ("oversized_f64", grid_i8.astype(np.float64)),
    ]
    for name, grid in valid_cases:
        layer, frame = _occ_layer_and_frame(grid)
        with _enable_v3_native(monkeypatch):
            rust_res = _occupancy_grid_contract(layer, frame)
        with _disable_v3_native(monkeypatch):
            py_res = _occupancy_grid_contract(layer, frame)
        assert rust_res == py_res, f"occupancy contract mismatch on {name}"

    for bad_val in (1.0, -2.0, 99.0, 255.0, 256.0, float("nan"), float("inf")):
        bad_grid = np.array([[0.0, bad_val], [-1.0, 100.0]], dtype=np.float32)
        layer, frame = _occ_layer_and_frame(bad_grid)
        with _enable_v3_native(monkeypatch):
            assert _occupancy_grid_contract(layer, frame) is None
        with _disable_v3_native(monkeypatch):
            assert _occupancy_grid_contract(layer, frame) is None


# Rust _semantic_colors must match Python LUT across all 360 fallback hues, overrides, and edge labels.
def test_viewer_semantic_colors_parity(monkeypatch: pytest.MonkeyPatch) -> None:
    all_hues = np.arange(360, dtype=np.int32)
    with _enable_v3_native(monkeypatch):
        rust_lut = _semantic_colors({"labels": all_hues, "palette": {}})
    with _disable_v3_native(monkeypatch):
        py_lut = _semantic_colors({"labels": all_hues, "palette": {}})
    assert rust_lut is not None and py_lut is not None
    np.testing.assert_array_equal(rust_lut, py_lut)
    for i in range(360):
        assert tuple(int(c) for c in rust_lut[i]) == _fallback_label_color(i)

    palette = {
        1: {"name": "ground", "color": "#112233"},
        "2": {"name": "wall", "color": "#445566"},
        "15": {"name": "no_color"},
        "-5": {"name": "neg", "color": "#aabbcc"},
        "70000": {"name": "big", "color": "#010203"},
    }
    cases = [
        ("empty", np.empty((0,), dtype=np.int32)),
        ("normal_u16", np.array([0, 1, 2, 15, 359, 360, 5000, 65535], dtype=np.uint16)),
        ("out_of_range", np.array([-361, -5, -1, 0, 1, 2, 70000, 100000], dtype=np.int32)),
        ("list_input", [0, 1, 2, 360, 1024]),
    ]
    for name, labels in cases:
        info = {"labels": labels, "palette": palette}
        with _enable_v3_native(monkeypatch):
            rust_rgb = _semantic_colors(info)
        with _disable_v3_native(monkeypatch):
            py_rgb = _semantic_colors(info)
        assert rust_rgb is not None and py_rgb is not None
        np.testing.assert_array_equal(rust_rgb, py_rgb, err_msg=name)


# Rust PointCloud2 & Livox packers and strided unpacker must match Python byte-for-byte.
def test_sim_pack_and_strided_unpack_parity(monkeypatch: pytest.MonkeyPatch) -> None:
    rng = np.random.default_rng(803)
    n = 1024
    xyzi = rng.uniform(-30.0, 30.0, size=(n, 4)).astype(np.float32)
    xyzi[:, 3] = rng.uniform(-10.0, 270.0, size=n).astype(np.float32)
    # Include exact ties-to-even half-integers and boundaries in intensity.
    xyzi[:6, 3] = np.array([0.5, 1.5, 2.5, 3.5, -0.4, 255.4], dtype=np.float32)
    rel_t_f32 = rng.uniform(0.0, 0.1, size=n).astype(np.float32)
    rel_t_f64 = rng.uniform(-0.005, 0.1, size=n).astype(np.float64)
    rings = rng.integers(0, 4, size=n, dtype=np.uint16)
    stamp = types.SimpleNamespace(sec=12, nanosec=345_000_000)

    # 1. make_pointcloud2 & pack_pointcloud2_bytes (with and without optional arrays + non-contig).
    for name, pts_in, rt, rg in [
        ("defaults", xyzi, None, None),
        ("full", xyzi, rel_t_f32, rings),
        ("non_contig", xyzi[::2], rel_t_f32[::2], rings[::2]),
        ("empty", np.empty((0, 4), dtype=np.float32), None, None),
    ]:
        with _enable_v3_native(monkeypatch):
            r_msg = make_pointcloud2(
                points_xyzi=pts_in,
                stamp=stamp,
                frame_id="lidar_link",
                pointcloud_cls=_FakePointCloud2Msg,
                pointfield_cls=_FakePointField,
                relative_times_s=rt,
                rings=rg,
            )
        with _disable_v3_native(monkeypatch):
            p_msg = make_pointcloud2(
                points_xyzi=pts_in,
                stamp=stamp,
                frame_id="lidar_link",
                pointcloud_cls=_FakePointCloud2Msg,
                pointfield_cls=_FakePointField,
                relative_times_s=rt,
                rings=rg,
            )
        assert r_msg.data == p_msg.data, f"PointCloud2 byte mismatch on {name}"
        assert r_msg.row_step == p_msg.row_step
        assert r_msg.width == p_msg.width

    # 2. pack_livox_custom_points & make_livox_custom_msg (including ring > 255 fallback).
    for name, rg in [("rings_none", None), ("rings_u8", rings), ("rings_gt255", np.full(n, 300, dtype=np.uint16))]:
        with _enable_v3_native(monkeypatch):
            r_livox = make_livox_custom_msg(
                points_xyzi=xyzi,
                stamp=stamp,
                frame_id="livox_frame",
                custom_msg_cls=_FakeLivoxMsg,
                custom_point_cls=_FakeLivoxPoint,
                relative_times_s=rel_t_f64,
                rings=rg,
            )
        with _disable_v3_native(monkeypatch):
            p_livox = make_livox_custom_msg(
                points_xyzi=xyzi,
                stamp=stamp,
                frame_id="livox_frame",
                custom_msg_cls=_FakeLivoxMsg,
                custom_point_cls=_FakeLivoxPoint,
                relative_times_s=rel_t_f64,
                rings=rg,
            )
        assert r_livox.point_num == p_livox.point_num == n
        assert r_livox.timebase == p_livox.timebase
        for rp, pp in zip(r_livox.points, p_livox.points):
            assert (rp.offset_time, rp.x, rp.y, rp.z, rp.reflectivity, rp.tag, rp.line) == (
                pp.offset_time,
                pp.x,
                pp.y,
                pp.z,
                pp.reflectivity,
                pp.tag,
                pp.line,
            ), f"Livox point mismatch on {name}"

    with _enable_v3_native(monkeypatch):
        r_livox_bytes = pack_livox_custom_points(xyzi, relative_times_s=rel_t_f64, rings=rings)
    with _disable_v3_native(monkeypatch):
        p_livox_bytes = pack_livox_custom_points(xyzi, relative_times_s=rel_t_f64, rings=rings)
    assert r_livox_bytes == p_livox_bytes

    # 3. SimEndpointDriverModule._pointcloud_from_ros_like strided unpack parity.
    xyzi_with_nan = xyzi.copy()
    xyzi_with_nan[5, 1] = np.nan
    xyzi_with_nan[17, 2] = np.inf
    xyzi_with_nan[42, 0] = -np.inf
    pc2_24 = pack_pointcloud2_bytes(xyzi_with_nan, relative_times_s=rel_t_f32, rings=rings)

    # Non-contiguous reordered offsets (step=28: z@16, x@4, y@20).
    reordered = bytearray(n * 28)
    for i in range(n):
        base = i * 28
        struct.pack_into("<f", reordered, base + 4, float(xyzi_with_nan[i, 0]))
        struct.pack_into("<f", reordered, base + 20, float(xyzi_with_nan[i, 1]))
        struct.pack_into("<f", reordered, base + 16, float(xyzi_with_nan[i, 2]))

    unpack_msgs = [
        (
            "step16_xyzi",
            types.SimpleNamespace(
                header=types.SimpleNamespace(frame_id="odom"),
                width=n,
                height=1,
                point_step=16,
                data=xyzi_with_nan.tobytes(),
                fields=[],
            ),
        ),
        (
            "step24_pc2",
            types.SimpleNamespace(
                header=types.SimpleNamespace(frame_id="odom"),
                width=n,
                height=1,
                point_step=24,
                data=bytearray(pc2_24),
                fields=[
                    types.SimpleNamespace(name="x", offset=0),
                    types.SimpleNamespace(name="y", offset=4),
                    types.SimpleNamespace(name="z", offset=8),
                ],
            ),
        ),
        (
            "step28_reordered",
            types.SimpleNamespace(
                header=types.SimpleNamespace(frame_id="odom"),
                width=n,
                height=1,
                point_step=28,
                data=bytes(reordered),
                fields=[
                    types.SimpleNamespace(name="z", offset=16),
                    types.SimpleNamespace(name="x", offset=4),
                    types.SimpleNamespace(name="y", offset=20),
                ],
            ),
        ),
    ]
    mod_r = SimEndpointDriverModule()
    mod_p = SimEndpointDriverModule()
    for name, msg in unpack_msgs:
        with _enable_v3_native(monkeypatch):
            r_cloud = mod_r._pointcloud_from_ros_like(msg, default_frame="odom")
        with _disable_v3_native(monkeypatch):
            p_cloud = mod_p._pointcloud_from_ros_like(msg, default_frame="odom")
        assert r_cloud is not None and p_cloud is not None
        np.testing.assert_array_equal(r_cloud.points, p_cloud.points, err_msg=name)

    # Truncated buffer must record conversion error identically on both paths.
    bad_msg = types.SimpleNamespace(
        header=types.SimpleNamespace(frame_id="odom"),
        width=10,
        height=1,
        point_step=24,
        data=b"\x00" * 40,
        fields=[
            types.SimpleNamespace(name="x", offset=0),
            types.SimpleNamespace(name="y", offset=4),
            types.SimpleNamespace(name="z", offset=8),
        ],
    )
    with _enable_v3_native(monkeypatch):
        assert mod_r._pointcloud_from_ros_like(bad_msg, default_frame="odom") is None
    with _disable_v3_native(monkeypatch):
        assert mod_p._pointcloud_from_ros_like(bad_msg, default_frame="odom") is None
    assert mod_r._cloud_conversion_errors == 1
    assert mod_p._cloud_conversion_errors == 1


# Benchmark 20k-pt sim packers/unpacker and cloud_viewer ops (Rust vs Python fallback).
def test_benchmark_v3_viewer_and_sim_speedups(monkeypatch: pytest.MonkeyPatch) -> None:
    rng = np.random.default_rng(804)
    n_20k = 20_000
    xyzi_20k = rng.uniform(-30.0, 30.0, size=(n_20k, 4)).astype(np.float32)
    xyzi_20k[:, 3] = rng.uniform(0.0, 255.0, size=n_20k).astype(np.float32)
    rel_f32 = rng.uniform(0.0, 0.1, size=n_20k).astype(np.float32)
    rel_f64 = rel_f32.astype(np.float64)
    rings_20k = rng.integers(0, 4, size=n_20k, dtype=np.uint16)
    stamp = types.SimpleNamespace(sec=100, nanosec=500)

    def _median_ms(fn, runs: int = 7) -> float:
        fn()  # warmup
        samples = []
        for _ in range(runs):
            t0 = time.perf_counter()
            fn()
            samples.append((time.perf_counter() - t0) * 1000.0)
        return statistics.median(samples)

    with _enable_v3_native(monkeypatch):
        r_pc2_ms = _median_ms(
            lambda: make_pointcloud2(
                points_xyzi=xyzi_20k,
                stamp=stamp,
                frame_id="lidar",
                pointcloud_cls=_FakePointCloud2Msg,
                pointfield_cls=_FakePointField,
                relative_times_s=rel_f32,
                rings=rings_20k,
            )
        )
        r_livox_bin_ms = _median_ms(
            lambda: pack_livox_custom_points(xyzi_20k, relative_times_s=rel_f64, rings=rings_20k)
        )
        r_livox_msg_ms = _median_ms(
            lambda: make_livox_custom_msg(
                points_xyzi=xyzi_20k,
                stamp=stamp,
                frame_id="livox",
                custom_msg_cls=_FakeLivoxMsg,
                custom_point_cls=_FakeLivoxPoint,
                relative_times_s=rel_f64,
                rings=rings_20k,
            ),
            runs=5,
        )
    with _disable_v3_native(monkeypatch):
        p_pc2_ms = _median_ms(
            lambda: make_pointcloud2(
                points_xyzi=xyzi_20k,
                stamp=stamp,
                frame_id="lidar",
                pointcloud_cls=_FakePointCloud2Msg,
                pointfield_cls=_FakePointField,
                relative_times_s=rel_f32,
                rings=rings_20k,
            ),
            runs=5,
        )
        p_livox_bin_ms = _median_ms(
            lambda: pack_livox_custom_points(xyzi_20k, relative_times_s=rel_f64, rings=rings_20k),
            runs=3,
        )
        p_livox_msg_ms = _median_ms(
            lambda: make_livox_custom_msg(
                points_xyzi=xyzi_20k,
                stamp=stamp,
                frame_id="livox",
                custom_msg_cls=_FakeLivoxMsg,
                custom_point_cls=_FakeLivoxPoint,
                relative_times_s=rel_f64,
                rings=rings_20k,
            ),
            runs=3,
        )

    # 20k-pt strided unpack (point_step=24).
    raw_24 = pack_pointcloud2_bytes(xyzi_20k, relative_times_s=rel_f32, rings=rings_20k)
    msg_24 = types.SimpleNamespace(
        header=types.SimpleNamespace(frame_id="odom"),
        width=n_20k,
        height=1,
        point_step=24,
        data=raw_24,
        fields=[
            types.SimpleNamespace(name="x", offset=0),
            types.SimpleNamespace(name="y", offset=4),
            types.SimpleNamespace(name="z", offset=8),
        ],
    )
    ep = SimEndpointDriverModule()
    with _enable_v3_native(monkeypatch):
        r_unpack_ms = _median_ms(lambda: ep._pointcloud_from_ros_like(msg_24, default_frame="odom"))
    with _disable_v3_native(monkeypatch):
        p_unpack_ms = _median_ms(lambda: ep._pointcloud_from_ros_like(msg_24, default_frame="odom"), runs=5)

    # cloud_viewer ops: 513x513 min-Z, 513x513 occupancy, 60k semantic colors.
    z_grid = rng.uniform(-5.0, 15.0, size=(513, 513)).astype(np.float32)
    z_grid[rng.random((513, 513)) < 0.1] = np.nan
    occ_grid = np.array([-1, 0, 100], dtype=np.float32)[rng.integers(0, 3, size=(513, 513))]
    occ_layer, occ_frame = _occ_layer_and_frame(occ_grid)
    sem_labels = rng.integers(0, 65536, size=60_000, dtype=np.int32)
    sem_info = {
        "labels": sem_labels,
        "palette": {1: {"color": "#112233"}, 2: {"color": "#445566"}, 7: {"color": "#778899"}},
    }

    with _enable_v3_native(monkeypatch):
        r_minz_ms = _median_ms(lambda: _downsample_min_observed_z(z_grid, 2))
        r_occ_ms = _median_ms(lambda: _occupancy_grid_contract(occ_layer, occ_frame))
        r_sem_ms = _median_ms(lambda: _semantic_colors(sem_info))
    with _disable_v3_native(monkeypatch):
        p_minz_ms = _median_ms(lambda: _downsample_min_observed_z(z_grid, 2))
        p_occ_ms = _median_ms(lambda: _occupancy_grid_contract(occ_layer, occ_frame))
        p_sem_ms = _median_ms(lambda: _semantic_colors(sem_info))

    print(
        f"\n[v3 bench] 20k make_pointcloud2: py={p_pc2_ms:.3f}ms vs rust={r_pc2_ms:.3f}ms ({p_pc2_ms / max(r_pc2_ms, 1e-6):.1f}x) | "
        f"20k livox_pack_bytes: py={p_livox_bin_ms:.3f}ms vs rust={r_livox_bin_ms:.3f}ms ({p_livox_bin_ms / max(r_livox_bin_ms, 1e-6):.1f}x) | "
        f"20k make_livox_custom_msg: py={p_livox_msg_ms:.3f}ms vs rust={r_livox_msg_ms:.3f}ms ({p_livox_msg_ms / max(r_livox_msg_ms, 1e-6):.1f}x) | "
        f"20k strided_unpack: py={p_unpack_ms:.3f}ms vs rust={r_unpack_ms:.3f}ms ({p_unpack_ms / max(r_unpack_ms, 1e-6):.1f}x) | "
        f"513x513 min_z: py={p_minz_ms:.3f}ms vs rust={r_minz_ms:.3f}ms ({p_minz_ms / max(r_minz_ms, 1e-6):.1f}x) | "
        f"513x513 occupancy: py={p_occ_ms:.3f}ms vs rust={r_occ_ms:.3f}ms ({p_occ_ms / max(r_occ_ms, 1e-6):.1f}x) | "
        f"60k semantic_colors: py={p_sem_ms:.3f}ms vs rust={r_sem_ms:.3f}ms ({p_sem_ms / max(r_sem_ms, 1e-6):.1f}x)"
    )

    assert r_pc2_ms < p_pc2_ms
    assert r_livox_bin_ms < p_livox_bin_ms
    assert r_livox_msg_ms < p_livox_msg_ms
    assert r_unpack_ms < p_unpack_ms
    assert r_minz_ms < p_minz_ms
    assert r_occ_ms < p_occ_ms
    assert r_sem_ms < p_sem_ms

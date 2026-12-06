"""Accumulated point-cloud cache for the browser map viewer."""

from __future__ import annotations

import ctypes
import logging
import os
import threading
import weakref
from functools import lru_cache

from runtime.msgs.numpy_compat import np
from runtime.utils.binary_codec import load_pointcloud_codec_cdll

logger = logging.getLogger(__name__)


def _env_float(name: str, default: float) -> float:
    try:
        return float(os.environ.get(name, default))
    except (TypeError, ValueError):
        return default


_VOXEL_KEY_BIAS = 1 << 20
_VOXEL_AXIS_MASK = (1 << 21) - 1
_VOXEL_MIN_COORD = -_VOXEL_KEY_BIAS
_VOXEL_MAX_COORD = _VOXEL_KEY_BIAS - 1

_INGEST_REPLACE = 0
_INGEST_MERGE = 1
_INGEST_MERGE_REPLACE_XY = 2
_INGEST_UPDATE_CLEAN = 3
_INGEST_RECORD_HITS = 4
_INGEST_PROMOTE_HITS = 5
_INGEST_PROMOTE_HITS_REPLACE_XY = 6


class _NativeSceneCacheLib:
    """ctypes binding for `LtCloudSceneCache` and voxel helpers in `lingtu_pointcloud_codec`."""

    def __init__(self, lib: ctypes.CDLL) -> None:
        self._lib = lib

        self.create = lib.lt_scene_cache_create
        self.create.argtypes = [
            ctypes.c_double,
            ctypes.c_uint32,
            ctypes.c_int32,
            ctypes.c_int32,
            ctypes.c_uint32,
        ]
        self.create.restype = ctypes.c_void_p

        self.destroy = lib.lt_scene_cache_destroy
        self.destroy.argtypes = [ctypes.c_void_p]
        self.destroy.restype = None

        self.clear = lib.lt_scene_cache_clear
        self.clear.argtypes = [ctypes.c_void_p]
        self.clear.restype = ctypes.c_int

        self.configure = lib.lt_scene_cache_configure
        self.configure.argtypes = [
            ctypes.c_void_p,
            ctypes.c_double,
            ctypes.c_uint32,
            ctypes.c_int32,
            ctypes.c_int32,
            ctypes.c_uint32,
        ]
        self.configure.restype = ctypes.c_int

        self.point_count = lib.lt_scene_cache_point_count
        self.point_count.argtypes = [ctypes.c_void_p]
        self.point_count.restype = ctypes.c_uint32

        self.ingest = lib.lt_scene_cache_ingest
        self.ingest.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.POINTER(ctypes.c_uint32),
        ]
        self.ingest.restype = ctypes.c_int

        self.points = lib.lt_scene_cache_points
        self.points.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.POINTER(ctypes.c_uint32),
        ]
        self.points.restype = ctypes.c_int

        self.keys_and_stale = lib.lt_scene_cache_keys_and_stale
        self.keys_and_stale.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.POINTER(ctypes.c_uint32),
        ]
        self.keys_and_stale.restype = ctypes.c_int

        self.hits_snapshot = lib.lt_scene_cache_hits_snapshot
        self.hits_snapshot.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.POINTER(ctypes.c_uint32),
        ]
        self.hits_snapshot.restype = ctypes.c_int

        self.voxel_downsample_f32 = lib.lt_voxel_downsample_f32
        self.voxel_downsample_f32.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_double,
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.POINTER(ctypes.c_uint32),
        ]
        self.voxel_downsample_f32.restype = ctypes.c_int

        self.voxel_downsample_f64 = lib.lt_voxel_downsample_f64
        self.voxel_downsample_f64.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_double,
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.POINTER(ctypes.c_uint32),
        ]
        self.voxel_downsample_f64.restype = ctypes.c_int

        self.pack_keys_f32 = lib.lt_pack_voxel_keys_f32
        self.pack_keys_f32.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_double,
            ctypes.c_uint8,
            ctypes.c_void_p,
        ]
        self.pack_keys_f32.restype = ctypes.c_int

        self.pack_keys_f64 = lib.lt_pack_voxel_keys_f64
        self.pack_keys_f64.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_double,
            ctypes.c_uint8,
            ctypes.c_void_p,
        ]
        self.pack_keys_f64.restype = ctypes.c_int


@lru_cache(maxsize=1)
def _load_native_scene_lib() -> _NativeSceneCacheLib | None:
    lib = load_pointcloud_codec_cdll()
    if lib is None or getattr(lib, "lt_scene_cache_create", None) is None:
        return None
    try:
        return _NativeSceneCacheLib(lib)
    except AttributeError:
        return None


def scene_cache_backend() -> str:
    """Return active scene cache implementation (`'rust'` or `'numpy'`)."""
    return "rust" if _load_native_scene_lib() is not None else "numpy"


def _pack_int_xyz_checked(keys_i32: np.ndarray) -> np.ndarray | None:
    """Pack (N, 3) integer voxel coords into non-negative int64 keys, or None on overflow."""
    if len(keys_i32) == 0:
        return np.empty((0,), dtype=np.int64)
    if int(keys_i32.min()) < _VOXEL_MIN_COORD or int(keys_i32.max()) > _VOXEL_MAX_COORD:
        return None
    x = keys_i32[:, 0].astype(np.int64) + _VOXEL_KEY_BIAS
    y = keys_i32[:, 1].astype(np.int64) + _VOXEL_KEY_BIAS
    z = keys_i32[:, 2].astype(np.int64) + _VOXEL_KEY_BIAS
    return (x << 42) | (y << 21) | z


class CloudSceneCache:
    """Owns the browser's transient point-cloud scene cache."""

    def __init__(self) -> None:
        self._map_cloud_lock = threading.Lock()
        self._map_cloud_count = 0
        self._map_voxel_size_val = max(0.02, _env_float("LINGTU_MAP_VIEWER_VOXEL_SIZE", 0.15))
        self._inv_map_voxel_size = 1.0 / self._map_voxel_size_val
        self._map_viewer_max_points_val = max(
            1,
            int(os.environ.get("LINGTU_MAP_VIEWER_MAX_CACHE_POINTS", "120000")),
        )
        self._voxel_min_hits_val = int(os.environ.get("LINGTU_MAP_MIN_HITS", "3"))
        self._voxel_key_offset = _VOXEL_KEY_BIAS
        self._map_viewer_stale_grace_val = max(
            1,
            int(os.environ.get("LINGTU_MAP_VIEWER_STALE_GRACE", "3")),
        )
        self._map_viewer_max_stale_drops_val = max(
            1,
            int(os.environ.get("LINGTU_MAP_VIEWER_MAX_STALE_DROPS", "4096")),
        )
        self._last_map_scene_ts = 0.0

        # Pure-Python fallback state (unused on the Rust hot path).
        self._py_map_points: np.ndarray | None = None
        self._map_keys: np.ndarray = np.empty((0,), dtype=np.int64)
        self._map_stale: np.ndarray = np.empty((0,), dtype=np.int32)
        self._sorted_keys: np.ndarray | None = None
        self._hit_keys: np.ndarray = np.empty((0,), dtype=np.int64)
        self._hit_counts: np.ndarray = np.empty((0,), dtype=np.int32)

        # Native Rust handle state.
        self._native_lib: _NativeSceneCacheLib | None = _load_native_scene_lib()
        self._native_handle: int | None = None
        self._native_finalizer: weakref.finalize | None = None
        self._has_points_array = False
        self._native_count = 0
        self._cached_points: np.ndarray | None = None

        if self._native_lib is not None:
            handle = self._native_lib.create(
                ctypes.c_double(self._map_voxel_size_val),
                ctypes.c_uint32(self._map_viewer_max_points_val),
                ctypes.c_int32(self._voxel_min_hits_val),
                ctypes.c_int32(self._map_viewer_stale_grace_val),
                ctypes.c_uint32(self._map_viewer_max_stale_drops_val),
            )
            if handle:
                self._native_handle = int(handle)
                self._native_finalizer = weakref.finalize(
                    self,
                    self._native_lib.destroy,
                    ctypes.c_void_p(self._native_handle),
                )
            else:
                self._native_lib = None

    @property
    def is_native(self) -> bool:
        return self._native_handle is not None and self._native_lib is not None

    def _sync_native_config(self) -> None:
        if self._native_handle is not None and self._native_lib is not None:
            self._native_lib.configure(
                ctypes.c_void_p(self._native_handle),
                ctypes.c_double(self._map_voxel_size_val),
                ctypes.c_uint32(self._map_viewer_max_points_val),
                ctypes.c_int32(self._voxel_min_hits_val),
                ctypes.c_int32(self._map_viewer_stale_grace_val),
                ctypes.c_uint32(self._map_viewer_max_stale_drops_val),
            )

    @property
    def _map_voxel_size(self) -> float:
        return self._map_voxel_size_val

    @_map_voxel_size.setter
    def _map_voxel_size(self, value: float) -> None:
        self.set_voxel_size(value)

    @property
    def _map_viewer_max_points(self) -> int:
        return self._map_viewer_max_points_val

    @_map_viewer_max_points.setter
    def _map_viewer_max_points(self, value: int) -> None:
        self._map_viewer_max_points_val = max(1, int(value))
        self._sync_native_config()

    @property
    def _voxel_min_hits(self) -> int:
        return self._voxel_min_hits_val

    @_voxel_min_hits.setter
    def _voxel_min_hits(self, value: int) -> None:
        self._voxel_min_hits_val = int(value)
        self._sync_native_config()

    @property
    def _map_viewer_stale_grace(self) -> int:
        return self._map_viewer_stale_grace_val

    @_map_viewer_stale_grace.setter
    def _map_viewer_stale_grace(self, value: int) -> None:
        self._map_viewer_stale_grace_val = max(1, int(value))
        self._sync_native_config()

    @property
    def _map_viewer_max_stale_drops(self) -> int:
        return self._map_viewer_max_stale_drops_val

    @_map_viewer_max_stale_drops.setter
    def _map_viewer_max_stale_drops(self, value: int) -> None:
        self._map_viewer_max_stale_drops_val = max(1, int(value))
        self._sync_native_config()

    def _fetch_native_points(self) -> np.ndarray:
        assert self._native_handle is not None and self._native_lib is not None
        n = int(self._native_lib.point_count(ctypes.c_void_p(self._native_handle)))
        self._native_count = n
        if n == 0:
            return np.empty((0, 3), dtype=np.float32)
        out = np.empty((n, 3), dtype=np.float32)
        actual = ctypes.c_uint32(0)
        rc = self._native_lib.points(
            ctypes.c_void_p(self._native_handle),
            ctypes.c_void_p(out.ctypes.data),
            ctypes.c_uint32(n),
            ctypes.byref(actual),
        )
        if rc != 0:
            raise RuntimeError(f"lt_scene_cache_points failed: {rc}")
        return out[: int(actual.value)]

    @property
    def _map_points(self) -> np.ndarray | None:
        if self._native_handle is not None and self._native_lib is not None:
            if not self._has_points_array:
                return None
            if self._cached_points is None:
                self._cached_points = self._fetch_native_points()
            return self._cached_points
        return self._py_map_points

    @_map_points.setter
    def _map_points(self, value: np.ndarray | None) -> None:
        if self._native_handle is not None and self._native_lib is not None:
            if value is None:
                self._native_lib.ingest(
                    ctypes.c_void_p(self._native_handle),
                    ctypes.c_void_p(0),
                    ctypes.c_uint32(0),
                    ctypes.c_uint32(_INGEST_REPLACE),
                    None,
                )
                self._has_points_array = False
                self._native_count = 0
                self._cached_points = None
            else:
                self.replace_points(value)
            return
        self._py_map_points = value

    def _native_keys_and_stale(self) -> tuple[np.ndarray, np.ndarray]:
        assert self._native_handle is not None and self._native_lib is not None
        n = int(self._native_lib.point_count(ctypes.c_void_p(self._native_handle)))
        if n == 0:
            return np.empty((0,), dtype=np.int64), np.empty((0,), dtype=np.int32)
        keys = np.empty((n,), dtype=np.int64)
        stale = np.empty((n,), dtype=np.int32)
        actual = ctypes.c_uint32(0)
        rc = self._native_lib.keys_and_stale(
            ctypes.c_void_p(self._native_handle),
            ctypes.c_void_p(keys.ctypes.data),
            ctypes.c_void_p(stale.ctypes.data),
            ctypes.c_uint32(n),
            ctypes.byref(actual),
        )
        if rc != 0:
            raise RuntimeError(f"lt_scene_cache_keys_and_stale failed: {rc}")
        k = int(actual.value)
        return keys[:k], stale[:k]

    @property
    def _map_point_keys(self) -> set[int]:
        if self._native_handle is not None and self._native_lib is not None:
            keys, _ = self._native_keys_and_stale()
            return set(keys.tolist()) if len(keys) > 0 else set()
        if len(self._map_keys) == 0:
            return set()
        if self._sorted_keys is None:
            self._sorted_keys = np.unique(self._map_keys)
        return set(self._sorted_keys.tolist())

    @property
    def _map_point_stale_counts(self) -> dict[int, int]:
        if self._native_handle is not None and self._native_lib is not None:
            keys, stale = self._native_keys_and_stale()
            if len(stale) == 0:
                return {}
            active = np.flatnonzero(stale > 0)
            if len(active) == 0:
                return {}
            return dict(zip(keys[active].tolist(), stale[active].tolist()))
        if len(self._map_stale) == 0:
            return {}
        active = np.flatnonzero(self._map_stale > 0)
        if len(active) == 0:
            return {}
        return dict(zip(self._map_keys[active].tolist(), self._map_stale[active].tolist()))

    @property
    def _voxel_hits(self) -> dict[int, int]:
        if self._native_handle is not None and self._native_lib is not None:
            needed = ctypes.c_uint32(0)
            self._native_lib.hits_snapshot(
                ctypes.c_void_p(self._native_handle),
                ctypes.c_void_p(0),
                ctypes.c_void_p(0),
                ctypes.c_uint32(0),
                ctypes.byref(needed),
            )
            n = int(needed.value)
            if n == 0:
                return {}
            keys = np.empty((n,), dtype=np.int64)
            counts = np.empty((n,), dtype=np.int32)
            actual = ctypes.c_uint32(0)
            rc = self._native_lib.hits_snapshot(
                ctypes.c_void_p(self._native_handle),
                ctypes.c_void_p(keys.ctypes.data),
                ctypes.c_void_p(counts.ctypes.data),
                ctypes.c_uint32(n),
                ctypes.byref(actual),
            )
            if rc != 0:
                raise RuntimeError(f"lt_scene_cache_hits_snapshot failed: {rc}")
            k = int(actual.value)
            return dict(zip(keys[:k].tolist(), counts[:k].tolist()))
        if len(self._hit_keys) == 0:
            return {}
        return dict(zip(self._hit_keys.tolist(), self._hit_counts.tolist()))

    def set_voxel_size(self, value: float) -> None:
        self._map_voxel_size_val = max(0.02, float(value))
        self._inv_map_voxel_size = 1.0 / self._map_voxel_size_val
        if self._native_handle is not None and self._native_lib is not None:
            self._sync_native_config()
            return
        if self._py_map_points is not None and len(self._py_map_points) > 0:
            self._map_keys = self.pack_voxel_keys(self._py_map_points)
            self._sorted_keys = None

    def record_frame(self) -> int:
        self._map_cloud_count += 1
        return self._map_cloud_count

    def frames_seen(self) -> int:
        return self._map_cloud_count

    def has_points_unlocked(self) -> bool:
        if self._native_handle is not None and self._native_lib is not None:
            return self._has_points_array
        return self._py_map_points is not None

    def point_count_unlocked(self) -> int:
        if self._native_handle is not None and self._native_lib is not None:
            return self._native_count if self._has_points_array else 0
        return len(self._py_map_points) if self._py_map_points is not None else 0

    def has_points(self) -> bool:
        with self._map_cloud_lock:
            return self.has_points_unlocked()

    def point_count(self) -> int:
        with self._map_cloud_lock:
            return self.point_count_unlocked()

    def snapshot_points(self) -> np.ndarray | None:
        with self._map_cloud_lock:
            if self._native_handle is not None and self._native_lib is not None:
                if not self._has_points_array:
                    return None
                if self._cached_points is not None:
                    return self._cached_points.copy()
                return self._fetch_native_points()
            return None if self._py_map_points is None else np.array(self._py_map_points, dtype=np.float32, copy=True)

    def clear(self) -> None:
        with self._map_cloud_lock:
            self._map_cloud_count = 0
            if self._native_handle is not None and self._native_lib is not None:
                self._native_lib.clear(ctypes.c_void_p(self._native_handle))
                self._has_points_array = False
                self._native_count = 0
                self._cached_points = None
                return
            self._py_map_points = None
            self._map_keys = np.empty((0,), dtype=np.int64)
            self._map_stale = np.empty((0,), dtype=np.int32)
            self._sorted_keys = None
            self._hit_keys = np.empty((0,), dtype=np.int64)
            self._hit_counts = np.empty((0,), dtype=np.int32)

    @staticmethod
    def voxel_downsample_with_indices(
        pts: np.ndarray,
        voxel: float,
    ) -> tuple[np.ndarray, np.ndarray]:
        n = len(pts)
        if n == 0:
            return pts, np.empty((0,), dtype=np.int64)

        lib = _load_native_scene_lib()
        if lib is not None and voxel > 0.0:
            is_3col = pts.ndim == 2 and pts.shape[1] == 3
            if pts.dtype == np.float32:
                arr = np.ascontiguousarray(pts[:, :3], dtype=np.float32)
                out_idx = np.empty((n,), dtype=np.int64)
                out_xyz = np.empty((n, 3), dtype=np.float32) if is_3col else None
                out_cnt = ctypes.c_uint32(0)
                rc = lib.voxel_downsample_f32(
                    ctypes.c_void_p(arr.ctypes.data),
                    ctypes.c_uint32(n),
                    ctypes.c_double(float(voxel)),
                    ctypes.c_void_p(0 if out_xyz is None else out_xyz.ctypes.data),
                    ctypes.c_void_p(out_idx.ctypes.data),
                    ctypes.c_uint32(n),
                    ctypes.byref(out_cnt),
                )
                if rc == 0:
                    k = int(out_cnt.value)
                    idx = out_idx[:k]
                    return (out_xyz[:k] if out_xyz is not None else pts[idx]), idx
            elif pts.dtype == np.float64:
                arr64 = np.ascontiguousarray(pts[:, :3], dtype=np.float64)
                out_idx = np.empty((n,), dtype=np.int64)
                out_xyz64 = np.empty((n, 3), dtype=np.float64) if is_3col else None
                out_cnt = ctypes.c_uint32(0)
                rc = lib.voxel_downsample_f64(
                    ctypes.c_void_p(arr64.ctypes.data),
                    ctypes.c_uint32(n),
                    ctypes.c_double(float(voxel)),
                    ctypes.c_void_p(0 if out_xyz64 is None else out_xyz64.ctypes.data),
                    ctypes.c_void_p(out_idx.ctypes.data),
                    ctypes.c_uint32(n),
                    ctypes.byref(out_cnt),
                )
                if rc == 0:
                    k = int(out_cnt.value)
                    idx = out_idx[:k]
                    return (out_xyz64[:k] if out_xyz64 is not None else pts[idx]), idx

        keys = (pts[:, :3] / voxel).astype(np.int32)
        packed = _pack_int_xyz_checked(keys)
        if packed is not None:
            _, indices = np.unique(packed, return_index=True)
        else:
            _, indices = np.unique(keys, axis=0, return_index=True)
        indices = np.sort(indices).astype(np.int64, copy=False)
        return pts[indices], indices

    @staticmethod
    def voxel_downsample(pts: np.ndarray, voxel: float) -> np.ndarray:
        sampled, _ = CloudSceneCache.voxel_downsample_with_indices(pts, voxel)
        return sampled

    def _quantize_bounded(self, coords: np.ndarray) -> np.ndarray:
        scaled = coords * self._inv_map_voxel_size
        lo = float(-self._voxel_key_offset)
        hi = float(self._voxel_key_offset - 1)
        if lo <= float(scaled.min()) and float(scaled.max()) <= hi:
            return scaled.astype(np.int64) + self._voxel_key_offset
        clamped = np.clip(np.nan_to_num(scaled, nan=0.0, posinf=hi, neginf=lo), lo, hi)
        return clamped.astype(np.int64) + self._voxel_key_offset

    def pack_voxel_keys(self, pts_xyz: np.ndarray) -> np.ndarray:
        n = len(pts_xyz)
        if n == 0:
            return np.empty((0,), dtype=np.int64)
        lib = self._native_lib or _load_native_scene_lib()
        if lib is not None:
            out = np.empty((n,), dtype=np.int64)
            if pts_xyz.dtype == np.float32:
                src = np.ascontiguousarray(pts_xyz[:, :3], dtype=np.float32)
                if lib.pack_keys_f32(
                    ctypes.c_void_p(src.ctypes.data),
                    ctypes.c_uint32(n),
                    ctypes.c_double(self._inv_map_voxel_size),
                    ctypes.c_uint8(0),
                    ctypes.c_void_p(out.ctypes.data),
                ) == 0:
                    return out
            else:
                src64 = np.ascontiguousarray(pts_xyz[:, :3], dtype=np.float64)
                if lib.pack_keys_f64(
                    ctypes.c_void_p(src64.ctypes.data),
                    ctypes.c_uint32(n),
                    ctypes.c_double(self._inv_map_voxel_size),
                    ctypes.c_uint8(0),
                    ctypes.c_void_p(out.ctypes.data),
                ) == 0:
                    return out
        k = self._quantize_bounded(pts_xyz[:, :3])
        return (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]

    def pack_xy_voxel_keys(self, pts_xyz: np.ndarray) -> np.ndarray:
        n = len(pts_xyz)
        if n == 0:
            return np.empty((0,), dtype=np.int64)
        lib = self._native_lib or _load_native_scene_lib()
        if lib is not None:
            out = np.empty((n,), dtype=np.int64)
            if pts_xyz.dtype == np.float32:
                src = np.ascontiguousarray(pts_xyz[:, :2], dtype=np.float32)
                if lib.pack_keys_f32(
                    ctypes.c_void_p(src.ctypes.data),
                    ctypes.c_uint32(n),
                    ctypes.c_double(self._inv_map_voxel_size),
                    ctypes.c_uint8(1),
                    ctypes.c_void_p(out.ctypes.data),
                ) == 0:
                    return out
            else:
                src64 = np.ascontiguousarray(pts_xyz[:, :2], dtype=np.float64)
                if lib.pack_keys_f64(
                    ctypes.c_void_p(src64.ctypes.data),
                    ctypes.c_uint32(n),
                    ctypes.c_double(self._inv_map_voxel_size),
                    ctypes.c_uint8(1),
                    ctypes.c_void_p(out.ctypes.data),
                ) == 0:
                    return out
        k = self._quantize_bounded(pts_xyz[:, :2])
        return (k[:, 0] << 21) | k[:, 1]

    def _native_ingest(self, pts_xyz: np.ndarray, mode: int) -> int:
        assert self._native_handle is not None and self._native_lib is not None
        if len(pts_xyz) == 0:
            arr = None
        elif (
            pts_xyz.ndim == 2
            and pts_xyz.shape[1] == 3
            and pts_xyz.dtype == np.float32
            and pts_xyz.flags.c_contiguous
        ):
            arr = pts_xyz
        else:
            arr = np.ascontiguousarray(pts_xyz[:, :3], dtype=np.float32)
        ptr = 0 if arr is None else arr.ctypes.data
        cnt = 0 if arr is None else int(arr.shape[0])
        out_cnt = ctypes.c_uint32(0)
        rc = self._native_lib.ingest(
            ctypes.c_void_p(self._native_handle),
            ctypes.c_void_p(ptr),
            ctypes.c_uint32(cnt),
            ctypes.c_uint32(mode),
            ctypes.byref(out_cnt),
        )
        if rc != 0:
            raise RuntimeError(f"lt_scene_cache_ingest failed: {rc}")
        self._native_count = int(out_cnt.value)
        return self._native_count

    def replace_points(self, pts_xyz: np.ndarray) -> None:
        if self._native_handle is not None and self._native_lib is not None:
            if pts_xyz is None:
                self._native_ingest(np.empty((0, 3), dtype=np.float32), _INGEST_REPLACE)
                self._has_points_array = False
            else:
                self._native_ingest(pts_xyz, _INGEST_REPLACE)
                self._has_points_array = True
            self._cached_points = None
            return

        pts_xyz = self._limit_points(pts_xyz)
        self._py_map_points = pts_xyz
        if pts_xyz is None or len(pts_xyz) == 0:
            self._map_keys = np.empty((0,), dtype=np.int64)
            self._map_stale = np.empty((0,), dtype=np.int32)
            self._sorted_keys = np.empty((0,), dtype=np.int64)
            return
        self._map_keys = self.pack_voxel_keys(pts_xyz)
        self._map_stale = np.zeros(len(pts_xyz), dtype=np.int32)
        self._sorted_keys = None

    def _ensure_sorted_keys(self) -> np.ndarray:
        if self._sorted_keys is None:
            if len(self._map_keys) == 0 and self._py_map_points is not None and len(self._py_map_points) > 0:
                self._map_keys = self.pack_voxel_keys(self._py_map_points)
                self._map_stale = np.zeros(len(self._py_map_points), dtype=np.int32)
            self._sorted_keys = np.unique(self._map_keys) if len(self._map_keys) > 0 else np.empty((0,), dtype=np.int64)
        return self._sorted_keys

    def _update_clean_prepared(
        self,
        pts_xyz: np.ndarray,
        u_new_keys: np.ndarray,
        u_new_idx: np.ndarray,
    ) -> None:
        if self._py_map_points is None or len(self._py_map_points) == 0 or len(u_new_keys) == 0:
            return
        if len(self._map_keys) != len(self._py_map_points):
            self._map_keys = self.pack_voxel_keys(self._py_map_points)
            self._map_stale = np.zeros(len(self._py_map_points), dtype=np.int32)

        old_keys = self._map_keys
        pos = np.minimum(np.searchsorted(u_new_keys, old_keys), len(u_new_keys) - 1)
        matched = u_new_keys[pos] == old_keys

        if matched.any():
            self._py_map_points[matched] = pts_xyz[u_new_idx[pos[matched]]]
            self._map_stale[matched] = 0

        unmatched_idx = np.flatnonzero(~matched)
        if len(unmatched_idx) == 0:
            return

        # u_new_keys is sorted and non-negative, so (u_new_keys >> 21) is already sorted.
        xy_sorted = u_new_keys >> 21
        if len(xy_sorted) > 1:
            u_new_xy = xy_sorted[np.concatenate(([True], xy_sorted[1:] != xy_sorted[:-1]))]
        else:
            u_new_xy = xy_sorted

        old_xy = old_keys[unmatched_idx] >> 21
        xy_pos = np.minimum(np.searchsorted(u_new_xy, old_xy), len(u_new_xy) - 1)
        in_new_xy = u_new_xy[xy_pos] == old_xy

        stale_idx = unmatched_idx[in_new_xy]
        if len(stale_idx) == 0:
            return

        self._map_stale[stale_idx] += 1
        remove_idx = stale_idx[self._map_stale[stale_idx] >= self._map_viewer_stale_grace_val]
        if len(remove_idx) == 0:
            return
        if len(remove_idx) > self._map_viewer_max_stale_drops_val:
            remove_idx = remove_idx[: self._map_viewer_max_stale_drops_val]

        keep = np.ones(len(self._py_map_points), dtype=bool)
        keep[remove_idx] = False
        self._py_map_points = self._py_map_points[keep]
        self._map_keys = self._map_keys[keep]
        self._map_stale = self._map_stale[keep]
        self._sorted_keys = None

    def update_clean_points(self, pts_xyz: np.ndarray) -> None:
        if pts_xyz is None or len(pts_xyz) == 0:
            return
        if self._native_handle is not None and self._native_lib is not None:
            if not self._has_points_array or self._native_count == 0:
                return
            self._native_ingest(pts_xyz, _INGEST_UPDATE_CLEAN)
            self._cached_points = None
            return

        if self._py_map_points is None or len(self._py_map_points) == 0:
            return
        new_keys = self.pack_voxel_keys(pts_xyz)
        u_new_keys, u_new_idx = np.unique(new_keys, return_index=True)
        self._update_clean_prepared(pts_xyz, u_new_keys, u_new_idx)

    def merge_points(
        self,
        pts_xyz: np.ndarray,
        *,
        replace_xy_columns: bool = False,
    ) -> None:
        if pts_xyz is None or len(pts_xyz) == 0:
            return
        if self._native_handle is not None and self._native_lib is not None:
            mode = _INGEST_MERGE_REPLACE_XY if replace_xy_columns else _INGEST_MERGE
            self._native_ingest(pts_xyz, mode)
            self._has_points_array = True
            self._cached_points = None
            return

        if self._py_map_points is None or len(self._py_map_points) == 0:
            self.replace_points(pts_xyz)
            return

        pts_f32 = np.ascontiguousarray(pts_xyz[:, :3], dtype=np.float32)
        keys = self.pack_voxel_keys(pts_f32)
        u_new_keys, u_new_idx = np.unique(keys, return_index=True)

        if replace_xy_columns:
            self._update_clean_prepared(pts_f32, u_new_keys, u_new_idx)

        sorted_keys = self._ensure_sorted_keys()
        if len(sorted_keys) == 0:
            is_new = np.ones(len(u_new_keys), dtype=bool)
        else:
            pos = np.minimum(np.searchsorted(sorted_keys, u_new_keys), len(sorted_keys) - 1)
            is_new = sorted_keys[pos] != u_new_keys

        if not is_new.any():
            return

        added_keys = u_new_keys[is_new]
        new_sel = u_new_idx[is_new]
        order = np.argsort(new_sel)
        new_sel_sorted = new_sel[order]
        new_pts = pts_f32[new_sel_sorted]
        added_keys_in_order = added_keys[order]

        self._py_map_points = np.concatenate([self._py_map_points, new_pts], axis=0)
        self._map_keys = np.concatenate([self._map_keys, added_keys_in_order], axis=0)
        self._map_stale = np.concatenate(
            [self._map_stale, np.zeros(len(new_pts), dtype=np.int32)],
            axis=0,
        )
        if len(self._py_map_points) > self._map_viewer_max_points_val:
            self._py_map_points = self._limit_points(self._py_map_points)
            self._map_keys = self.pack_voxel_keys(self._py_map_points)
            self._map_stale = np.zeros(len(self._py_map_points), dtype=np.int32)
            self._sorted_keys = None
        else:
            self._sorted_keys = np.sort(
                np.concatenate([sorted_keys, added_keys]),
                kind="mergesort",
            )

    def ingest_promoted(
        self,
        pts_xyz: np.ndarray,
        *,
        replace_xy_columns: bool = False,
    ) -> int:
        """Record voxel hits and promote points reaching `_voxel_min_hits` into the scene."""
        if pts_xyz is None or len(pts_xyz) == 0:
            return self.point_count()
        if self._native_handle is not None and self._native_lib is not None:
            mode = (
                _INGEST_PROMOTE_HITS_REPLACE_XY
                if replace_xy_columns
                else _INGEST_PROMOTE_HITS
            )
            cnt = self._native_ingest(pts_xyz, mode)
            if cnt > 0:
                self._has_points_array = True
            self._cached_points = None
            return cnt

        pts_f32 = np.ascontiguousarray(pts_xyz[:, :3], dtype=np.float32)
        keys = self.pack_voxel_keys(pts_f32)
        u_new_keys, u_new_idx = np.unique(keys, return_index=True)
        if replace_xy_columns and self._py_map_points is not None and len(self._py_map_points) > 0:
            self._update_clean_prepared(pts_f32, u_new_keys, u_new_idx)

        # Update hit table in Python fallback and select keys reaching min_hits.
        req_hits = max(1, self._voxel_min_hits_val)
        if len(self._hit_keys) == 0:
            self._hit_keys = u_new_keys
            self._hit_counts = np.ones(len(u_new_keys), dtype=np.int32)
            cur_hits = self._hit_counts
        else:
            pos = np.minimum(np.searchsorted(self._hit_keys, u_new_keys), len(self._hit_keys) - 1)
            matched = self._hit_keys[pos] == u_new_keys
            cur_hits = np.ones(len(u_new_keys), dtype=np.int32)
            if matched.any():
                self._hit_counts[pos[matched]] += 1
                cur_hits[matched] = self._hit_counts[pos[matched]]
            new_keys = u_new_keys[~matched]
            if len(new_keys) > 0:
                merged_keys = np.concatenate([self._hit_keys, new_keys])
                merged_counts = np.concatenate(
                    [self._hit_counts, np.ones(len(new_keys), dtype=np.int32)],
                )
                order = np.argsort(merged_keys, kind="mergesort")
                self._hit_keys = merged_keys[order]
                self._hit_counts = merged_counts[order]
        if len(self._hit_keys) > 200_000:
            keep = self._hit_counts >= 2
            self._hit_keys = self._hit_keys[keep]
            self._hit_counts = self._hit_counts[keep]

        eligible = cur_hits >= req_hits
        if not eligible.any():
            return len(self._py_map_points) if self._py_map_points is not None else 0

        cand_keys = u_new_keys[eligible]
        cand_idx = u_new_idx[eligible]
        sorted_keys = self._ensure_sorted_keys()
        if len(sorted_keys) == 0:
            is_new = np.ones(len(cand_keys), dtype=bool)
        else:
            pos = np.minimum(np.searchsorted(sorted_keys, cand_keys), len(sorted_keys) - 1)
            is_new = sorted_keys[pos] != cand_keys

        if is_new.any():
            added_keys = cand_keys[is_new]
            new_sel = cand_idx[is_new]
            order = np.argsort(new_sel)
            new_pts = pts_f32[new_sel[order]]
            added_keys_in_order = added_keys[order]
            if self._py_map_points is None or len(self._py_map_points) == 0:
                self._py_map_points = new_pts
                self._map_keys = added_keys_in_order
                self._map_stale = np.zeros(len(new_pts), dtype=np.int32)
            else:
                self._py_map_points = np.concatenate([self._py_map_points, new_pts], axis=0)
                self._map_keys = np.concatenate([self._map_keys, added_keys_in_order], axis=0)
                self._map_stale = np.concatenate(
                    [self._map_stale, np.zeros(len(new_pts), dtype=np.int32)],
                    axis=0,
                )
            if len(self._py_map_points) > self._map_viewer_max_points_val:
                self._py_map_points = self._limit_points(self._py_map_points)
                self._map_keys = self.pack_voxel_keys(self._py_map_points)
                self._map_stale = np.zeros(len(self._py_map_points), dtype=np.int32)
                self._sorted_keys = None
            else:
                self._sorted_keys = np.sort(
                    np.concatenate([sorted_keys, added_keys]),
                    kind="mergesort",
                )
        return len(self._py_map_points) if self._py_map_points is not None else 0

    def _limit_points(self, pts_xyz: np.ndarray) -> np.ndarray:
        if pts_xyz is None or len(pts_xyz) <= self._map_viewer_max_points_val:
            return pts_xyz

        scale = max(
            1.0,
            (len(pts_xyz) / self._map_viewer_max_points_val) ** (1.0 / 3.0),
        )
        voxel = self._map_voxel_size_val * scale
        limited = self.voxel_downsample(pts_xyz, voxel)
        for _ in range(6):
            if len(limited) <= self._map_viewer_max_points_val:
                return limited
            voxel *= 1.25
            limited = self.voxel_downsample(pts_xyz, voxel)

        indices = np.linspace(
            0,
            len(limited) - 1,
            self._map_viewer_max_points_val,
            dtype=np.int64,
        )
        return limited[indices]

    def record_hits(self, pts_xyz: np.ndarray) -> None:
        if pts_xyz is None or len(pts_xyz) == 0:
            return
        if self._native_handle is not None and self._native_lib is not None:
            self._native_ingest(pts_xyz, _INGEST_RECORD_HITS)
            return

        frame_keys = np.unique(self.pack_voxel_keys(pts_xyz))
        if len(frame_keys) == 0:
            return
        if len(self._hit_keys) == 0:
            self._hit_keys = frame_keys
            self._hit_counts = np.ones(len(frame_keys), dtype=np.int32)
        else:
            pos = np.minimum(np.searchsorted(self._hit_keys, frame_keys), len(self._hit_keys) - 1)
            matched = self._hit_keys[pos] == frame_keys
            if matched.any():
                self._hit_counts[pos[matched]] += 1
            new_keys = frame_keys[~matched]
            if len(new_keys) > 0:
                merged_keys = np.concatenate([self._hit_keys, new_keys])
                merged_counts = np.concatenate(
                    [self._hit_counts, np.ones(len(new_keys), dtype=np.int32)],
                )
                order = np.argsort(merged_keys, kind="mergesort")
                self._hit_keys = merged_keys[order]
                self._hit_counts = merged_counts[order]
        if len(self._hit_keys) <= 200_000:
            return
        before = len(self._hit_keys)
        keep = self._hit_counts >= 2
        self._hit_keys = self._hit_keys[keep]
        self._hit_counts = self._hit_counts[keep]
        logger.info(
            "voxel_hits GC: %d -> %d entries (dropped hit==1)",
            before,
            len(self._hit_keys),
        )

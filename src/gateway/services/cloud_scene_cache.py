"""Accumulated point-cloud cache for the browser map viewer."""

from __future__ import annotations

import logging
import os
import threading

from runtime.msgs.numpy_compat import np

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
        self._map_points: np.ndarray | None = None
        self._map_keys: np.ndarray | None = None
        self._map_stale: np.ndarray | None = None
        self._sorted_keys: np.ndarray | None = None
        self._map_cloud_lock = threading.Lock()
        self._map_cloud_count = 0
        self._map_voxel_size = max(0.02, _env_float("LINGTU_MAP_VIEWER_VOXEL_SIZE", 0.15))
        self._inv_map_voxel_size = 1.0 / self._map_voxel_size
        self._map_viewer_max_points = max(
            1,
            int(os.environ.get("LINGTU_MAP_VIEWER_MAX_CACHE_POINTS", "120000")),
        )
        self._hit_keys: np.ndarray | None = None
        self._hit_counts: np.ndarray | None = None
        self._voxel_min_hits = int(os.environ.get("LINGTU_MAP_MIN_HITS", "3"))
        self._voxel_key_offset = _VOXEL_KEY_BIAS
        self._map_viewer_stale_grace = max(
            1,
            int(os.environ.get("LINGTU_MAP_VIEWER_STALE_GRACE", "3")),
        )
        self._map_viewer_max_stale_drops = max(
            1,
            int(os.environ.get("LINGTU_MAP_VIEWER_MAX_STALE_DROPS", "4096")),
        )
        self._last_map_scene_ts = 0.0

    @property
    def _map_point_keys(self) -> set[int]:
        if self._map_keys is None or len(self._map_keys) == 0:
            return set()
        if self._sorted_keys is None:
            self._sorted_keys = np.unique(self._map_keys)
        return set(self._sorted_keys.tolist())

    @property
    def _map_point_stale_counts(self) -> dict[int, int]:
        if self._map_stale is None or len(self._map_stale) == 0 or self._map_keys is None:
            return {}
        active = np.flatnonzero(self._map_stale > 0)
        if len(active) == 0:
            return {}
        return dict(zip(self._map_keys[active].tolist(), self._map_stale[active].tolist()))

    @property
    def _voxel_hits(self) -> dict[int, int]:
        if self._hit_keys is None or len(self._hit_keys) == 0 or self._hit_counts is None:
            return {}
        return dict(zip(self._hit_keys.tolist(), self._hit_counts.tolist()))

    def set_voxel_size(self, value: float) -> None:
        self._map_voxel_size = max(0.02, float(value))
        self._inv_map_voxel_size = 1.0 / self._map_voxel_size
        if self._map_points is not None and len(self._map_points) > 0:
            self._map_keys = self.pack_voxel_keys(self._map_points)
            self._sorted_keys = None

    def record_frame(self) -> int:
        self._map_cloud_count += 1
        return self._map_cloud_count

    def frames_seen(self) -> int:
        return self._map_cloud_count

    def point_count(self) -> int:
        with self._map_cloud_lock:
            return len(self._map_points) if self._map_points is not None else 0

    def snapshot_points(self) -> np.ndarray | None:
        with self._map_cloud_lock:
            return None if self._map_points is None else np.asarray(self._map_points, dtype=np.float32).copy()

    def clear(self) -> None:
        with self._map_cloud_lock:
            self._map_points = None
            self._map_keys = None
            self._map_stale = None
            self._sorted_keys = None
            self._map_cloud_count = 0
            self._hit_keys = None
            self._hit_counts = None

    @staticmethod
    def voxel_downsample_with_indices(
        pts: np.ndarray,
        voxel: float,
    ) -> tuple[np.ndarray, np.ndarray]:
        if len(pts) == 0:
            return pts, np.empty((0,), dtype=np.int64)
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
        if len(pts_xyz) == 0:
            return np.empty((0,), dtype=np.int64)
        k = self._quantize_bounded(pts_xyz[:, :3])
        return (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]

    def pack_xy_voxel_keys(self, pts_xyz: np.ndarray) -> np.ndarray:
        if len(pts_xyz) == 0:
            return np.empty((0,), dtype=np.int64)
        k = self._quantize_bounded(pts_xyz[:, :2])
        return (k[:, 0] << 21) | k[:, 1]

    def replace_points(self, pts_xyz: np.ndarray) -> None:
        pts_xyz = self._limit_points(pts_xyz)
        self._map_points = pts_xyz
        if pts_xyz is None or len(pts_xyz) == 0:
            self._map_keys = None
            self._map_stale = None
            self._sorted_keys = None
            return
        self._map_keys = self.pack_voxel_keys(pts_xyz)
        self._map_stale = np.zeros(len(pts_xyz), dtype=np.int32)
        self._sorted_keys = None

    def _ensure_sorted_keys(self) -> np.ndarray:
        if self._sorted_keys is None:
            if (self._map_keys is None or len(self._map_keys) == 0) and self._map_points is not None and len(self._map_points) > 0:
                self._map_keys = self.pack_voxel_keys(self._map_points)
                self._map_stale = np.zeros(len(self._map_points), dtype=np.int32)
            self._sorted_keys = (
                np.unique(self._map_keys)
                if self._map_keys is not None and len(self._map_keys) > 0
                else np.empty((0,), dtype=np.int64)
            )
        return self._sorted_keys

    def _update_clean_prepared(
        self,
        pts_xyz: np.ndarray,
        u_new_keys: np.ndarray,
        u_new_idx: np.ndarray,
    ) -> None:
        if self._map_points is None or len(self._map_points) == 0 or len(u_new_keys) == 0:
            return
        if self._map_keys is None or self._map_stale is None or len(self._map_keys) != len(self._map_points):
            self._map_keys = self.pack_voxel_keys(self._map_points)
            self._map_stale = np.zeros(len(self._map_points), dtype=np.int32)

        old_keys = self._map_keys
        pos = np.searchsorted(u_new_keys, old_keys)
        in_bounds = pos < len(u_new_keys)
        matched = np.zeros(len(old_keys), dtype=bool)
        matched[in_bounds] = u_new_keys[pos[in_bounds]] == old_keys[in_bounds]

        if matched.any():
            self._map_points[matched] = pts_xyz[u_new_idx[pos[matched]]]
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
        xy_pos = np.searchsorted(u_new_xy, old_xy)
        xy_in = xy_pos < len(u_new_xy)
        in_new_xy = np.zeros(len(unmatched_idx), dtype=bool)
        in_new_xy[xy_in] = u_new_xy[xy_pos[xy_in]] == old_xy[xy_in]

        stale_idx = unmatched_idx[in_new_xy]
        if len(stale_idx) == 0:
            return

        self._map_stale[stale_idx] += 1
        remove_idx = stale_idx[self._map_stale[stale_idx] >= self._map_viewer_stale_grace]
        if len(remove_idx) == 0:
            return
        if len(remove_idx) > self._map_viewer_max_stale_drops:
            remove_idx = remove_idx[: self._map_viewer_max_stale_drops]

        keep = np.ones(len(self._map_points), dtype=bool)
        keep[remove_idx] = False
        self._map_points = self._map_points[keep]
        self._map_keys = self._map_keys[keep]
        self._map_stale = self._map_stale[keep]
        self._sorted_keys = None

    def update_clean_points(self, pts_xyz: np.ndarray) -> None:
        if self._map_points is None or len(self._map_points) == 0 or len(pts_xyz) == 0:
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
        if self._map_points is None or len(self._map_points) == 0:
            self.replace_points(pts_xyz)
            return

        keys = self.pack_voxel_keys(pts_xyz)
        u_new_keys, u_new_idx = np.unique(keys, return_index=True)

        if replace_xy_columns:
            self._update_clean_prepared(pts_xyz, u_new_keys, u_new_idx)

        sorted_keys = self._ensure_sorted_keys()
        if len(sorted_keys) == 0:
            is_new = np.ones(len(u_new_keys), dtype=bool)
        else:
            pos = np.searchsorted(sorted_keys, u_new_keys)
            in_b = pos < len(sorted_keys)
            exists = np.zeros(len(u_new_keys), dtype=bool)
            exists[in_b] = sorted_keys[pos[in_b]] == u_new_keys[in_b]
            is_new = ~exists

        if not is_new.any():
            return

        added_keys = u_new_keys[is_new]
        new_sel = u_new_idx[is_new]
        order = np.argsort(new_sel)
        new_sel_sorted = new_sel[order]
        new_pts = pts_xyz[new_sel_sorted]
        added_keys_in_order = added_keys[order]

        self._map_points = np.concatenate([self._map_points, new_pts], axis=0)
        self._map_keys = np.concatenate([self._map_keys, added_keys_in_order], axis=0)
        self._map_stale = np.concatenate(
            [self._map_stale, np.zeros(len(new_pts), dtype=np.int32)],
            axis=0,
        )
        if len(self._map_points) > self._map_viewer_max_points:
            self._map_points = self._limit_points(self._map_points)
            self._map_keys = self.pack_voxel_keys(self._map_points)
            self._map_stale = np.zeros(len(self._map_points), dtype=np.int32)
            self._sorted_keys = None
        else:
            self._sorted_keys = np.sort(
                np.concatenate([sorted_keys, added_keys]),
                kind="mergesort",
            )

    def _limit_points(self, pts_xyz: np.ndarray) -> np.ndarray:
        if pts_xyz is None or len(pts_xyz) <= self._map_viewer_max_points:
            return pts_xyz

        scale = max(
            1.0,
            (len(pts_xyz) / self._map_viewer_max_points) ** (1.0 / 3.0),
        )
        voxel = self._map_voxel_size * scale
        limited = self.voxel_downsample(pts_xyz, voxel)
        for _ in range(6):
            if len(limited) <= self._map_viewer_max_points:
                return limited
            voxel *= 1.25
            limited = self.voxel_downsample(pts_xyz, voxel)

        indices = np.linspace(
            0,
            len(limited) - 1,
            self._map_viewer_max_points,
            dtype=np.int64,
        )
        return limited[indices]

    def record_hits(self, pts_xyz: np.ndarray) -> None:
        if pts_xyz is None or len(pts_xyz) == 0:
            return
        frame_keys = np.unique(self.pack_voxel_keys(pts_xyz))
        if len(frame_keys) == 0:
            return
        if self._hit_keys is None or self._hit_counts is None or len(self._hit_keys) == 0:
            self._hit_keys = frame_keys
            self._hit_counts = np.ones(len(frame_keys), dtype=np.int32)
        else:
            pos = np.searchsorted(self._hit_keys, frame_keys)
            in_b = pos < len(self._hit_keys)
            matched = np.zeros(len(frame_keys), dtype=bool)
            matched[in_b] = self._hit_keys[pos[in_b]] == frame_keys[in_b]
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

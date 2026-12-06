"""CloudViewerService mixin: cache forwarding, snapshots, traffic, and reset."""

from __future__ import annotations

import asyncio
import base64
import ctypes
import math
import os
import sys
import threading
from functools import lru_cache
from typing import Any, Callable

from gateway.services.viewer.cloud_scene_cache import CloudSceneCache
from gateway.services.viewer.cloud_ws import CloudSubscription, CloudWs
from gateway.services.viewer.traffic import DEFAULT_CLOUD_QUEUE_MAXSIZE
from message.topics import TOPICS
from runtime.msgs.map import MapObservationFrame
from runtime.msgs.numpy_compat import np
from runtime.msgs.sensor import PointCloud2
from runtime.tf.frames import normalize_frame_id, runtime_topic_allowed_frame_ids, topic_default_frame_id
from runtime.utils.binary_codec import encode_pointcloud, load_pointcloud_codec_cdll


def _pkg() -> Any:
    return sys.modules[__package__]

from .grid_contracts import (
    _ELEVATION_MIN_INTERVAL_S,
    _MAX_BROWSER_CLOUD_POINTS,
    _MAX_BROWSER_ELEVATION_CELLS,
    _MAX_BROWSER_GROUND_DIAGNOSTIC_CELLS,
    _MAX_BROWSER_OCCUPANCY_CELLS,
    _downsample_min_observed_z,
    _downsample_min_observed_z_stats,
    _downsample_occupancy_cells,
    _elevation_grid_contract,
    _elevation_layer_metadata,
    _env_float,
    _filter_valid_xyz,
    _finite_float,
    _grid_downsample_factor,
    _ground_diagnostic_grid_contract,
    _int_or_none,
    _is_elevation_layer,
    _is_ground_diagnostic_layer,
    _is_occupancy_layer,
    _occupancy_grid_contract,
    _omit_elevation_payload,
    _origin_xyz_yaw,
    _raster_source_shape,
)


class _SnapshotsMixin:
    @staticmethod
    def voxel_downsample(pts: np.ndarray, voxel: float) -> np.ndarray:
        sampled, _ = CloudViewerService.voxel_downsample_with_indices(pts, voxel)
        return sampled

    @staticmethod
    def voxel_downsample_with_indices(
        pts: np.ndarray,
        voxel: float,
    ) -> tuple[np.ndarray, np.ndarray]:
        return CloudSceneCache.voxel_downsample_with_indices(pts, voxel)

    def pack_voxel_keys(self, pts_xyz: np.ndarray) -> np.ndarray:
        return self._map_cache.pack_voxel_keys(pts_xyz)

    def pack_xy_voxel_keys(self, pts_xyz: np.ndarray) -> np.ndarray:
        return self._map_cache.pack_xy_voxel_keys(pts_xyz)

    def replace_map_points(self, pts_xyz: np.ndarray) -> None:
        self._map_cache.replace_points(pts_xyz)

    def update_clean_observations_and_mark_stale(self, pts_xyz: np.ndarray) -> None:
        self._map_cache.update_clean_points(pts_xyz)

    def merge_map_points_incremental(
        self,
        pts_xyz: np.ndarray,
        *,
        replace_xy_columns: bool = False,
    ) -> None:
        self._map_cache.merge_points(pts_xyz, replace_xy_columns=replace_xy_columns)

    def publish_cloud_frame(self, buf: bytes, *, metadata: dict[str, Any] | None = None) -> int:
        return self._cloud_ws.publish(buf, metadata=metadata)

    def cloud_subscribe(self) -> tuple[asyncio.Queue, bytes | None]:
        return self._cloud_ws.subscribe()

    def cloud_unsubscribe(self, q: asyncio.Queue) -> None:
        self._cloud_ws.unsubscribe(q)

    def cloud_subscribe_sync(self) -> CloudSubscription:
        return self._cloud_ws.subscribe_sync()

    def record_cloud_delivery(self, dropped: bool, depth: int) -> None:
        self._cloud_ws.record_delivery(dropped, depth)

    def publish_scan_frame(self, buf: bytes, *, metadata: dict[str, Any] | None = None) -> int:
        return self._scan_ws.publish(buf, metadata=metadata)

    def scan_subscribe(self) -> tuple[asyncio.Queue, bytes | None]:
        return self._scan_ws.subscribe()

    def scan_unsubscribe(self, q: asyncio.Queue) -> None:
        self._scan_ws.unsubscribe(q)

    def scan_subscribe_sync(self) -> CloudSubscription:
        return self._scan_ws.subscribe_sync()

    def record_scan_delivery(self, dropped: bool, depth: int) -> None:
        self._scan_ws.record_delivery(dropped, depth)

    def traffic_snapshot(self) -> dict[str, Any]:
        cloud = self._cloud_ws.traffic()
        scan = self._scan_ws.traffic()
        scan.update(
            {
                "overlay_allowed_frames": sorted(self.viewer_scan_allowed_frames()),
                "viewer_frame_id": self._viewer_frame_id,
                "scene_epoch": self._scene_epoch,
                "incompatible_frame_drops": self._scan_incompatible_frame_drops,
                "last_incompatible_frame_id": self._last_incompatible_scan_frame_id,
                "map_incompatible_frame_drops": self._map_incompatible_frame_drops,
                "last_incompatible_map_frame_id": self._last_incompatible_map_frame_id,
            }
        )
        return {"cloud": cloud, "scan": scan}

    def cache_point_count(self) -> int:
        return self._map_cache.point_count()

    def cache_frames_seen(self) -> int:
        return self._map_cache.frames_seen()

    def map_points_array(self) -> Any:
        return self._map_cache.snapshot_points()

    def map_summary(self) -> dict[str, Any]:
        return {
            "live_points": self.cache_point_count(),
            "live_cloud_frames": self.cache_frames_seen(),
            "has_live_cloud": self.cache_point_count() > 0,
        }

    def configure(
        self,
        *,
        map_voxel_size: float | None = None,
        voxel_min_hits: int | None = None,
        map_viewer_stale_grace: int | None = None,
        map_viewer_max_points: int | None = None,
        cloud_viewer_min_interval_s: float | None = None,
        cloud_viewer_force_interval_s: float | None = None,
        cloud_viewer_min_point_delta: int | None = None,
        scan_viewer_min_interval_s: float | None = None,
        cloud_queue_maxsize: int | None = None,
    ) -> None:
        if map_voxel_size is not None:
            self._map_cache.set_voxel_size(float(map_voxel_size))
            self._scan_viewer_voxel_size = max(0.02, float(map_voxel_size))
        if voxel_min_hits is not None:
            self._map_cache._voxel_min_hits = int(voxel_min_hits)
        if map_viewer_stale_grace is not None:
            self._map_cache._map_viewer_stale_grace = max(1, int(map_viewer_stale_grace))
        if map_viewer_max_points is not None:
            self._map_cache._map_viewer_max_points = max(1, int(map_viewer_max_points))
        if cloud_viewer_min_interval_s is not None:
            self._cloud_viewer_min_interval_s = max(0.0, float(cloud_viewer_min_interval_s))
        if cloud_viewer_force_interval_s is not None:
            self._cloud_viewer_force_interval_s = max(0.0, float(cloud_viewer_force_interval_s))
        if cloud_viewer_min_point_delta is not None:
            self._cloud_viewer_min_point_delta = max(0, int(cloud_viewer_min_point_delta))
        if scan_viewer_min_interval_s is not None:
            self._scan_viewer_min_interval_s = max(0.0, float(scan_viewer_min_interval_s))
        if cloud_queue_maxsize is not None:
            size = max(1, int(cloud_queue_maxsize))
            self._cloud_ws._queue_maxsize = size
            self._scan_ws._queue_maxsize = size

    def viewer_config(self) -> dict[str, Any]:
        return {
            "map_voxel_size": self._map_voxel_size,
            "inv_map_voxel_size": self._inv_map_voxel_size,
            "voxel_min_hits": self._voxel_min_hits,
            "map_viewer_stale_grace": self._map_viewer_stale_grace,
            "map_viewer_max_points": self._map_viewer_max_points,
            "cloud_viewer_min_interval_s": self._cloud_viewer_min_interval_s,
            "cloud_viewer_force_interval_s": self._cloud_viewer_force_interval_s,
            "cloud_viewer_min_point_delta": self._cloud_viewer_min_point_delta,
            "scan_viewer_min_interval_s": self._scan_viewer_min_interval_s,
            "cloud_queue_maxsize": self.cloud_queue_maxsize(),
            "scan_queue_maxsize": self.scan_queue_maxsize(),
        }

    def adjust_last_view_publish_ts(self, delta_s: float) -> None:
        self._last_view_cloud_publish_ts += float(delta_s)

    def cloud_queue_maxsize(self) -> int:
        return int(self._cloud_ws._queue_maxsize)

    def scan_queue_maxsize(self) -> int:
        return int(self._scan_ws._queue_maxsize)

    def cloud_published_frames(self) -> int:
        return int(self._cloud_ws.traffic().get("published_frames", 0))

    def scan_published_frames(self) -> int:
        return int(self._scan_ws.traffic().get("published_frames", 0))

    def latest_cloud_metadata(self) -> dict[str, Any]:
        _, latest = self._cloud_ws.latest_debug()
        return dict(latest)

    def scene_identity(self) -> dict[str, Any]:
        """Return one atomic identity for binding non-live map layers."""

        current_map_id = self._current_saved_active_map()
        with self._scene_lock:
            if current_map_id != self._scene_map_id:
                self._clear_locked(
                    reason="active_map_identity_changed",
                    scene_map_id=current_map_id,
                )
            return {
                "protocol_version": 2,
                "frame_id": self._viewer_frame_id or topic_default_frame_id(TOPICS.map_cloud),
                "map_id": self._scene_map_id,
                "epoch": self._scene_epoch,
                "sequence": self._wire_cloud_sequence,
                "stamp_s": _pkg().time.time(),
            }

    def map_points_snapshot(self, *, max_points: int = 80000) -> dict[str, Any]:
        """Return the browser-facing accumulated map cloud as JSON rows."""
        with self._scene_lock:
            return self._map_points_snapshot_locked(max_points=max_points)

    def _map_points_snapshot_locked(self, *, max_points: int) -> dict[str, Any]:
        try:
            limit = int(max_points)
        except (TypeError, ValueError):
            limit = 80000
        limit = max(1, limit)

        pts = self._map_cache.snapshot_points()

        snapshot_ts = _pkg().time.time()
        if pts is None or len(pts) == 0:
            return {
                "schema_version": 1,
                "protocol_version": 2,
                "count": 0,
                "layout": "xyz_rows",
                "frame_id": self._viewer_frame_id or topic_default_frame_id(TOPICS.map_cloud),
                "epoch": self._scene_epoch,
                "sequence": self._wire_cloud_sequence,
                "stamp_s": self._map_source_stamp_s,
                "stream_kind": "reset",
                "source": "live_map_cloud",
                "points": [],
                "ts": snapshot_ts,
            }

        if len(pts) > limit:
            idx = np.linspace(0, len(pts) - 1, limit, dtype=np.int64)
            pts = pts[idx]

        xyz = pts if (pts.ndim == 2 and pts.shape[1] == 3) else pts[:, :3]
        return {
            "schema_version": 1,
            "protocol_version": 2,
            "count": len(pts),
            "layout": "xyz_rows",
            "frame_id": self._viewer_frame_id or topic_default_frame_id(TOPICS.map_cloud),
            "epoch": self._scene_epoch,
            "sequence": self._wire_cloud_sequence,
            "stamp_s": self._map_source_stamp_s,
            "stream_kind": "map",
            "source": "live_map_cloud",
            "bounds": {
                "x": [float(xyz[:, 0].min()), float(xyz[:, 0].max())],
                "y": [float(xyz[:, 1].min()), float(xyz[:, 1].max())],
                "z": [float(xyz[:, 2].min()), float(xyz[:, 2].max())],
            },
            "points": xyz.tolist(),
            "ts": snapshot_ts,
        }

    def debug_snapshot(self, *, live_map_query: bool = True) -> dict[str, Any]:
        cache_points = self._map_cache.point_count()
        frames_seen = self._map_cache.frames_seen()
        has_latest, latest = self._cloud_ws.latest_debug()
        has_latest_scan, latest_scan = self._scan_ws.latest_debug()
        session_mode = self._session_mode()
        return {
            "session_mode": session_mode,
            "active_map": self._active_session_map() if session_mode == "navigating" else None,
            "saved_active_map": self._saved_active_map() if live_map_query else self._scene_map_id,
            "cache_points": cache_points,
            "frames_seen": frames_seen,
            "viewer_voxel_size_m": self._map_voxel_size,
            "abs_limit_m": self._cloud_abs_limit_m,
            "min_hits": self._voxel_min_hits,
            "viewer_max_hz": round(1.0 / self._cloud_viewer_min_interval_s, 3)
            if self._cloud_viewer_min_interval_s > 0
            else None,
            "viewer_min_point_delta": self._cloud_viewer_min_point_delta,
            "viewer_force_s": self._cloud_viewer_force_interval_s,
            "has_latest_binary_frame": has_latest,
            "latest_frame": latest,
            "latest_map_scene_age_s": round(max(0.0, _pkg().time.time() - self._last_map_scene_ts), 3)
            if self._last_map_scene_ts > 0.0
            else None,
            "scan_max_hz": round(1.0 / self._scan_viewer_min_interval_s, 3)
            if self._scan_viewer_min_interval_s > 0
            else None,
            "scan_voxel_size_m": self._scan_viewer_voxel_size,
            "scan_max_points": self._scan_viewer_max_points,
            "scan_source": latest_scan.get("source", "lidar_scan"),
            "stale_observation_drops": self._stale_observation_drops,
            "viewer_frame_id": self._viewer_frame_id,
            "scene_epoch": self._scene_epoch,
            "scan_overlay_allowed_frames": sorted(self.viewer_scan_allowed_frames()),
            "scan_incompatible_frame_drops": self._scan_incompatible_frame_drops,
            "last_incompatible_scan_frame_id": self._last_incompatible_scan_frame_id,
            "map_incompatible_frame_drops": self._map_incompatible_frame_drops,
            "last_incompatible_map_frame_id": self._last_incompatible_map_frame_id,
            "has_latest_scan_frame": has_latest_scan,
            "latest_scan_frame": latest_scan,
        }

    def _current_saved_active_map(self) -> str | None:
        try:
            value = self._saved_active_map()
        except Exception:
            return None
        normalized = str(value or "").strip()
        return normalized or None

    def clear(self, reason: str = "manual_reset") -> int:
        scene_map_id = self._current_saved_active_map()
        with self._scene_lock:
            return self._clear_locked(reason=reason, scene_map_id=scene_map_id)

    def _clear_locked(self, reason: str, *, scene_map_id: str | None) -> int:
        reset_frame_id = self._viewer_frame_id or topic_default_frame_id(TOPICS.map_cloud)
        self._map_cache.clear()
        self._scene_epoch = (self._scene_epoch + 1) & 0xFFFFFFFF
        if self._scene_epoch == 0:
            self._scene_epoch = 1
        self._scene_map_id = scene_map_id
        self._viewer_frame_id = None
        self._scan_incompatible_frame_drops = 0
        self._last_incompatible_scan_frame_id = None
        self._map_incompatible_frame_drops = 0
        self._last_incompatible_map_frame_id = None
        self._last_map_scene_ts = 0.0
        self._last_view_cloud_publish_ts = 0.0
        self._last_view_cloud_publish_cache_points = 0
        self._last_elevation_check_ts = 0.0
        self._last_elevation_identity = None
        self._last_elevation_cohort = None
        self._last_scan_publish_ts = 0.0
        self._last_observation_mono = 0.0

        now = _pkg().time.time()
        self._map_source_stamp_s = now
        cloud_wire_sequence = self._next_wire_sequence("map")
        cloud_reset = encode_pointcloud(
            np.empty((0, 3), dtype=np.float32),
            frame_id=reset_frame_id,
            epoch=self._scene_epoch,
            stamp_s=now,
            sequence=cloud_wire_sequence,
            stream_kind="reset",
        )
        seq = self.publish_cloud_frame(
            cloud_reset,
            metadata={
                "point_count": 0,
                "source": "reset",
                "reset": True,
                "reason": reason,
                "frame_id": reset_frame_id,
                "map_id": self._scene_map_id,
                "epoch": self._scene_epoch,
                "wire_sequence": cloud_wire_sequence,
                "stamp_s": now,
            },
        )
        scan_wire_sequence = self._next_wire_sequence("scan")
        scan_reset = encode_pointcloud(
            np.empty((0, 3), dtype=np.float32),
            frame_id=reset_frame_id,
            epoch=self._scene_epoch,
            stamp_s=now,
            sequence=scan_wire_sequence,
            stream_kind="reset",
        )
        self.publish_scan_frame(
            scan_reset,
            metadata={
                "point_count": 0,
                "source": "reset",
                "reset": True,
                "reason": reason,
                "frame_id": reset_frame_id,
                "map_id": self._scene_map_id,
                "epoch": self._scene_epoch,
                "wire_sequence": scan_wire_sequence,
                "stamp_s": now,
            },
        )
        self._push_event(
            {
                "type": "map_cloud",
                "points": [],
                "count": 0,
                "seq": seq,
                "reset": True,
                "reason": reason,
                "frame_id": reset_frame_id,
                "map_id": self._scene_map_id,
                "epoch": self._scene_epoch,
            }
        )
        self._push_event(
            {
                "type": "map_scene",
                "schema_version": "map.scene_frame",
                "ts": now,
                "source": "gateway.scene_reset",
                "frame_id": reset_frame_id,
                "sequence": cloud_wire_sequence,
                "map_id": self._scene_map_id,
                "metadata": {
                    "reset": True,
                    "reset_epoch": self._scene_epoch,
                    "reason": reason,
                },
                "layers": [
                    {
                        "id": "maps.elevation",
                        "type": "grid",
                        "frame_id": reset_frame_id,
                        "payload": "omitted",
                        "reason": "scene_reset",
                        "retain_previous": False,
                        "retention_scope": "same_elevation_cohort",
                    },
                    *[
                        {
                            "id": layer_id,
                            "type": "grid",
                            "frame_id": reset_frame_id,
                            "payload": "omitted",
                            "reason": "scene_reset",
                            "retain_previous": False,
                        }
                        for layer_id in (
                            "maps.ground_height",
                            "maps.ground_roughness",
                            "maps.ground_support",
                        )
                    ],
                ],
                "consumed_pointcloud_layers": 0,
            }
        )
        return seq

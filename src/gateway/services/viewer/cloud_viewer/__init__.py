"""Point-cloud viewer cache and WebSocket fan-out service."""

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
import time

from .native_ops import (
    _LtMinZDownsampleStats,
    _LtOccupancyGridSummary,
    _NativeViewerOpsLib,
    _load_native_viewer_ops_lib,
    _native_codec_disabled,
    _native_viewer_ops_lib,
)
from .semantic_layers import (
    _as_layer_dict,
    _browser_epoch_fields,
    _fallback_color_lut,
    _fallback_label_color,
    _finite_label,
    _palette_entries,
    _parse_color,
    _parse_confidence_array,
    _parse_label_array,
    _semantic_colors,
    _semantic_event_layer,
    _semantic_layer_info,
)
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
from .ingest import _IngestMixin
from .snapshots import _SnapshotsMixin


class CloudViewerService(_IngestMixin, _SnapshotsMixin):
    """Owns live point-cloud viewer state independent of GatewayModule."""

    _MAP_ATTRS = frozenset(
        {
            "_map_points",
            "_map_point_keys",
            "_map_point_stale_counts",
            "_map_cloud_lock",
            "_map_cloud_count",
            "_map_voxel_size",
            "_inv_map_voxel_size",
            "_voxel_hits",
            "_voxel_min_hits",
            "_voxel_key_offset",
            "_map_viewer_stale_grace",
            "_map_viewer_max_stale_drops",
            "_map_viewer_max_points",
            "_last_map_scene_ts",
        }
    )
    _CLOUD_ATTRS = {
        "_cloud_lock": "_lock",
        "_latest_cloud_buf": "_latest_buf",
        "_cloud_seq": "_seq",
        "_cloud_subs": "_subs",
        "_cloud_sub_loops": "_sub_loops",
        "_cloud_queue_maxsize": "_queue_maxsize",
        "_cloud_published_frames": "_published_frames",
        "_cloud_dropped_frames": "_dropped_frames",
        "_cloud_max_depth_seen": "_max_depth_seen",
        "_latest_cloud_meta": "_latest_meta",
    }
    _SCAN_ATTRS = {
        "_scan_lock": "_lock",
        "_latest_scan_buf": "_latest_buf",
        "_scan_seq": "_seq",
        "_scan_subs": "_subs",
        "_scan_sub_loops": "_sub_loops",
        "_scan_queue_maxsize": "_queue_maxsize",
        "_scan_published_frames": "_published_frames",
        "_scan_dropped_frames": "_dropped_frames",
        "_scan_max_depth_seen": "_max_depth_seen",
        "_latest_scan_meta": "_latest_meta",
    }

    def __getattr__(self, name: str) -> Any:
        if name in self._MAP_ATTRS:
            return getattr(self._map_cache, name)
        mapped = self._CLOUD_ATTRS.get(name)
        if mapped is not None:
            return getattr(self._cloud_ws, mapped)
        mapped = self._SCAN_ATTRS.get(name)
        if mapped is not None:
            return getattr(self._scan_ws, mapped)
        raise AttributeError(f"{type(self).__name__!s} object has no attribute {name!r}")

    def __setattr__(self, name: str, value: Any) -> None:
        if name in type(self)._MAP_ATTRS and "_map_cache" in self.__dict__:
            if name == "_map_voxel_size":
                self.__dict__["_map_cache"].set_voxel_size(float(value))
            else:
                setattr(self.__dict__["_map_cache"], name, value)
            return
        mapped = type(self)._CLOUD_ATTRS.get(name)
        if mapped is not None and "_cloud_ws" in self.__dict__:
            setattr(self.__dict__["_cloud_ws"], mapped, value)
            return
        mapped = type(self)._SCAN_ATTRS.get(name)
        if mapped is not None and "_scan_ws" in self.__dict__:
            setattr(self.__dict__["_scan_ws"], mapped, value)
            return
        super().__setattr__(name, value)

    def __init__(
        self,
        *,
        queue_put_latest: Callable[
            [asyncio.Queue, bytes, asyncio.AbstractEventLoop | None, Callable[[bool, int], None]],
            None,
        ],
        current_loop: Callable[[], asyncio.AbstractEventLoop | None],
        push_event: Callable[[dict[str, Any]], None],
        session_mode: Callable[[], str],
        active_session_map: Callable[[], str | None],
        saved_active_map: Callable[[], str | None],
        queue_maxsize: int = DEFAULT_CLOUD_QUEUE_MAXSIZE,
    ) -> None:
        self._queue_put_latest = queue_put_latest
        self._current_loop = current_loop
        self._push_event = push_event
        self._session_mode = session_mode
        self._active_session_map = active_session_map
        self._saved_active_map = saved_active_map
        self._scene_lock = threading.RLock()

        self._map_cache = CloudSceneCache()
        self._cloud_ws = CloudWs(
            queue_put_latest=queue_put_latest,
            current_loop=current_loop,
            queue_maxsize=queue_maxsize,
        )
        self._scan_ws = CloudWs(
            queue_put_latest=queue_put_latest,
            current_loop=current_loop,
            queue_maxsize=queue_maxsize,
        )
        self._cloud_viewer_min_interval_s = 1.0 / max(0.1, _env_float("LINGTU_CLOUD_VIEWER_MAX_HZ", 4.0))
        self._cloud_viewer_force_interval_s = max(
            0.2,
            _env_float("LINGTU_CLOUD_VIEWER_FORCE_S", 1.0),
        )
        self._cloud_viewer_min_point_delta = max(
            0,
            int(os.environ.get("LINGTU_CLOUD_VIEWER_MIN_POINT_DELTA", "256")),
        )
        self._last_view_cloud_publish_ts = 0.0
        self._last_view_cloud_publish_cache_points = 0
        self._last_elevation_check_ts = 0.0
        self._last_elevation_identity: tuple[Any, ...] | None = None
        self._last_elevation_cohort: tuple[Any, ...] | None = None

        self._viewer_frame_id: str | None = None
        self._scene_map_id: str | None = None
        self._scene_epoch = 1
        self._wire_cloud_sequence = 0
        self._map_source_stamp_s = 0.0
        self._wire_scan_sequence = 0
        self._scan_incompatible_frame_drops = 0
        self._last_incompatible_scan_frame_id: str | None = None
        self._map_incompatible_frame_drops = 0
        self._last_incompatible_map_frame_id: str | None = None
        self._scan_viewer_min_interval_s = 1.0 / max(0.1, _env_float("LINGTU_SCAN_VIEWER_MAX_HZ", 10.0))
        self._scan_viewer_voxel_size = max(
            0.01,
            _env_float("LINGTU_SCAN_VIEWER_VOXEL_SIZE", self._map_voxel_size),
        )
        self._scan_viewer_max_points = min(
            _MAX_BROWSER_CLOUD_POINTS,
            max(
                1000,
                int(os.environ.get("LINGTU_SCAN_VIEWER_MAX_POINTS", "15000")),
            ),
        )
        self._cloud_abs_limit_m = max(
            500.0,
            _env_float("LINGTU_CLOUD_ABS_LIMIT_M", 10000.0),
        )
        self._last_scan_publish_ts = 0.0
        self._observation_epoch = 0
        self._observation_sequence = 0
        self._last_observation_mono = 0.0
        self._stale_observation_drops = 0
        allowed = runtime_topic_allowed_frame_ids(None).get(
            TOPICS.map_cloud,
            (topic_default_frame_id(TOPICS.map_cloud), topic_default_frame_id(TOPICS.odometry)),
        )
        self._allowed_scan_frames = frozenset(
            frame for frame in (normalize_frame_id(item) for item in allowed) if frame
        )

    def viewer_scan_allowed_frames(self) -> set[str]:
        return set(self._allowed_scan_frames)

    def _is_scan_frame_id_compatible(self, frame_id: str | None) -> bool:
        if frame_id is None or frame_id not in self._allowed_scan_frames:
            return False
        return self._viewer_frame_id is None or frame_id == self._viewer_frame_id

    def _next_wire_sequence(self, stream_kind: str) -> int:
        if stream_kind == "scan":
            self._wire_scan_sequence = (self._wire_scan_sequence + 1) & 0xFFFFFFFF
            return self._wire_scan_sequence
        self._wire_cloud_sequence = (self._wire_cloud_sequence + 1) & 0xFFFFFFFF
        return self._wire_cloud_sequence

    def is_viewer_scan_frame_compatible(self, cloud: PointCloud2) -> bool:
        frame_id = normalize_frame_id(getattr(cloud, "frame_id", None))
        return self._is_scan_frame_id_compatible(frame_id)

    def _accept_map_frame(self, cloud: PointCloud2) -> bool:
        frame_id = normalize_frame_id(getattr(cloud, "frame_id", None))
        if frame_id is None or frame_id not in self._allowed_scan_frames:
            self._map_incompatible_frame_drops += 1
            self._last_incompatible_map_frame_id = frame_id
            return False
        if self._viewer_frame_id is None:
            self._viewer_frame_id = frame_id
            return True
        if frame_id != self._viewer_frame_id:
            self._map_incompatible_frame_drops += 1
            self._last_incompatible_map_frame_id = frame_id
            return False
        return True


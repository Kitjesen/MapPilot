"""CloudViewerService mixin: scan, map-scene, and observation ingestion."""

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


class _IngestMixin:
    def on_lidar_scan(self, cloud: PointCloud2) -> None:
        with self._scene_lock:
            self._on_lidar_scan_locked(cloud)

    def _on_lidar_scan_locked(self, cloud: PointCloud2) -> None:
        # Suppress duplicate raw lidar_scan only while registered MapObservations are live.
        if (
            self._last_observation_mono > 0.0
            and _pkg().time.monotonic() - self._last_observation_mono < 1.5
        ):
            return
        if self._session_mode() == "navigating" and not self._scan_ws.has_subscribers():
            return
        if not self.is_viewer_scan_frame_compatible(cloud):
            self._scan_incompatible_frame_drops += 1
            self._last_incompatible_scan_frame_id = normalize_frame_id(getattr(cloud, "frame_id", None))
            return
        self.handle_scan_cloud(cloud, source="lidar_scan")

    def on_map_scene(self, frame: Any) -> None:
        with self._scene_lock:
            self._on_map_scene_locked(frame)

    def on_map_observation(self, frame: MapObservationFrame) -> None:
        """Render a current registered scan using its exact scan-time transform."""
        with self._scene_lock:
            # Receipt is the freshness signal; epoch/sequence order rejects replays.
            # The stamp is sensor time and is never compared with host wall time,
            # which jumps after an NTP step on boards without an RTC.
            if (
                frame.reset_epoch < self._observation_epoch
                or (
                    frame.reset_epoch == self._observation_epoch
                    and frame.sequence <= self._observation_sequence
                )
            ):
                self._stale_observation_drops += 1
                return
            if self._observation_epoch and frame.reset_epoch != self._observation_epoch:
                self._clear_locked(
                    reason="slam_observation_epoch_changed",
                    scene_map_id=self._current_saved_active_map(),
                )
            self._observation_epoch = frame.reset_epoch
            self._observation_sequence = frame.sequence
            self._last_observation_mono = _pkg().time.monotonic()
            if not self._scan_ws.has_subscribers():
                return
            frame_id = normalize_frame_id(frame.frame_id)
            if not self._is_scan_frame_id_compatible(frame_id):
                self._scan_incompatible_frame_drops += 1
                self._last_incompatible_scan_frame_id = frame_id
                return
            now = _pkg().time.time()
            if now - self._last_scan_publish_ts < self._scan_viewer_min_interval_s:
                return
            # The input coordinates are in sensor_frame_id (normally body), not map.
            self._handle_scan_points_locked(
                frame.map_points(),
                frame_id=frame_id,
                raw_ts=frame.ts,
                source="registered_scan",
                observation=frame,
                now=now,
            )

    def _on_map_scene_locked(self, frame: Any) -> None:
        now = _pkg().time.time()
        self._last_map_scene_ts = now
        if isinstance(frame, dict):
            layers = list(frame.get("layers") or [])
            frame_dict = dict(frame)
        else:
            layers = list(getattr(frame, "layers", []) or [])
            frame_dict = frame.to_dict(include_payload=False)
        scene_layers = [item for layer in layers if (item := _as_layer_dict(layer)) is not None]
        native_cloud_layers = {
            str(layer.get("id")): layer
            for layer in scene_layers
            if (layer.get("source") == "mapd" or frame_dict.get("source") == "mapd")
            and str(layer.get("type") or layer.get("layer_type")) == "pointcloud"
            and layer.get("id") in {"maps.accumulated_cloud", "maps.voxel_cloud", "maps.live_cloud"}
        }
        selected_cloud = None
        cloud_order = (
            ("maps.voxel_cloud", "maps.accumulated_cloud", "maps.live_cloud")
            if self._session_mode() in ("mapping", "exploring")
            else ("maps.live_cloud", "maps.voxel_cloud", "maps.accumulated_cloud")
        )
        for identifier in cloud_order:
            candidate = native_cloud_layers.get(identifier)
            payload = (candidate.get("payload") or candidate.get("cloud")) if candidate else None
            if (
                isinstance(payload, PointCloud2) and payload.points is not None
                and normalize_frame_id(payload.frame_id) == normalize_frame_id(frame_dict.get("frame_id"))
                and self.is_viewer_scan_frame_compatible(payload)
            ):
                selected_cloud = candidate
                break
        consumed = 0
        event_layers: list[dict[str, Any]] = []
        for layer_dict in scene_layers:
            layer_type = str(layer_dict.get("type") or layer_dict.get("layer_type") or "")
            source = str(layer_dict.get("source") or layer_dict.get("id") or "maps.scene")
            payload = layer_dict.get("payload") or layer_dict.get("cloud")
            semantic_info = None
            if layer_type == "pointcloud" and isinstance(payload, PointCloud2):
                point_count = int(len(payload.points)) if payload.points is not None else 0
                semantic_info = _semantic_layer_info(layer_dict, point_count)
                if not native_cloud_layers or layer_dict is selected_cloud:
                    if self._accept_map_frame(payload):
                        self._handle_view_cloud_locked(
                            payload,
                            source=str(layer_dict["id"]) if selected_cloud is not None else source,
                            authoritative=True,
                            colors=_semantic_colors(semantic_info),
                            replace_snapshot=selected_cloud is not None and layer_dict.get("id") != "maps.live_cloud",
                        )
                        consumed += 1
            event_layer = _semantic_event_layer(layer_dict, semantic_info)
            if _is_occupancy_layer(layer_dict, layer_type) or layer_dict.get("id") == "maps.surface_projection":
                event_layer = _occupancy_grid_contract(layer_dict, frame_dict) or {
                    **{
                        key: str(event_layer[key])
                        for key in ("id", "type", "layer_type", "topic", "source")
                        if key in event_layer
                    },
                    "payload": "omitted",
                    "reason": "unsafe_occupancy_payload",
                    "retain_previous": False,
                }
            elif _is_ground_diagnostic_layer(layer_dict, layer_type):
                event_layer = _ground_diagnostic_grid_contract(
                    layer_dict, frame_dict, now=now,
                ) or {
                    **{
                        key: str(event_layer[key])
                        for key in ("id", "type", "layer_type", "topic", "source")
                        if key in event_layer
                    },
                    "payload": "omitted",
                    "reason": "unavailable_ground_diagnostic",
                    "retain_previous": False,
                }
            elif _is_elevation_layer(layer_dict, layer_type):
                event_layer = {
                    key: str(event_layer[key])
                    for key in ("id", "type", "layer_type", "topic", "source")
                    if key in event_layer
                }
                contract_metadata = _elevation_layer_metadata(
                    layer_dict,
                    frame_dict,
                    now=now,
                )
                event_layer.update(contract_metadata)
                reset_epoch = contract_metadata["reset_epoch"]
                generation = contract_metadata["generation"]
                observation_sequence = contract_metadata["observation_sequence"]
                source_stamp_s = contract_metadata["source_stamp_s"]
                producer_boot_id = contract_metadata["producer_boot_id"]
                frame_id = contract_metadata["frame_id"]
                rows = contract_metadata.get("rows")
                cols = contract_metadata.get("cols")
                resolution = contract_metadata.get("resolution")
                origin = contract_metadata.get("origin")
                yaw = contract_metadata.get("yaw")
                downsample_factor = contract_metadata.get("downsample_factor")
                cohort = (
                    (
                        producer_boot_id,
                        frame_id,
                        reset_epoch,
                        frame_dict.get("map_id"),
                        rows,
                        cols,
                        resolution,
                        tuple(origin),
                        yaw,
                        downsample_factor,
                    )
                    if producer_boot_id
                    and frame_id
                    and reset_epoch is not None
                    and rows is not None
                    and cols is not None
                    and isinstance(origin, list)
                    else None
                )
                identity = (
                    (*cohort, generation, observation_sequence, source_stamp_s)
                    if cohort is not None and generation is not None and observation_sequence is not None
                    else None
                )
                same_cohort = cohort is not None and cohort == self._last_elevation_cohort
                same_identity = identity is not None and identity == self._last_elevation_identity
                source_geometry_safe = layer_dict.get("grid") is None or _raster_source_shape(layer_dict) is not None
                if not source_geometry_safe:
                    self._last_elevation_identity = None
                    self._last_elevation_cohort = None
                    event_layer = _omit_elevation_payload(
                        event_layer,
                        reason="unsafe_elevation_payload",
                        retain_previous=False,
                    )
                elif same_identity:
                    event_layer = _omit_elevation_payload(
                        event_layer,
                        reason="unchanged",
                        retain_previous=True,
                    )
                elif (
                    self._last_elevation_check_ts > 0.0
                    and now - self._last_elevation_check_ts < _ELEVATION_MIN_INTERVAL_S
                ):
                    event_layer = _omit_elevation_payload(
                        event_layer,
                        reason="rate_limited",
                        retain_previous=same_cohort,
                    )
                else:
                    self._last_elevation_check_ts = now
                    elevation = _elevation_grid_contract(
                        layer_dict,
                        event_layer,
                        contract_metadata,
                    )
                    if elevation is None:
                        self._last_elevation_identity = None
                        self._last_elevation_cohort = None
                        event_layer = _omit_elevation_payload(
                            event_layer,
                            reason="unsafe_elevation_payload",
                            retain_previous=False,
                        )
                    else:
                        self._last_elevation_identity = identity
                        self._last_elevation_cohort = cohort
                        elevation["payload"] = "inline"
                        elevation["retain_previous"] = False
                        event_layer = elevation
            event_layer = _browser_epoch_fields(event_layer)
            if isinstance(event_layer.get("metadata"), dict):
                event_layer["metadata"] = _browser_epoch_fields(event_layer["metadata"])
            event_layers.append(event_layer)
        if consumed or event_layers:
            self._push_event(
                {
                    "type": "map_scene",
                    "schema_version": frame_dict.get("schema_version"),
                    "ts": frame_dict.get("ts"),
                    "source": frame_dict.get("source") or "maps.scene",
                    "frame_id": frame_dict.get("frame_id"),
                    "sequence": frame_dict.get("sequence"),
                    "map_id": frame_dict.get("map_id"),
                    "metadata": _browser_epoch_fields(frame_dict.get("metadata") or {}),
                    "layers": event_layers or frame_dict.get("layers") or [],
                    "consumed_pointcloud_layers": consumed,
                }
            )

    def handle_scan_cloud(
        self,
        cloud: PointCloud2,
        *,
        source: str,
    ) -> None:
        with self._scene_lock:
            self._handle_scan_cloud_locked(
                cloud,
                source=source,
            )

    def _handle_scan_cloud_locked(
        self,
        cloud: PointCloud2,
        *,
        source: str,
        observation: MapObservationFrame | None = None,
    ) -> None:
        now = _pkg().time.time()
        if now - self._last_scan_publish_ts < self._scan_viewer_min_interval_s:
            return
        self._handle_scan_points_locked(
            cloud.points,
            frame_id=normalize_frame_id(getattr(cloud, "frame_id", None)),
            raw_ts=getattr(cloud, "ts", 0.0),
            source=source,
            observation=observation,
            now=now,
        )

    def _handle_scan_points_locked(
        self,
        pts: np.ndarray | None,
        *,
        frame_id: str | None,
        raw_ts: Any,
        source: str,
        observation: MapObservationFrame | None,
        now: float,
    ) -> None:
        if pts is None or len(pts) == 0:
            return
        pts, _ = _filter_valid_xyz(pts, self._cloud_abs_limit_m)
        if len(pts) == 0:
            return

        if source == "lidar_scan":
            scan_pts = pts
        else:
            scan_pts = self.voxel_downsample(pts, self._scan_viewer_voxel_size)
        if len(scan_pts) > self._scan_viewer_max_points:
            indices = np.linspace(
                0, len(scan_pts) - 1, self._scan_viewer_max_points, dtype=np.int64,
            )
            scan_pts = scan_pts[indices]
        if len(scan_pts) == 0:
            return

        z_values = scan_pts[:, 2]
        resolved_frame = frame_id or self._viewer_frame_id or topic_default_frame_id(TOPICS.map_cloud)
        try:
            stamp_s = float(raw_ts or now)
        except (TypeError, ValueError):
            stamp_s = now
        if not np.isfinite(stamp_s):
            stamp_s = now
        wire_sequence = self._next_wire_sequence("scan")
        buf = encode_pointcloud(
            scan_pts,
            frame_id=resolved_frame,
            epoch=self._scene_epoch,
            stamp_s=stamp_s,
            sequence=wire_sequence,
            stream_kind="scan",
        )
        self.publish_scan_frame(
            buf,
            metadata={
                "point_count": int(len(scan_pts)),
                "source": source,
                "frame_id": resolved_frame,
                "epoch": self._scene_epoch,
                "wire_sequence": wire_sequence,
                "stamp_s": stamp_s,
                "session_mode": self._session_mode(),
                **(
                    {
                        "source_epoch": observation.reset_epoch,
                        "observation_sequence": observation.sequence,
                        "sensor_frame_id": observation.sensor_frame_id,
                    }
                    if observation is not None else {}
                ),
                "z_min": float(np.min(z_values)),
                "z_max": float(np.max(z_values)),
            },
        )
        self._last_scan_publish_ts = now

    def handle_view_cloud(
        self,
        cloud: PointCloud2,
        *,
        source: str,
        authoritative: bool,
        colors: np.ndarray | None = None,
    ) -> None:
        with self._scene_lock:
            self._handle_view_cloud_locked(
                cloud,
                source=source,
                authoritative=authoritative,
                colors=colors,
            )

    def _handle_view_cloud_locked(
        self,
        cloud: PointCloud2,
        *,
        source: str,
        authoritative: bool,
        colors: np.ndarray | None = None,
        replace_snapshot: bool = False,
    ) -> None:
        map_frame_count = self._map_cache.record_frame()
        cloud_points = cloud.points
        if cloud_points is None or (len(cloud_points) == 0 and not replace_snapshot):
            return
        raw_count = len(cloud_points)
        pts, valid_mask = _filter_valid_xyz(cloud_points, self._cloud_abs_limit_m)
        if len(pts) == 0 and (raw_count > 0 or not replace_snapshot):
            return
        point_colors: np.ndarray | None = None
        if colors is not None and len(colors) == raw_count:
            colors_u8 = np.asarray(colors, dtype=np.uint8)
            point_colors = colors_u8 if valid_mask is None else colors_u8[valid_mask]
        mode = self._session_mode()
        aligned_color_points: np.ndarray | None = None
        aligned_colors: np.ndarray | None = None
        with self._map_cloud_lock:
            has_cache = self._map_cache.has_points_unlocked()
            if authoritative:
                if replace_snapshot:
                    # Native mapd snapshots already have their own voxel resolution.
                    # Preserve their surfaces independently of the scan cache voxel size.
                    if len(pts) > self._map_viewer_max_points:
                        clean_indices: np.ndarray | None = np.linspace(
                            0, len(pts) - 1, self._map_viewer_max_points, dtype=np.int64,
                        )
                        clean_pts = pts[clean_indices]
                    else:
                        clean_indices = None
                        clean_pts = pts
                else:
                    clean_pts, clean_indices = self.voxel_downsample_with_indices(
                        pts,
                        self._map_voxel_size,
                    )
                if replace_snapshot or mode == "navigating" or not has_cache:
                    self.replace_map_points(clean_pts)
                    if point_colors is not None:
                        aligned_color_points = clean_pts
                        aligned_colors = (
                            point_colors if clean_indices is None else point_colors[clean_indices]
                        )
                else:
                    self.merge_map_points_incremental(clean_pts, replace_xy_columns=True)
            elif mode == "navigating" or not has_cache:
                sampled_pts, sampled_indices = self.voxel_downsample_with_indices(
                    pts,
                    self._map_voxel_size,
                )
                self.replace_map_points(sampled_pts)
                if point_colors is not None:
                    aligned_color_points = sampled_pts
                    aligned_colors = point_colors[sampled_indices]
            else:
                sampled_pts = self.voxel_downsample(pts, self._map_voxel_size)
                self.merge_map_points_incremental(sampled_pts)
                self._map_cache.record_hits(pts)

        # Source time belongs to the cached geometry, not the HTTP reader or WS throttle.
        source_stamp_s = _finite_float(getattr(cloud, "ts", None))
        self._map_source_stamp_s = source_stamp_s if source_stamp_s > 0 else _pkg().time.time()

        if not authoritative and map_frame_count % 2 != 0:
            return

        with self._map_cloud_lock:
            if not self._map_cache.has_points_unlocked():
                return
            cache_point_count = self._map_cache.point_count_unlocked()

        publish_ts = _pkg().time.time()
        if not (replace_snapshot and cache_point_count == 0) and not self.should_publish_view_cloud(
            mode=mode,
            replace_snapshot=replace_snapshot,
            cache_points=cache_point_count,
            now=publish_ts,
        ):
            return

        pts_all = self._map_cache.snapshot_points()
        if pts_all is None:
            return
        cache_point_count = int(len(pts_all))

        max_send = 60_000
        send_indices = None
        if replace_snapshot and len(pts_all) > max_send:
            send_indices = np.linspace(0, len(pts_all) - 1, max_send, dtype=np.int64)
            pts_send = pts_all[send_indices]
        elif len(pts_all) > max_send:
            scale = (len(pts_all) / max_send) ** (1 / 3)
            coarse_voxel = self._map_voxel_size * max(1.0, scale)
            pts_send = self.voxel_downsample(pts_all, coarse_voxel)
            if len(pts_send) > max_send:
                indices = np.linspace(0, len(pts_send) - 1, max_send, dtype=np.int64)
                pts_send = pts_send[indices]
        else:
            pts_send = pts_all

        z_min = z_max = None
        if len(pts_send) > 0:
            z_values = pts_send[:, 2]
            z_min = float(np.min(z_values))
            z_max = float(np.max(z_values))
        send_colors = None
        if (
            aligned_colors is not None
            and aligned_color_points is not None
            and len(pts_all) == len(aligned_colors)
            and (send_indices is not None or len(pts_send) == len(pts_all))
            and np.array_equal(pts_all, aligned_color_points)
        ):
            send_colors = aligned_colors[send_indices] if send_indices is not None else aligned_colors
        frame_id = (
            self._viewer_frame_id
            or normalize_frame_id(getattr(cloud, "frame_id", None))
            or topic_default_frame_id(TOPICS.map_cloud)
        )
        stamp_s = self._map_source_stamp_s
        wire_sequence = self._next_wire_sequence("map")
        buf = encode_pointcloud(
            pts_send,
            colors=send_colors,
            frame_id=frame_id,
            epoch=self._scene_epoch,
            stamp_s=stamp_s,
            sequence=wire_sequence,
            stream_kind="map",
        )
        seq = self.publish_cloud_frame(
            buf,
            metadata={
                "point_count": int(len(pts_send)),
                "cache_points": cache_point_count,
                "source": source,
                "frame_id": frame_id,
                "epoch": self._scene_epoch,
                "wire_sequence": wire_sequence,
                "stamp_s": stamp_s,
                "clean_layer": bool(authoritative),
                "semantic_colors": bool(send_colors is not None),
                "session_mode": mode,
                "z_min": z_min,
                "z_max": z_max,
            },
        )
        self._push_event(
            {
                "type": "map_cloud",
                "count": int(len(pts_send)),
                "seq": seq,
                "bytes": len(buf),
                "source": source,
                "clean_layer": bool(authoritative),
                "semantic_colors": bool(send_colors is not None),
                "z_min": z_min,
                "z_max": z_max,
            }
        )
        self._last_view_cloud_publish_ts = publish_ts
        self._last_view_cloud_publish_cache_points = cache_point_count

    def should_publish_view_cloud(self, *, mode: str, cache_points: int, now: float, replace_snapshot: bool = False) -> bool:
        last_ts = self._last_view_cloud_publish_ts
        if last_ts <= 0.0:
            return True
        elapsed = max(0.0, now - last_ts)
        if elapsed < self._cloud_viewer_min_interval_s:
            return False
        if not replace_snapshot and mode in ("mapping", "exploring"):
            delta = cache_points - self._last_view_cloud_publish_cache_points
            if delta < self._cloud_viewer_min_point_delta and elapsed < self._cloud_viewer_force_interval_s:
                return False
        return True

"""Elevation, occupancy, and ground-diagnostic raster grid contracts."""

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

_MAX_BROWSER_CLOUD_POINTS = 1_000_000
_MAX_BROWSER_ELEVATION_CELLS = 131_072
_MAX_BROWSER_OCCUPANCY_CELLS = 131_072
_MAX_BROWSER_GROUND_DIAGNOSTIC_CELLS = 131_072
_ELEVATION_MIN_INTERVAL_S = 1.0

from .native_ops import _LtMinZDownsampleStats, _LtOccupancyGridSummary, _native_viewer_ops_lib
from .semantic_layers import _browser_epoch_fields

def _is_elevation_layer(layer: dict[str, Any], layer_type: str) -> bool:
    layer_id = str(layer.get("id") or layer.get("name") or "").strip().lower()
    topic = str(layer.get("topic") or "").strip()
    normalized_type = layer_type.strip().lower()
    return normalized_type in {"grid", "elevation"} and (layer_id == "maps.elevation" or topic == TOPICS.maps_elevation)


def _is_occupancy_layer(layer: dict[str, Any], layer_type: str) -> bool:
    return layer_type.strip().lower() in {"grid", "occupancy"} and (
        str(layer.get("id") or "").strip().lower() == "maps.occupancy"
        or layer.get("topic") == TOPICS.maps_occupancy
    )


def _is_ground_diagnostic_layer(layer: dict[str, Any], layer_type: str) -> bool:
    return layer_type.strip().lower() == "grid" and str(
        layer.get("id") or ""
    ).strip().lower() in {
        "maps.ground_height",
        "maps.ground_roughness",
        "maps.ground_support",
    }


def _finite_float(value: Any, default: float = 0.0) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return default
    return result if np.isfinite(result) else default


def _int_or_none(value: Any) -> int | None:
    if value is None or isinstance(value, bool):
        return None
    try:
        return int(value)
    except (TypeError, ValueError, OverflowError):
        return None


def _origin_xyz_yaw(layer: dict[str, Any], metadata: dict[str, Any]) -> tuple[list[float], float]:
    raw_origin = layer.get("origin", metadata.get("origin", [0.0, 0.0]))
    yaw = _finite_float(layer.get("yaw", metadata.get("yaw", 0.0)))
    if isinstance(raw_origin, dict):
        origin = [
            _finite_float(raw_origin.get("x", raw_origin.get("origin_x", 0.0))),
            _finite_float(raw_origin.get("y", raw_origin.get("origin_y", 0.0))),
            _finite_float(raw_origin.get("z", raw_origin.get("origin_z", 0.0))),
        ]
        if "yaw" in raw_origin:
            yaw = _finite_float(raw_origin.get("yaw"), yaw)
        elif any(key in raw_origin for key in ("qx", "qy", "qz", "qw")):
            qx = _finite_float(raw_origin.get("qx", 0.0))
            qy = _finite_float(raw_origin.get("qy", 0.0))
            qz = _finite_float(raw_origin.get("qz", 0.0))
            qw = _finite_float(raw_origin.get("qw", 1.0), 1.0)
            yaw = math.atan2(
                2.0 * (qw * qz + qx * qy),
                1.0 - 2.0 * (qy * qy + qz * qz),
            )
        return origin, yaw
    if isinstance(raw_origin, (list, tuple)) and len(raw_origin) >= 2:
        return [
            _finite_float(raw_origin[0]),
            _finite_float(raw_origin[1]),
            _finite_float(raw_origin[2]) if len(raw_origin) >= 3 else 0.0,
        ], yaw
    return [0.0, 0.0, 0.0], yaw


def _grid_downsample_factor(rows: int, cols: int, max_cells: int) -> int:
    if rows * cols <= max_cells:
        return 1
    low = 1
    high = max(rows, cols)
    while low < high:
        candidate = (low + high) // 2
        sampled_rows = (rows + candidate - 1) // candidate
        sampled_cols = (cols + candidate - 1) // candidate
        if sampled_rows * sampled_cols <= max_cells:
            high = candidate
        else:
            low = candidate + 1
    return low


def _downsample_min_observed_z_stats(
    source: np.ndarray,
    factor: int,
) -> tuple[np.ndarray, int, float | None, float | None]:
    """Coarsen a min-Z raster and return `(sampled, valid_count, min_z, max_z)`."""
    native = _native_viewer_ops_lib()
    if native is not None and sys.byteorder == "little" and factor >= 1:
        src_f32 = np.ascontiguousarray(source, dtype="<f4")
        if src_f32.ndim == 2 and src_f32.shape[0] > 0 and src_f32.shape[1] > 0:
            rows, cols = int(src_f32.shape[0]), int(src_f32.shape[1])
            out_rows = (rows + factor - 1) // factor
            out_cols = (cols + factor - 1) // factor
            out = np.empty((out_rows, out_cols), dtype="<f4")
            stats = _LtMinZDownsampleStats()
            rc = native.downsample_min_z_f32(
                ctypes.c_void_p(src_f32.ctypes.data),
                ctypes.c_uint32(rows),
                ctypes.c_uint32(cols),
                ctypes.c_uint32(factor),
                ctypes.c_void_p(out.ctypes.data),
                ctypes.c_size_t(out_rows * out_cols),
                ctypes.byref(stats),
            )
            if rc == 0:
                valid_count = int(stats.valid_count)
                min_z = float(stats.min_z) if stats.has_valid else None
                max_z = float(stats.max_z) if stats.has_valid else None
                return out, valid_count, min_z, max_z

    values = np.array(source, dtype="<f4", order="C", copy=True)
    values[~np.isfinite(values)] = np.float32(np.inf)
    if factor > 1:
        row_starts = np.arange(0, values.shape[0], factor)
        col_starts = np.arange(0, values.shape[1], factor)
        values = np.minimum.reduceat(values, row_starts, axis=0)
        values = np.minimum.reduceat(values, col_starts, axis=1)
    finite = np.isfinite(values)
    values[~finite] = np.float32(np.nan)
    sampled = np.ascontiguousarray(values, dtype="<f4")
    finite_values = sampled[finite]
    valid_count = int(finite_values.size)
    min_z = float(finite_values.min()) if valid_count else None
    max_z = float(finite_values.max()) if valid_count else None
    return sampled, valid_count, min_z, max_z


def _downsample_min_observed_z(source: np.ndarray, factor: int) -> np.ndarray:
    """Coarsen a min-Z raster without changing its minimum-observation meaning."""
    sampled, _, _, _ = _downsample_min_observed_z_stats(source, factor)
    return sampled


def _downsample_occupancy_cells(
    source: np.ndarray,
    rows: int,
    cols: int,
    max_cells: int,
) -> tuple[np.ndarray, int, int, int, int] | None:
    """Validate occupancy values in `{-1, 0, 100}`, coarsen, and return cell counts."""
    native = _native_viewer_ops_lib()
    if native is not None and sys.byteorder == "little":
        arr: np.ndarray | None = None
        native_fn = None
        if source.dtype == np.int8:
            arr = np.ascontiguousarray(source, dtype=np.int8)
            native_fn = native.occupancy_i8
        elif source.dtype == np.float32:
            arr = np.ascontiguousarray(source, dtype=np.float32)
            native_fn = native.occupancy_f32
        elif source.dtype in (
            np.float64,
            np.int16,
            np.int32,
            np.int64,
            np.uint8,
            np.uint16,
            np.uint32,
            np.uint64,
        ):
            arr = np.ascontiguousarray(source, dtype=np.float64)
            native_fn = native.occupancy_f64

        if arr is not None and native_fn is not None:
            factor = int(
                native.grid_downsample_factor(
                    ctypes.c_uint32(rows),
                    ctypes.c_uint32(cols),
                    ctypes.c_uint32(max_cells),
                )
            )
            out_rows = (rows + factor - 1) // factor
            out_cols = (cols + factor - 1) // factor
            sampled = np.empty((out_rows, out_cols), dtype=np.int8)
            summary = _LtOccupancyGridSummary()
            rc = native_fn(
                ctypes.c_void_p(arr.ctypes.data),
                ctypes.c_uint32(rows),
                ctypes.c_uint32(cols),
                ctypes.c_uint32(max_cells),
                ctypes.c_void_p(sampled.ctypes.data),
                ctypes.c_size_t(out_rows * out_cols),
                ctypes.byref(summary),
            )
            if rc == 0:
                return (
                    sampled,
                    int(summary.factor),
                    int(summary.unknown_count),
                    int(summary.free_count),
                    int(summary.occupied_count),
                )
            if rc == -5:
                return None

    if not np.all((source == -1) | (source == 0) | (source == 100)):
        return None
    factor = _grid_downsample_factor(rows, cols, max_cells)
    occupied = source == 100
    free = source == 0
    if factor > 1:
        row_starts = np.arange(0, rows, factor)
        col_starts = np.arange(0, cols, factor)
        occupied = np.logical_or.reduceat(occupied, row_starts, axis=0)
        occupied = np.logical_or.reduceat(occupied, col_starts, axis=1)
        free = np.logical_and.reduceat(free, row_starts, axis=0)
        free = np.logical_and.reduceat(free, col_starts, axis=1)
        # A partial edge block extends beyond the observed source window.
        if rows % factor:
            free[-1, :] = False
        if cols % factor:
            free[:, -1] = False
    sampled = np.where(occupied, 100, np.where(free, 0, -1)).astype(np.int8)
    return (
        sampled,
        factor,
        int(np.count_nonzero(sampled == -1)),
        int(np.count_nonzero(sampled == 0)),
        int(np.count_nonzero(sampled == 100)),
    )


def _raster_source_shape(layer: dict[str, Any]) -> tuple[int, int] | None:
    metadata = layer.get("metadata")
    metadata = metadata if isinstance(metadata, dict) else {}
    declared_rows = _int_or_none(metadata.get("height", layer.get("source_rows")))
    declared_cols = _int_or_none(metadata.get("width", layer.get("source_cols")))
    raw_grid = layer.get("grid")
    if raw_grid is None:
        if declared_rows is None or declared_cols is None or declared_rows <= 0 or declared_cols <= 0:
            return None
        return declared_rows, declared_cols
    try:
        source = np.asarray(raw_grid)
    except (TypeError, ValueError, OverflowError):
        return None
    if source.ndim != 2 or source.shape[0] <= 0 or source.shape[1] <= 0:
        return None
    rows, cols = int(source.shape[0]), int(source.shape[1])
    if declared_rows is not None and declared_rows != rows:
        return None
    if declared_cols is not None and declared_cols != cols:
        return None
    return rows, cols


def _occupancy_grid_contract(layer: dict[str, Any], frame: dict[str, Any]) -> dict[str, Any] | None:
    """Expose observed occupancy without promoting unknown cells to free space."""
    metadata = layer.get("metadata")
    metadata = metadata if isinstance(metadata, dict) else {}
    frame_metadata = frame.get("metadata")
    frame_metadata = frame_metadata if isinstance(frame_metadata, dict) else {}
    shape = _raster_source_shape(layer)
    if shape is None or layer.get("grid") is None:
        return None
    try:
        source = np.asarray(layer["grid"])
        rows, cols = shape
        downsampled = _downsample_occupancy_cells(source, rows, cols, _MAX_BROWSER_OCCUPANCY_CELLS)
        if downsampled is None:
            return None
        sampled, factor, unknown_count, free_count, occupied_count = downsampled
    except (TypeError, ValueError, OverflowError):
        return None

    stamp_s = _finite_float(layer.get("source_stamp_s", layer.get("stamp_s", layer.get("ts", frame.get("ts")))))
    resolution = _finite_float(layer.get("resolution", metadata.get("resolution")))
    frame_id = str(layer.get("frame_id") or frame.get("frame_id") or "").strip()
    producer_boot_id = str(
        layer.get("producer_boot_id", metadata.get("producer_boot_id", frame_metadata.get("producer_boot_id", "")))
        or ""
    ).strip()
    if stamp_s <= 0 or resolution <= 0 or not frame_id or not producer_boot_id:
        return None
    identity: dict[str, int] = {}
    for key in ("reset_epoch", "generation", "observation_sequence"):
        raw = layer.get(key, metadata.get(key, frame_metadata.get(key)))
        value = _int_or_none(raw)
        if value is None or value < 0 or value != raw:
            return None
        identity[key] = value
    raw_origin = layer.get("origin", metadata.get("origin"))
    if isinstance(raw_origin, dict):
        origin_values = list(raw_origin.values())
    elif isinstance(raw_origin, (list, tuple)) and len(raw_origin) >= 2:
        origin_values = list(raw_origin)
    else:
        return None
    if not origin_values or not all(math.isfinite(_finite_float(value, math.nan)) for value in origin_values):
        return None
    raw_yaw = layer.get("yaw", metadata.get("yaw", 0.0))
    if not math.isfinite(_finite_float(raw_yaw, math.nan)):
        return None
    origin, yaw = _origin_xyz_yaw(layer, metadata)
    return {
        **{key: str(layer[key]) for key in ("id", "type", "layer_type", "topic", "source") if key in layer},
        **identity,
        "frame_id": frame_id,
        "producer_boot_id": producer_boot_id,
        "stamp_s": stamp_s,
        "live": bool(layer.get("live", metadata.get("live", frame_metadata.get("live", False)))),
        "encoding": "int8",
        "value_semantics": (
            "ground_relative_surface_not_traversability"
            if layer.get("id") == "maps.surface_projection"
            else "height_band_occupancy_not_traversability"
        ),
        "scope": "rolling_window",
        "grid_b64": base64.b64encode(sampled.tobytes(order="C")).decode("ascii"),
        "rows": int(sampled.shape[0]),
        "cols": int(sampled.shape[1]),
        "resolution": resolution * factor,
        "origin": origin,
        "yaw": yaw,
        "downsample_factor": factor,
        "source_rows": rows,
        "source_cols": cols,
        "unknown_count": unknown_count,
        "free_count": free_count,
        "occupied_count": occupied_count,
        "payload": "inline",
        "retain_previous": False,
    }


def _elevation_layer_metadata(
    layer: dict[str, Any],
    frame: dict[str, Any],
    *,
    now: float,
) -> dict[str, Any]:
    metadata = layer.get("metadata")
    metadata = metadata if isinstance(metadata, dict) else {}
    frame_metadata = frame.get("metadata")
    frame_metadata = frame_metadata if isinstance(frame_metadata, dict) else {}
    origin, yaw = _origin_xyz_yaw(layer, metadata)
    source_stamp_s = _finite_float(
        layer.get(
            "source_stamp_s",
            layer.get("stamp_s", layer.get("ts", frame.get("ts", now))),
        ),
        now,
    )
    source_shape = _raster_source_shape(layer)
    source_rows, source_cols = source_shape if source_shape is not None else (None, None)
    factor = 1
    if source_rows and source_cols and source_rows > 0 and source_cols > 0:
        factor = _grid_downsample_factor(
            source_rows,
            source_cols,
            _MAX_BROWSER_ELEVATION_CELLS,
        )
    resolution = _finite_float(layer.get("resolution", metadata.get("resolution", 0.0)))
    item: dict[str, Any] = {
        "encoding": "float32_le",
        "semantic": "min_observed_z_not_ground",
        "value_semantics": "min_observed_z_not_ground",
        "origin": origin,
        "yaw": yaw,
        "resolution": resolution * factor,
        "frame_id": str(layer.get("frame_id") or frame.get("frame_id") or ""),
        "producer_boot_id": str(
            layer.get(
                "producer_boot_id",
                metadata.get("producer_boot_id", frame_metadata.get("producer_boot_id", "")),
            )
            or ""
        ).strip(),
        "stamp_s": source_stamp_s,
        "source_stamp_s": source_stamp_s,
        "age_s_at_emit": max(0.0, now - source_stamp_s),
        "generation": _int_or_none(
            layer.get("generation", metadata.get("generation", frame_metadata.get("generation")))
        ),
        "reset_epoch": _int_or_none(
            layer.get("reset_epoch", metadata.get("reset_epoch", frame_metadata.get("reset_epoch")))
        ),
        "observation_sequence": _int_or_none(
            layer.get(
                "observation_sequence",
                metadata.get("observation_sequence", frame_metadata.get("observation_sequence")),
            )
        ),
        "live": bool(layer.get("live", metadata.get("live", frame_metadata.get("live", False)))),
        "downsample_factor": factor,
    }
    if source_rows and source_cols and source_rows > 0 and source_cols > 0:
        item.update(
            {
                "rows": (source_rows + factor - 1) // factor,
                "cols": (source_cols + factor - 1) // factor,
                "source_rows": source_rows,
                "source_cols": source_cols,
            }
        )
    return item


def _elevation_grid_contract(
    layer: dict[str, Any],
    event_layer: dict[str, Any],
    contract_metadata: dict[str, Any],
) -> dict[str, Any] | None:
    raw_grid = layer.get("grid")
    if raw_grid is None:
        return None
    try:
        source = np.asarray(raw_grid)
        source_shape = _raster_source_shape(layer)
        if source_shape is None or tuple(source.shape) != source_shape:
            return None
        source_rows, source_cols = source_shape
        factor = _grid_downsample_factor(
            source_rows,
            source_cols,
            _MAX_BROWSER_ELEVATION_CELLS,
        )
        sampled, valid_count, min_z, max_z = _downsample_min_observed_z_stats(source, factor)
    except (TypeError, ValueError, OverflowError):
        return None

    grid_b64 = base64.b64encode(sampled.tobytes(order="C")).decode("ascii")
    metadata = layer.get("metadata")
    metadata = metadata if isinstance(metadata, dict) else {}
    source_resolution = _finite_float(layer.get("resolution", metadata.get("resolution", 0.0)))
    item = dict(event_layer)
    item.update(contract_metadata)
    item.update(
        {
            "grid_b64": grid_b64,
            "rows": int(sampled.shape[0]),
            "cols": int(sampled.shape[1]),
            "resolution": source_resolution * factor,
            "valid_count": valid_count,
            "min_z": min_z,
            "max_z": max_z,
            "downsample_factor": factor,
            "source_rows": source_rows,
            "source_cols": source_cols,
        }
    )
    return item


def _omit_elevation_payload(
    layer: dict[str, Any],
    *,
    reason: str,
    retain_previous: bool,
) -> dict[str, Any]:
    layer.pop("grid_b64", None)
    layer.update(
        {
            "payload": "omitted",
            "reason": reason,
            "retain_previous": retain_previous,
            "retention_scope": "same_elevation_cohort",
        }
    )
    return layer


def _ground_diagnostic_grid_contract(
    layer: dict[str, Any], frame: dict[str, Any], *, now: float,
) -> dict[str, Any] | None:
    """Expose local geometric-fit diagnostics without inventing confidence."""
    metadata = layer.get("metadata")
    metadata = metadata if isinstance(metadata, dict) else {}
    frame_metadata = frame.get("metadata")
    frame_metadata = frame_metadata if isinstance(frame_metadata, dict) else {}
    name = str(layer.get("id") or "").strip().lower()
    semantics = {
        "maps.ground_height": "local_surface_fit_height_m",
        "maps.ground_roughness": "local_surface_fit_residual_rms_m",
        "maps.ground_support": "distinct_fine_xy_support_count",
    }.get(name)
    if semantics is None or layer.get("grid") is None:
        return None
    source_shape = _raster_source_shape(layer)
    if source_shape is None:
        return None
    rows, cols = source_shape
    if rows * cols > _MAX_BROWSER_GROUND_DIAGNOSTIC_CELLS:
        return None
    try:
        values = np.ascontiguousarray(np.asarray(layer["grid"], dtype="<f4"))
    except (TypeError, ValueError, OverflowError):
        return None
    if values.ndim != 2 or tuple(values.shape) != source_shape:
        return None
    resolution = _finite_float(layer.get("resolution", metadata.get("resolution", 0.0)))
    source_stamp_s = _finite_float(
        layer.get("source_stamp_s", layer.get("stamp_s", layer.get("ts", frame.get("ts", now)))),
        now,
    )
    origin, yaw = _origin_xyz_yaw(layer, metadata)
    frame_id = str(layer.get("frame_id") or frame.get("frame_id") or "").strip()
    producer_boot_id = str(
        layer.get("producer_boot_id", metadata.get("producer_boot_id", frame_metadata.get("producer_boot_id", "")))
        or ""
    ).strip()
    if source_stamp_s <= 0 or resolution <= 0 or not frame_id or not producer_boot_id:
        return None
    identity: dict[str, int] = {}
    for key in ("reset_epoch", "generation", "observation_sequence"):
        value = _int_or_none(layer.get(key, metadata.get(key, frame_metadata.get(key))))
        if value is None or value < 0:
            return None
        identity[key] = value
    if not all(math.isfinite(value) for value in (*origin, yaw)):
        return None
    return {
        **{key: str(layer[key]) for key in ("id", "type", "layer_type", "topic", "source") if key in layer},
        **identity,
        "frame_id": frame_id,
        "producer_boot_id": producer_boot_id,
        "stamp_s": source_stamp_s,
        "live": bool(layer.get("live", metadata.get("live", frame_metadata.get("live", False)))),
        "encoding": "float32_le",
        "value_semantics": semantics,
        "scope": "rolling_window",
        "grid_b64": base64.b64encode(values.tobytes(order="C")).decode("ascii"),
        "rows": rows,
        "cols": cols,
        "resolution": resolution,
        "origin": origin,
        "yaw": yaw,
        "valid_count": int(np.count_nonzero(np.isfinite(values))),
        "downsample_factor": 1,
        "payload": "inline",
        "retain_previous": False,
    }


def _env_float(name: str, default: float) -> float:
    try:
        return float(os.environ.get(name, default))
    except (TypeError, ValueError):
        return default


def _filter_valid_xyz(points: np.ndarray, abs_limit_m: float) -> tuple[np.ndarray, np.ndarray | None]:
    """Return finite, in-bounds (N, 3) float32 points without copying clean clouds."""
    if points.ndim == 2 and points.shape[1] == 3 and points.dtype == np.float32:
        raw_pts = points
    else:
        raw_pts = np.asarray(points[:, :3], dtype=np.float32)
    if len(raw_pts) == 0:
        return raw_pts, None
    # NumPy min/max propagate NaN/Inf, so both comparisons fail if any value is non-finite or out of range.
    if float(raw_pts.min()) > -abs_limit_m and float(raw_pts.max()) < abs_limit_m:
        return raw_pts, None
    valid = (np.abs(raw_pts) < abs_limit_m).all(axis=1)
    return raw_pts[valid], valid


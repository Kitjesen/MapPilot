"""Point-cloud viewer cache and WebSocket fan-out service.

GatewayModule owns HTTP routing and session state.  This service owns the
browser-facing point-cloud buffers: accumulated map cache, current scan cache,
binary fan-out queues, and reset/debug snapshots.
"""

from __future__ import annotations

import asyncio
import base64
import ctypes
import math
import os
import sys
import threading
import time
from functools import lru_cache
from typing import Any, Callable

from gateway.services.cloud_scene_cache import CloudSceneCache
from gateway.services.cloud_ws import CloudSubscription, CloudWs
from gateway.services.traffic import DEFAULT_CLOUD_QUEUE_MAXSIZE
from message.topics import TOPICS
from runtime.msgs.map import MapObservationFrame
from runtime.msgs.numpy_compat import np
from runtime.msgs.sensor import PointCloud2
from runtime.tf.frames import normalize_frame_id, runtime_topic_allowed_frame_ids, topic_default_frame_id
from runtime.utils.binary_codec import encode_pointcloud, load_pointcloud_codec_cdll

_MAX_BROWSER_CLOUD_POINTS = 1_000_000
_MAX_BROWSER_ELEVATION_CELLS = 131_072
_MAX_BROWSER_OCCUPANCY_CELLS = 131_072
_MAX_BROWSER_GROUND_DIAGNOSTIC_CELLS = 131_072
_ELEVATION_MIN_INTERVAL_S = 1.0


class _LtMinZDownsampleStats(ctypes.Structure):
    _fields_ = [
        ("out_rows", ctypes.c_uint32),
        ("out_cols", ctypes.c_uint32),
        ("valid_count", ctypes.c_uint32),
        ("has_valid", ctypes.c_uint32),
        ("min_z", ctypes.c_float),
        ("max_z", ctypes.c_float),
    ]


class _LtOccupancyGridSummary(ctypes.Structure):
    _fields_ = [
        ("out_rows", ctypes.c_uint32),
        ("out_cols", ctypes.c_uint32),
        ("factor", ctypes.c_uint32),
        ("unknown_count", ctypes.c_uint32),
        ("free_count", ctypes.c_uint32),
        ("occupied_count", ctypes.c_uint32),
    ]


class _NativeViewerOpsLib:
    """ctypes binding for viewer raster and semantic ops in `lingtu_pointcloud_codec`."""

    def __init__(self, lib: ctypes.CDLL) -> None:
        self._lib = lib

        self.grid_downsample_factor = lib.lt_grid_downsample_factor
        self.grid_downsample_factor.argtypes = [
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_uint32,
        ]
        self.grid_downsample_factor.restype = ctypes.c_uint32

        self.downsample_min_z_f32 = lib.lt_downsample_min_observed_z_f32
        self.downsample_min_z_f32.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_void_p,
            ctypes.c_size_t,
            ctypes.POINTER(_LtMinZDownsampleStats),
        ]
        self.downsample_min_z_f32.restype = ctypes.c_int

        occ_argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_void_p,
            ctypes.c_size_t,
            ctypes.POINTER(_LtOccupancyGridSummary),
        ]
        self.occupancy_f32 = lib.lt_occupancy_grid_downsample_f32
        self.occupancy_f32.argtypes = occ_argtypes
        self.occupancy_f32.restype = ctypes.c_int

        self.occupancy_i8 = lib.lt_occupancy_grid_downsample_i8
        self.occupancy_i8.argtypes = occ_argtypes
        self.occupancy_i8.restype = ctypes.c_int

        self.occupancy_f64 = lib.lt_occupancy_grid_downsample_f64
        self.occupancy_f64.argtypes = occ_argtypes
        self.occupancy_f64.restype = ctypes.c_int

        self.semantic_colors_i32 = lib.lt_semantic_colors_rgb_i32
        self.semantic_colors_i32.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_void_p,
            ctypes.c_uint32,
        ]
        self.semantic_colors_i32.restype = ctypes.c_int


def _native_codec_disabled() -> bool:
    return (
        os.environ.get("LINGTU_POINTCLOUD_CODEC_DISABLE") in ("1", "true", "TRUE")
        or os.environ.get("LINGTU_DISABLE_NATIVE_CODEC") in ("1", "true", "TRUE")
    )


@lru_cache(maxsize=1)
def _load_native_viewer_ops_lib() -> _NativeViewerOpsLib | None:
    lib = load_pointcloud_codec_cdll()
    if lib is None or getattr(lib, "lt_downsample_min_observed_z_f32", None) is None:
        return None
    try:
        return _NativeViewerOpsLib(lib)
    except AttributeError:
        return None


def _native_viewer_ops_lib() -> _NativeViewerOpsLib | None:
    if _native_codec_disabled():
        return None
    return _load_native_viewer_ops_lib()


def _as_layer_dict(layer: Any) -> dict[str, Any] | None:
    if isinstance(layer, dict):
        return dict(layer)
    to_dict = getattr(layer, "to_dict", None)
    if callable(to_dict):
        try:
            value = to_dict()
        except TypeError:
            value = to_dict(include_payload=True)
        if isinstance(value, dict):
            return dict(value)
    return None


def _browser_epoch_fields(fields: dict[str, Any]) -> dict[str, Any]:
    """Keep the native uint64 epoch exact across the browser JSON boundary."""
    result = dict(fields)
    epoch = result.get("reset_epoch")
    if isinstance(epoch, int) and not isinstance(epoch, bool):
        result["reset_epoch"] = str(epoch)
    return result


def _finite_label(value: Any) -> int | None:
    try:
        label = int(value)
    except (TypeError, ValueError):
        return None
    if 0 <= label <= 0xFFFF:
        return label
    return None


def _parse_color(value: Any) -> tuple[int, int, int] | None:
    if isinstance(value, str):
        raw = value.strip()
        if raw.startswith("#"):
            raw = raw[1:]
        if len(raw) == 6:
            try:
                return (
                    int(raw[0:2], 16),
                    int(raw[2:4], 16),
                    int(raw[4:6], 16),
                )
            except ValueError:
                return None
        return None
    if isinstance(value, (list, tuple)) and len(value) >= 3:
        try:
            rgb = [float(value[0]), float(value[1]), float(value[2])]
        except (TypeError, ValueError):
            return None
        if all(0.0 <= channel <= 1.0 for channel in rgb):
            return tuple(int(round(channel * 255.0)) for channel in rgb)  # type: ignore[return-value]
        if all(0.0 <= channel <= 255.0 for channel in rgb):
            return tuple(int(round(channel)) for channel in rgb)  # type: ignore[return-value]
    return None


def _palette_entries(raw: Any) -> dict[int, dict[str, Any]]:
    if not isinstance(raw, dict):
        return {}
    entries: dict[int, dict[str, Any]] = {}
    for key, value in raw.items():
        label = _finite_label(key)
        if label is None:
            continue
        if isinstance(value, dict):
            color = _parse_color(value.get("color") or value.get("rgb") or value.get("hex"))
            name = value.get("name") or value.get("label")
        else:
            color = _parse_color(value)
            name = None
        item: dict[str, Any] = {}
        if color is not None:
            item["color"] = "#{:02x}{:02x}{:02x}".format(*color)
        if name is not None:
            item["name"] = str(name)
        if item:
            entries[label] = item
    return entries


def _fallback_label_color(label: int) -> tuple[int, int, int]:
    hue = ((label * 47) % 360) / 360.0
    x = (1.0 - abs((hue * 6.0) % 2.0 - 1.0)) * 0.75
    if hue < 1 / 6:
        r, g, b = 0.75, x, 0.18
    elif hue < 2 / 6:
        r, g, b = x, 0.75, 0.18
    elif hue < 3 / 6:
        r, g, b = 0.18, 0.75, x
    elif hue < 4 / 6:
        r, g, b = 0.18, x, 0.75
    elif hue < 5 / 6:
        r, g, b = x, 0.18, 0.75
    else:
        r, g, b = 0.75, 0.18, x
    return int(r * 255), int(g * 255), int(b * 255)


@lru_cache(maxsize=1)
def _fallback_color_lut() -> np.ndarray:
    return np.array(
        [_fallback_label_color(i) for i in range(360)],
        dtype=np.uint8,
    )


def _parse_label_array(raw_labels: Any, point_count: int) -> np.ndarray | None:
    if isinstance(raw_labels, np.ndarray):
        if raw_labels.ndim != 1 or len(raw_labels) != point_count:
            return None
        if np.issubdtype(raw_labels.dtype, np.integer) or raw_labels.dtype == np.bool_:
            if point_count == 0:
                return np.empty((0,), dtype=np.int32)
            if int(raw_labels.min()) < 0 or int(raw_labels.max()) > 0xFFFF:
                return None
            return raw_labels.astype(np.int32, copy=False)
        if np.issubdtype(raw_labels.dtype, np.floating):
            if point_count == 0:
                return np.empty((0,), dtype=np.int32)
            if not np.isfinite(raw_labels).all():
                return None
            trunc = np.trunc(raw_labels)
            if float(trunc.min()) < 0.0 or float(trunc.max()) > 65535.0:
                return None
            return trunc.astype(np.int32)
        raw_seq: Any = raw_labels.tolist()
    elif isinstance(raw_labels, (list, tuple)):
        if len(raw_labels) != point_count:
            return None
        if point_count == 0:
            return np.empty((0,), dtype=np.int32)
        arr = np.asarray(raw_labels)
        if arr.ndim == 1 and (np.issubdtype(arr.dtype, np.integer) or arr.dtype == np.bool_):
            if int(arr.min()) < 0 or int(arr.max()) > 0xFFFF:
                return None
            return arr.astype(np.int32, copy=False)
        if arr.ndim == 1 and np.issubdtype(arr.dtype, np.floating):
            if not np.isfinite(arr).all():
                return None
            trunc = np.trunc(arr)
            if float(trunc.min()) < 0.0 or float(trunc.max()) > 65535.0:
                return None
            return trunc.astype(np.int32)
        raw_seq = raw_labels
    else:
        return None

    labels: list[int] = []
    for item in raw_seq:
        label = _finite_label(item)
        if label is None:
            return None
        labels.append(label)
    return np.asarray(labels, dtype=np.int32)


def _parse_confidence_array(raw_confidence: Any, point_count: int) -> np.ndarray | None:
    if isinstance(raw_confidence, np.ndarray):
        if raw_confidence.ndim != 1 or len(raw_confidence) != point_count:
            return None
    elif isinstance(raw_confidence, (list, tuple)):
        if len(raw_confidence) != point_count:
            return None
    else:
        return None

    if point_count == 0:
        return np.empty((0,), dtype=np.float64)
    try:
        conf = np.asarray(raw_confidence, dtype=np.float64)
    except (TypeError, ValueError):
        parsed: list[float] = []
        seq = raw_confidence.tolist() if isinstance(raw_confidence, np.ndarray) else raw_confidence
        for item in seq:
            try:
                value = float(item)
            except (TypeError, ValueError):
                value = 0.0
            parsed.append(max(0.0, min(1.0, value)) if np.isfinite(value) else 0.0)
        return np.asarray(parsed, dtype=np.float64)
    if conf.ndim != 1 or len(conf) != point_count:
        return None
    return np.where(np.isfinite(conf), np.clip(conf, 0.0, 1.0), 0.0)


def _semantic_layer_info(layer: dict[str, Any], point_count: int) -> dict[str, Any] | None:
    raw_labels = layer.get("labels")
    if raw_labels is None:
        raw_labels = layer.get("semantic_labels")
    if raw_labels is None:
        raw_labels = layer.get("label_ids")
    if raw_labels is None:
        return None
    labels = _parse_label_array(raw_labels, point_count)
    if labels is None:
        return None

    raw_confidence = layer.get("confidence")
    if raw_confidence is None:
        raw_confidence = layer.get("confidences")
    confidence = _parse_confidence_array(raw_confidence, point_count) if raw_confidence is not None else None

    palette = _palette_entries(layer.get("palette") or layer.get("label_palette"))
    return {
        "labels": labels,
        "confidence": confidence,
        "palette": palette,
        "taxonomy": layer.get("taxonomy") or layer.get("label_taxonomy"),
        "taxonomy_version": layer.get("taxonomy_version"),
    }


def _semantic_colors(info: dict[str, Any] | None) -> np.ndarray | None:
    if not info:
        return None
    raw_labels = info.get("labels")
    if isinstance(raw_labels, np.ndarray):
        labels_arr = raw_labels.astype(np.int32, copy=False)
    elif isinstance(raw_labels, list):
        labels_arr = np.asarray(raw_labels, dtype=np.int32)
    else:
        return None
    if len(labels_arr) == 0:
        return np.empty((0, 3), dtype=np.uint8)

    palette = info.get("palette") if isinstance(info.get("palette"), dict) else {}
    native = _native_viewer_ops_lib()
    if native is not None and labels_arr.ndim == 1:
        labels_c = np.ascontiguousarray(labels_arr, dtype=np.int32)
        pal_labels_list: list[int] = []
        pal_rgb_list: list[tuple[int, int, int]] = []
        if palette:
            seen_labels: set[int] = set()
            for raw_key in palette:
                try:
                    label = int(raw_key)
                except (TypeError, ValueError):
                    continue
                if label < -0x80000000 or label > 0x7FFFFFFF or label in seen_labels:
                    continue
                seen_labels.add(label)
                entry = palette.get(label) or palette.get(str(label))
                color = _parse_color(entry.get("color")) if isinstance(entry, dict) else None
                if color is not None:
                    pal_labels_list.append(label)
                    pal_rgb_list.append(color)
        if pal_labels_list:
            pal_labels = np.asarray(pal_labels_list, dtype=np.int32)
            pal_rgb = np.asarray(pal_rgb_list, dtype=np.uint8)
            pal_labels_ptr = pal_labels.ctypes.data
            pal_rgb_ptr = pal_rgb.ctypes.data
            pal_count = len(pal_labels_list)
        else:
            pal_labels_ptr = 0
            pal_rgb_ptr = 0
            pal_count = 0
        out = np.empty((len(labels_c), 3), dtype=np.uint8)
        rc = native.semantic_colors_i32(
            ctypes.c_void_p(labels_c.ctypes.data),
            ctypes.c_uint32(len(labels_c)),
            ctypes.c_void_p(pal_labels_ptr),
            ctypes.c_void_p(pal_rgb_ptr),
            ctypes.c_uint32(pal_count),
            ctypes.c_void_p(out.ctypes.data),
            ctypes.c_uint32(len(labels_c)),
        )
        if rc == 0:
            return out

    min_label = int(labels_arr.min())
    max_label = int(labels_arr.max())
    if min_label < 0 or max_label > 0xFFFF:
        colors = np.zeros((len(labels_arr), 3), dtype=np.uint8)
        for index, label in enumerate(labels_arr.tolist()):
            entry = (palette.get(label) or palette.get(str(label))) if palette else None
            color = _parse_color(entry.get("color")) if isinstance(entry, dict) else None
            colors[index] = color or _fallback_label_color(label)
        return colors

    lut_size = max_label + 1
    lut = _fallback_color_lut()[np.arange(lut_size, dtype=np.int32) % 360].copy()
    if palette:
        seen_labels = set()
        for raw_key in palette:
            label = _finite_label(raw_key)
            if label is None or label >= lut_size or label in seen_labels:
                continue
            seen_labels.add(label)
            entry = palette.get(label) or palette.get(str(label))
            color = _parse_color(entry.get("color")) if isinstance(entry, dict) else None
            if color is not None:
                lut[label] = color
    return lut[labels_arr]


def _semantic_event_layer(layer: dict[str, Any], info: dict[str, Any] | None) -> dict[str, Any]:
    item = {
        key: value
        for key, value in layer.items()
        if key
        not in {
            "payload",
            "cloud",
            "grid",
            "labels",
            "semantic_labels",
            "label_ids",
            "confidence",
            "confidences",
        }
    }
    item["has_labels"] = bool(info)
    if info:
        raw_labels = info.get("labels")
        if isinstance(raw_labels, np.ndarray):
            labels = raw_labels.tolist()
        elif isinstance(raw_labels, list):
            labels = raw_labels
        else:
            labels = []
        item["label_count"] = len(labels)
        item["labels"] = labels
        raw_confidence = info.get("confidence")
        if raw_confidence is not None:
            item["confidence"] = (
                raw_confidence.tolist() if isinstance(raw_confidence, np.ndarray) else raw_confidence
            )
        item["palette"] = info.get("palette") or {}
        item["taxonomy"] = info.get("taxonomy")
        item["taxonomy_version"] = info.get("taxonomy_version")
    return item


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


class CloudViewerService:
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

    def on_lidar_scan(self, cloud: PointCloud2) -> None:
        with self._scene_lock:
            self._on_lidar_scan_locked(cloud)

    def _on_lidar_scan_locked(self, cloud: PointCloud2) -> None:
        # Suppress duplicate raw lidar_scan only while registered MapObservations are live.
        if (
            self._last_observation_mono > 0.0
            and time.monotonic() - self._last_observation_mono < 1.5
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
            self._last_observation_mono = time.monotonic()
            if not self._scan_ws.has_subscribers():
                return
            frame_id = normalize_frame_id(frame.frame_id)
            if not self._is_scan_frame_id_compatible(frame_id):
                self._scan_incompatible_frame_drops += 1
                self._last_incompatible_scan_frame_id = frame_id
                return
            now = time.time()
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
        now = time.time()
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
        now = time.time()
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
        self._map_source_stamp_s = source_stamp_s if source_stamp_s > 0 else time.time()

        if not authoritative and map_frame_count % 2 != 0:
            return

        with self._map_cloud_lock:
            if not self._map_cache.has_points_unlocked():
                return
            cache_point_count = self._map_cache.point_count_unlocked()

        publish_ts = time.time()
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
                "stamp_s": time.time(),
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

        snapshot_ts = time.time()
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
            "latest_map_scene_age_s": round(max(0.0, time.time() - self._last_map_scene_ts), 3)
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

        now = time.time()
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

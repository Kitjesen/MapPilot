"""Semantic layer color palette, label parsing, and event projection helpers."""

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

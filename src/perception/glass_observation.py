"""Compact 2D glass observation extraction and Zenoh publication for GlassGuard."""

from __future__ import annotations

import logging
import math
import os
import time
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np

logger = logging.getLogger(__name__)

GLASS_OBSERVATION_SCHEMA = "glass_observation_v1"
GLASS_OBSERVATION_TOPIC = "rt/perception/glass_observation"
MAX_GLASS_INSTANCES = 16
MAX_MASK_W = 160
MAX_MASK_H = 120

_GLASS_LABELS = frozenset(
    {
        "glass",
        "glass_wall",
        "glass_door",
        "glass_partition",
        "glass_panel",
        "glass_window",
        "sliding_glass_door",
        "window",
        "windowpane",
        "transparent_barrier",
    }
)


def is_glass_label(label: str) -> bool:
    """Return True when a 2D detector label names a transparent glass barrier."""
    norm = str(label or "").strip().lower().replace(" ", "_").replace("-", "_")
    return norm in _GLASS_LABELS


def encode_mask_rle(
    mask: np.ndarray,
    *,
    max_w: int = MAX_MASK_W,
    max_h: int = MAX_MASK_H,
) -> tuple[int, int, tuple[int, ...]]:
    """Downsample a 2D binary mask and run-length encode alternating [0-run, 1-run, ...]."""
    arr = np.asarray(mask)
    if arr.ndim != 2 or arr.shape[0] < 3 or arr.shape[1] < 3:
        return 0, 0, ()
    h, w = int(arr.shape[0]), int(arr.shape[1])
    stride = max(1, math.ceil(w / max(1, max_w)), math.ceil(h / max(1, max_h)))
    sub = arr[::stride, ::stride] > 0
    sh, sw = int(sub.shape[0]), int(sub.shape[1])
    flat = sub.ravel()
    if not np.any(flat):
        return sw, sh, (flat.size,)
    changes = np.flatnonzero(flat[1:] != flat[:-1]) + 1
    starts = np.concatenate(([0], changes))
    ends = np.concatenate((changes, [flat.size]))
    lengths = (ends - starts).tolist()
    if bool(flat[0]):
        lengths.insert(0, 0)
    return sw, sh, tuple(int(v) for v in lengths)


@dataclass(frozen=True)
class GlassInstance2D:
    """One pre-projection 2D glass instance with bbox and optional compact RLE mask."""

    instance_id: int
    label: str
    confidence: float
    bbox: tuple[float, float, float, float]
    mask_w: int = 0
    mask_h: int = 0
    mask_rle: tuple[int, ...] = ()
    plane_3d: dict[str, Any] | None = None

    def to_wire(self) -> dict[str, Any]:
        entry: dict[str, Any] = {
            "id": self.instance_id,
            "label": self.label,
            "confidence": round(self.confidence, 4),
            "bbox": [round(v, 2) for v in self.bbox],
        }
        if self.mask_w >= 3 and self.mask_h >= 3 and self.mask_rle:
            entry["mask_w"] = self.mask_w
            entry["mask_h"] = self.mask_h
            entry["mask_rle"] = list(self.mask_rle)
        if self.plane_3d is not None:
            entry["plane_3d"] = dict(self.plane_3d)
        return entry


def extract_glass_instances(
    detections_2d: Sequence[Any],
    *,
    width: int,
    height: int,
) -> tuple[GlassInstance2D, ...]:
    """Extract raw 2D glass detections before RGB-D depth projection drops them."""
    if width < 3 or height < 3 or not detections_2d:
        return ()
    max_w = float(width)
    max_h = float(height)
    out: list[GlassInstance2D] = []
    for idx, det in enumerate(detections_2d):
        label = str(getattr(det, "label", "") or "")
        if not is_glass_label(label):
            continue
        conf_raw = getattr(det, "score", getattr(det, "confidence", 0.0))
        try:
            conf = float(conf_raw)
        except (TypeError, ValueError):
            continue
        if not math.isfinite(conf) or conf <= 0.0:
            continue
        bbox_raw = getattr(det, "bbox", None)
        if bbox_raw is None or len(bbox_raw) != 4:
            continue
        try:
            x0, y0, x1, y1 = (float(v) for v in bbox_raw)
        except (TypeError, ValueError):
            continue
        if not all(math.isfinite(v) for v in (x0, y0, x1, y1)):
            continue
        u0 = max(0.0, min(max_w, min(x0, x1)))
        u1 = max(0.0, min(max_w, max(x0, x1)))
        v0 = max(0.0, min(max_h, min(y0, y1)))
        v1 = max(0.0, min(max_h, max(y0, y1)))
        if (u1 - u0) < 8.0 * max_w / 640.0 or (v1 - v0) < 8.0 * max_h / 480.0:
            continue
        track_id = getattr(det, "track_id", None)
        inst_id = int(track_id) if isinstance(track_id, int) and track_id >= 0 else idx + 1
        mask_w, mask_h, mask_rle = 0, 0, ()
        mask = getattr(det, "mask", None)
        if mask is not None:
            mask_w, mask_h, mask_rle = encode_mask_rle(mask)
        out.append(
            GlassInstance2D(
                instance_id=inst_id,
                label=label.strip().lower(),
                confidence=min(1.0, conf),
                bbox=(u0, v0, u1, v1),
                mask_w=mask_w,
                mask_h=mask_h,
                mask_rle=mask_rle,
            )
        )
        if len(out) >= MAX_GLASS_INSTANCES:
            break
    return tuple(out)


def build_glass_payload(
    frame: Any,
    instances: Sequence[GlassInstance2D],
) -> dict[str, Any]:
    """Serialize synchronized frame metadata and 2D glass masks into the wire contract."""
    color = frame.color
    depth = getattr(frame, "depth", None)
    intr = getattr(frame, "intrinsics", None)
    stamp_s = float(getattr(frame, "timestamp", 0.0) or 0.0)
    depth_stamp_s = float(getattr(depth, "ts", 0.0) or 0.0) if depth is not None else 0.0
    width = int(getattr(color, "width", 0) or 0)
    height = int(getattr(color, "height", 0) or 0)
    payload: dict[str, Any] = {
        "schema": GLASS_OBSERVATION_SCHEMA,
        "stamp_s": stamp_s,
        "depth_stamp_s": depth_stamp_s,
        "frame_id": str(getattr(color, "frame_id", "") or getattr(frame, "frame_id", "")),
        "source_generation": int(getattr(frame, "source_generation", 0) or 0),
        "image_w": width,
        "image_h": height,
        "instances": [inst.to_wire() for inst in instances],
    }
    if intr is not None:
        fx = float(getattr(intr, "fx", 0.0) or 0.0)
        fy = float(getattr(intr, "fy", 0.0) or 0.0)
        cx = float(getattr(intr, "cx", 0.0) or 0.0)
        cy = float(getattr(intr, "cy", 0.0) or 0.0)
        iw = int(getattr(intr, "width", width) or width)
        ih = int(getattr(intr, "height", height) or height)
        depth_scale = float(getattr(intr, "depth_scale", 0.0) or 0.0)
        if all(math.isfinite(v) for v in (fx, fy, cx, cy)) and fx > 1.0 and fy > 1.0 and iw >= 3 and ih >= 3:
            intr_wire: dict[str, Any] = {
                "width": iw,
                "height": ih,
                "fx": fx,
                "fy": fy,
                "cx": cx,
                "cy": cy,
            }
            if math.isfinite(depth_scale) and depth_scale > 0.0:
                intr_wire["depth_scale"] = depth_scale
            payload["intrinsics"] = intr_wire
    return payload


class GlassObservationPublisher:
    """Optional lazy Zenoh publisher for real 2D glass observations."""

    _RETRY_BACKOFF_S = 5.0

    def __init__(self, *, enabled: bool | None = None, domain_id: int | None = None) -> None:
        if enabled is None:
            raw = os.getenv("LINGTU_GLASS_OBSERVATION_ZENOH", "1").strip().lower()
            enabled = raw not in {"0", "false", "no", "off"}
        self._enabled = bool(enabled)
        self._domain_id = domain_id
        self._publisher: Any | None = None
        self._unavailable = False
        self._retry_after_s = 0.0
        self._warned_unavailable = False
        self._published_count = 0
        self._failed_count = 0

    @property
    def enabled(self) -> bool:
        return self._enabled

    @property
    def ready(self) -> bool:
        return self._enabled and not self._unavailable

    @property
    def published_count(self) -> int:
        return self._published_count

    @property
    def failed_count(self) -> int:
        return self._failed_count

    def publish(self, payload: dict[str, Any]) -> bool:
        if not self._enabled:
            return False
        pub = self._ensure_publisher()
        if pub is None:
            self._failed_count += 1
            return False
        stamp_s = float(payload.get("stamp_s", 0.0) or 0.0)
        source_ts_ns = int(stamp_s * 1e9) if math.isfinite(stamp_s) and stamp_s > 0.0 else 0
        try:
            pub.publish_json(payload, source_ts_ns=source_ts_ns)
            self._published_count += 1
            self._warned_unavailable = False
            return True
        except Exception as exc:
            self._failed_count += 1
            if not self._warned_unavailable:
                self._warned_unavailable = True
                logger.warning("glass observation Zenoh publish failed: %s", exc)
            return False

    def _ensure_publisher(self) -> Any | None:
        if self._publisher is not None:
            return self._publisher
        now = time.monotonic()
        if self._unavailable and now < self._retry_after_s:
            return None
        try:
            from transport.zenoh_client import QosProfile, shared_session

            domain_raw = (
                os.getenv("LINGTU_DDS_DOMAIN_ID")
                or os.getenv("LINGTU_DDS_DOMAIN")
                or os.getenv("CYCLONEDDS_DOMAIN_ID")
                or "0"
            )
            domain = int(self._domain_id) if self._domain_id is not None else int(domain_raw)
            session = shared_session(domain)
            self._publisher = session.declare_publisher(
                GLASS_OBSERVATION_TOPIC,
                QosProfile.SENSOR_STREAM,
            )
            self._unavailable = False
            self._warned_unavailable = False
            return self._publisher
        except Exception as exc:
            self._unavailable = True
            self._retry_after_s = now + self._RETRY_BACKOFF_S
            if not self._warned_unavailable:
                self._warned_unavailable = True
                logger.warning("glass observation Zenoh transport unavailable: %s", exc)
            return None

    def close(self) -> None:
        pub = self._publisher
        self._publisher = None
        if pub is not None:
            try:
                pub.close()
            except Exception:
                pass

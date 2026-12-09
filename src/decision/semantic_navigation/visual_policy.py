"""HTTP clients for local Fast-Vision sidecar and external LightNav/VLA policy servers."""

from __future__ import annotations

import base64
import json
import math
import time
import urllib.error
import urllib.parse
import urllib.request
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any

import cv2
import numpy as np

from decision.semantic_navigation.visual_grounding import _clamp_norm_point
from runtime.msgs.geometry import PoseStamped


@dataclass(frozen=True)
class VisualPolicyOutput:
    """Normalized visual navigation / fast-detection result from an external policy."""

    target_visible: bool
    object_point: tuple[float, float] | None
    affordance_point: tuple[float, float] | None
    candidate_id: str | None = None
    confidence: float = 0.0
    score: float = 0.0
    prob: float = 0.0
    bbox: tuple[int, int, int, int] | None = None
    reason: str = ""
    latency_ms: float = 0.0
    source: str = "fast_vision"
    landmarks: tuple[dict[str, Any], ...] = ()


def _encode_jpeg_b64(bgr: np.ndarray, *, max_width: int = 512, quality: int = 80) -> str:
    if bgr is None or bgr.size == 0:
        raise ValueError("empty image for visual policy encoding")
    img = bgr
    h, w = img.shape[:2]
    if w > max_width > 0:
        new_h = max(1, int(round(h * (max_width / float(w)))))
        img = cv2.resize(img, (max_width, new_h), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise ValueError("failed to JPEG-encode image for visual policy")
    return base64.b64encode(buf.tobytes()).decode("ascii")


def _parse_bbox(raw: Any) -> tuple[int, int, int, int] | None:
    if not isinstance(raw, (list, tuple)) or len(raw) < 4:
        return None
    try:
        vals = [int(round(float(v))) for v in raw[:4]]
    except (TypeError, ValueError):
        return None
    if vals[2] <= vals[0] or vals[3] <= vals[1]:
        return None
    return vals[0], vals[1], vals[2], vals[3]


class _BaseHTTPClient:
    """Shared JSON POST/GET helper with non-blocking error backoff."""

    def __init__(self, base_url: str, *, timeout_s: float) -> None:
        self._base_url = str(base_url or "").strip().rstrip("/")
        self._timeout_s = max(0.1, float(timeout_s))
        self._backoff_until_s: float = 0.0
        host = (urllib.parse.urlparse(self._base_url).hostname or "").strip().lower()
        self._opener = (
            urllib.request.build_opener(urllib.request.ProxyHandler({}))
            if host in {"127.0.0.1", "localhost", "::1"}
            else None
        )

    @property
    def base_url(self) -> str:
        return self._base_url

    def _in_backoff(self) -> bool:
        return time.monotonic() < self._backoff_until_s

    def _trip_backoff(self, duration_s: float = 1.0) -> None:
        self._backoff_until_s = time.monotonic() + duration_s

    def _open(self, req: urllib.request.Request, *, timeout_s: float | None = None):
        timeout = timeout_s or self._timeout_s
        if self._opener is not None:
            return self._opener.open(req, timeout=timeout)
        return urllib.request.urlopen(req, timeout=timeout)

    def _get_json(self, path: str, *, timeout_s: float | None = None) -> dict[str, Any] | None:
        if not self._base_url:
            return None
        req = urllib.request.Request(f"{self._base_url}{path}", method="GET")
        try:
            with self._open(req, timeout_s=timeout_s) as resp:
                data = json.loads(resp.read().decode("utf-8"))
                return data if isinstance(data, dict) else None
        except Exception:
            return None

    def _post_json(self, path: str, payload: dict[str, Any], *, timeout_s: float | None = None) -> dict[str, Any] | None:
        if not self._base_url or self._in_backoff():
            return None
        body = json.dumps(payload).encode("utf-8")
        req = urllib.request.Request(
            f"{self._base_url}{path}",
            data=body,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with self._open(req, timeout_s=timeout_s) as resp:
                data = json.loads(resp.read().decode("utf-8"))
                return data if isinstance(data, dict) else None
        except (urllib.error.URLError, TimeoutError, OSError, json.JSONDecodeError, ValueError):
            self._trip_backoff()
            return None


class FastVisionClient(_BaseHTTPClient):
    """Client for the local CUDA YOLO-World + CLIP fast-vision server."""

    def __init__(self, base_url: str, timeout_s: float = 8.0) -> None:
        super().__init__(base_url, timeout_s=timeout_s)

    def health(self) -> bool:
        data = self._get_json("/health", timeout_s=min(1.0, self._timeout_s))
        return bool(data and data.get("ok"))

    @staticmethod
    def _parse_detect_output(data: dict[str, Any], t0: float) -> VisualPolicyOutput:
        detected = bool(data.get("detected", False))
        point = _clamp_norm_point(data.get("point_norm")) if detected else None
        score = float(data.get("score", 0.0) or 0.0)
        prob = float(data.get("prob", 0.0) or 0.0)
        lat_ms = float(data.get("latency_ms", (time.monotonic() - t0) * 1000.0) or 0.0)
        landmarks: list[dict[str, Any]] = []
        raw_lms = data.get("landmarks")
        if isinstance(raw_lms, list):
            for item in raw_lms[:8]:
                if not isinstance(item, dict):
                    continue
                lbl = str(item.get("label") or "").strip().lower()
                if not lbl:
                    continue
                bbox = _parse_bbox(item.get("bbox"))
                pt = _clamp_norm_point(item.get("point_norm"))
                if bbox is None and pt is None:
                    continue
                try:
                    conf = float(item.get("conf", 0.0) or 0.0)
                except (TypeError, ValueError):
                    conf = 0.0
                landmarks.append({
                    "label": lbl,
                    "conf": round(max(0.0, min(1.0, conf)), 3),
                    "bbox": bbox,
                    "point_norm": pt,
                })
        return VisualPolicyOutput(
            target_visible=detected and point is not None,
            object_point=point,
            affordance_point=None,
            confidence=prob if detected else 0.0,
            score=score,
            prob=prob,
            bbox=_parse_bbox(data.get("bbox")),
            reason=str(data.get("reason") or "")[:120],
            latency_ms=lat_ms,
            source="fast_vision",
            landmarks=tuple(landmarks),
        )

    def detect(self, bgr: np.ndarray, instruction: str) -> VisualPolicyOutput | None:
        """Run open-vocabulary region proposals + CLIP attribute scoring on one frame."""
        try:
            img_b64 = _encode_jpeg_b64(bgr, max_width=640, quality=85)
        except ValueError:
            return None
        t0 = time.monotonic()
        data = self._post_json("/detect", {"image_b64": img_b64, "instruction": instruction})
        if data is None:
            return None
        return self._parse_detect_output(data, t0)

    def detect_and_value(
        self,
        bgr: np.ndarray,
        instruction: str,
    ) -> tuple[VisualPolicyOutput | None, tuple[float, float, float] | None]:
        """Run open-vocab detection and 3-sector directional CLIP semantic value in one call."""
        try:
            img_b64 = _encode_jpeg_b64(bgr, max_width=640, quality=85)
        except ValueError:
            return None, None
        t0 = time.monotonic()
        data = self._post_json("/detect_and_value", {"image_b64": img_b64, "instruction": instruction})
        if data is None:
            return None, None
        out = self._parse_detect_output(data, t0)
        raw_vals = data.get("values_lcr")
        values_lcr: tuple[float, float, float] | None = None
        if isinstance(raw_vals, (list, tuple)) and len(raw_vals) == 3:
            try:
                values_lcr = (
                    float(max(0.0, min(1.0, float(raw_vals[0])))),
                    float(max(0.0, min(1.0, float(raw_vals[1])))),
                    float(max(0.0, min(1.0, float(raw_vals[2])))),
                )
            except (TypeError, ValueError):
                values_lcr = None
        return out, values_lcr

    def verify_crop(
        self,
        bgr: np.ndarray,
        bbox: tuple[int, int, int, int],
        instruction: str,
    ) -> dict[str, Any] | None:
        """Verify an observation crop against the positive and contrastive instruction prompts."""
        if bgr is None or bgr.size == 0:
            return None
        h, w = bgr.shape[:2]
        x0, y0, x1, y1 = max(0, int(bbox[0])), max(0, int(bbox[1])), min(w, int(bbox[2])), min(h, int(bbox[3]))
        crop = bgr[y0:y1, x0:x1] if x1 - x0 >= 8 and y1 - y0 >= 8 else bgr
        try:
            crop_b64 = _encode_jpeg_b64(crop, max_width=448, quality=85)
        except ValueError:
            return None
        data = self._post_json(
            "/verify",
            {"crop_b64": crop_b64, "instruction": instruction},
            timeout_s=max(self._timeout_s, 1.0),
        )
        if data is None or data.get("verdict") not in {"match", "mismatch", "uncertain"}:
            return None
        return data


class HTTPVLAPolicyClient(_BaseHTTPClient):
    """Standard adapter for LightNav-0.5 or compatible local VLA HTTP servers."""

    def __init__(self, base_url: str, timeout_s: float = 2.0) -> None:
        super().__init__(base_url, timeout_s=timeout_s)

    def predict(
        self,
        bgr: np.ndarray,
        instruction: str,
        robot_pose: PoseStamped | Sequence[float] | None = None,
    ) -> VisualPolicyOutput | None:
        """Query external LightNav/VLA server for Affordance Point + Object Point predictions."""
        try:
            img_b64 = _encode_jpeg_b64(bgr, max_width=512, quality=80)
        except ValueError:
            return None
        pose_vec: list[float] | None = None
        if isinstance(robot_pose, PoseStamped):
            pose_vec = [float(robot_pose.x), float(robot_pose.y), float(robot_pose.z), float(robot_pose.yaw)]
        elif isinstance(robot_pose, (list, tuple)) and len(robot_pose) >= 3:
            vals = [float(v) for v in robot_pose[:4]]
            if all(math.isfinite(v) for v in vals):
                pose_vec = vals

        t0 = time.monotonic()
        data = self._post_json(
            "/predict",
            {"image_b64": img_b64, "instruction": instruction, "pose": pose_vec},
        )
        if data is None:
            return None
        obj_pt = _clamp_norm_point(data.get("object_point"))
        aff_pt = _clamp_norm_point(data.get("affordance_point"))
        cid_raw = data.get("candidate_id")
        cid = cid_raw.strip().upper() if isinstance(cid_raw, str) and len(cid_raw.strip()) == 1 else None
        visible = bool(data.get("target_visible", False)) and obj_pt is not None
        lat_ms = float(data.get("latency_ms", (time.monotonic() - t0) * 1000.0) or 0.0)
        return VisualPolicyOutput(
            target_visible=visible,
            object_point=obj_pt,
            affordance_point=aff_pt,
            candidate_id=cid,
            confidence=float(data.get("confidence", 1.0 if visible else 0.0) or 0.0),
            score=float(data.get("score", 0.0) or 0.0),
            prob=float(data.get("prob", 0.0) or 0.0),
            reason=str(data.get("reason") or "vla_policy")[:120],
            latency_ms=lat_ms,
            source="vla_policy",
        )

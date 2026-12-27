"""HTTP clients for local Fast-Vision sidecar and external LightNav/VLA policy servers."""

from __future__ import annotations

import base64
import http.client
import ipaddress
import json
import math
import os
import socket
import threading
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
    waypoints: tuple[tuple[float, float, float], ...] = ()
    is_stop: bool = False
    is_wait: bool = False
    bbox_area_frac: float = 0.0
    coarse_match: bool = False


def _resize_image(bgr: np.ndarray, max_width: int) -> np.ndarray:
    h, w = bgr.shape[:2]
    if not 0 < max_width < w:
        return bgr
    new_h = max(1, round(h * (max_width / w)))
    return cv2.resize(bgr, (max_width, new_h), interpolation=cv2.INTER_LINEAR)


def _encode_jpeg_bytes(bgr: np.ndarray, *, quality: int) -> bytes:
    ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise ValueError("failed to JPEG-encode image for visual policy")
    return buf.tobytes()


def _encode_jpeg_b64(bgr: np.ndarray, *, max_width: int = 512, quality: int = 80) -> str:
    if bgr is None or bgr.size == 0:
        raise ValueError("empty image for visual policy encoding")
    return base64.b64encode(_encode_jpeg_bytes(_resize_image(bgr, max_width), quality=quality)).decode("ascii")


def _parse_bbox(raw: Any, scale_x: float, scale_y: float) -> tuple[int, int, int, int] | None:
    if not isinstance(raw, (list, tuple)) or len(raw) < 4:
        return None
    try:
        vals = [round(float(value) * scale) for value, scale in zip(raw[:4], (scale_x, scale_y, scale_x, scale_y))]
    except (TypeError, ValueError):
        return None
    if vals[2] <= vals[0] or vals[3] <= vals[1]:
        return None
    return vals[0], vals[1], vals[2], vals[3]


def _parse_waypoints(raw: Any) -> tuple[tuple[float, float, float], ...]:
    """Validate finite robot-local SE(2) [forward_m, lateral_m, yaw_rad] waypoints."""
    if not isinstance(raw, (list, tuple)):
        return ()
    out: list[tuple[float, float, float]] = []
    for item in raw:
        if not isinstance(item, (list, tuple)) or len(item) < 3:
            continue
        if any(isinstance(v, bool) for v in item[:3]):
            continue
        try:
            vals = (float(item[0]), float(item[1]), float(item[2]))
        except (TypeError, ValueError):
            continue
        if all(math.isfinite(v) for v in vals):
            out.append(vals)
    return tuple(out)


def _ip_flags(host: str) -> tuple[bool, bool]:
    """Return (is_loopback_or_link_local, is_private) for literal IP hosts."""
    if not host:
        return False, False
    try:
        addr = ipaddress.ip_address(host.strip("[]"))
        return bool(addr.is_loopback or addr.is_link_local), bool(addr.is_private)
    except ValueError:
        return False, False


class _BaseHTTPClient:
    """Shared HTTP/1.1 keep-alive JSON/binary helper with non-blocking error backoff."""

    def __init__(self, base_url: str, *, timeout_s: float, local_lan: bool | None = None) -> None:
        self._base_url = str(base_url or "").strip().rstrip("/")
        self._timeout_s = max(0.1, float(timeout_s))
        self._backoff_until_s: float = 0.0
        parsed = urllib.parse.urlparse(self._base_url)
        host = (parsed.hostname or "").strip().lower()
        is_lp_ll, is_priv = _ip_flags(host)
        bypassed = bool(host and urllib.request.proxy_bypass(host))
        auto_local = host in {"127.0.0.1", "localhost", "::1"} or is_lp_ll or (is_priv and bypassed)
        is_local = bool(local_lan) if local_lan is not None else auto_local
        self._is_local: bool = is_local
        self._opener = (
            urllib.request.build_opener(urllib.request.ProxyHandler({}))
            if is_local
            else None
        )
        self._netloc = parsed.netloc
        self._base_path = parsed.path.rstrip("/")
        has_proxy = any(os.environ.get(k) for k in ("HTTP_PROXY", "http_proxy", "ALL_PROXY", "all_proxy")) and not bypassed
        self._use_keepalive = bool(
            self._base_url and parsed.scheme == "http" and parsed.netloc and (is_local or not has_proxy)
        )
        self._conn_lock = threading.Lock()
        self._conn: http.client.HTTPConnection | None = None

    @property
    def base_url(self) -> str:
        return self._base_url

    def _in_backoff(self) -> bool:
        return time.monotonic() < self._backoff_until_s

    def _trip_backoff(self, duration_s: float = 1.0) -> None:
        self._backoff_until_s = time.monotonic() + duration_s

    def _close_conn_locked(self) -> None:
        conn = self._conn
        self._conn = None
        if conn is not None:
            try:
                conn.close()
            except Exception:
                pass

    def close(self) -> None:
        """Close the cached persistent HTTP connection if open."""
        with self._conn_lock:
            self._close_conn_locked()

    def _open(self, req: urllib.request.Request, *, timeout_s: float | None = None):
        timeout = timeout_s or self._timeout_s
        if self._opener is not None:
            return self._opener.open(req, timeout=timeout)
        return urllib.request.urlopen(req, timeout=timeout)

    def _request_keepalive(
        self,
        method: str,
        path: str,
        body: bytes | None,
        headers: dict[str, str],
        *,
        timeout_s: float,
        respect_backoff: bool = True,
    ) -> tuple[int, bytes]:
        full_path = f"{self._base_path}{path}"
        req_headers = {"Connection": "keep-alive", **headers}
        connect_timeout = min(timeout_s, 1.5) if self._is_local else timeout_s
        with self._conn_lock:
            if respect_backoff and self._in_backoff():
                return 0, b""
            for attempt in range(2):
                reused = self._conn is not None
                try:
                    if self._conn is None:
                        conn = http.client.HTTPConnection(self._netloc, timeout=connect_timeout)
                        conn.connect()
                        if conn.sock is not None:
                            conn.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                            conn.sock.settimeout(timeout_s)
                        conn.timeout = timeout_s
                        self._conn = conn
                    else:
                        self._conn.timeout = timeout_s
                        if self._conn.sock is not None:
                            self._conn.sock.settimeout(timeout_s)
                    self._conn.request(method, full_path, body=body, headers=req_headers)
                    resp = self._conn.getresponse()
                    raw = resp.read()
                    status = int(resp.status)
                    if resp.will_close:
                        self._close_conn_locked()
                    return status, raw
                except (http.client.HTTPException, OSError, TimeoutError):
                    self._close_conn_locked()
                    if attempt == 1 or not reused:
                        raise
        raise OSError("unreachable keepalive retry")

    def _get_json(self, path: str, *, timeout_s: float | None = None) -> dict[str, Any] | None:
        if not self._base_url:
            return None
        timeout = timeout_s or self._timeout_s
        if self._use_keepalive:
            try:
                status, raw = self._request_keepalive(
                    "GET", path, None, {}, timeout_s=timeout, respect_backoff=False
                )
                if status != 200:
                    return None
                data = json.loads(raw.decode("utf-8"))
                return data if isinstance(data, dict) else None
            except Exception:
                return None
        req = urllib.request.Request(f"{self._base_url}{path}", method="GET")
        try:
            with self._open(req, timeout_s=timeout) as resp:
                data = json.loads(resp.read().decode("utf-8"))
                return data if isinstance(data, dict) else None
        except Exception:
            return None

    def _post_bytes_raw(
        self,
        path: str,
        body: bytes,
        headers: dict[str, str],
        *,
        timeout_s: float | None = None,
    ) -> tuple[int, dict[str, Any] | None]:
        if not self._base_url or self._in_backoff():
            return 0, None
        timeout = timeout_s or self._timeout_s
        if self._use_keepalive:
            try:
                status, raw = self._request_keepalive("POST", path, body, headers, timeout_s=timeout)
                if status == 0:
                    return 0, None
                if status == 404:
                    return 404, None
                if status >= 400:
                    self._trip_backoff()
                    return status, None
                self._backoff_until_s = 0.0
                data = json.loads(raw.decode("utf-8"))
                return status, (data if isinstance(data, dict) else None)
            except ConnectionRefusedError:
                self._trip_backoff(2.0)
                return 0, None
            except (http.client.HTTPException, TimeoutError, OSError, json.JSONDecodeError, ValueError):
                self._trip_backoff()
                return 0, None
        req = urllib.request.Request(
            f"{self._base_url}{path}",
            data=body,
            headers=headers,
            method="POST",
        )
        try:
            with self._open(req, timeout_s=timeout) as resp:
                status = int(getattr(resp, "status", 200))
                data = json.loads(resp.read().decode("utf-8"))
                return status, (data if isinstance(data, dict) else None)
        except urllib.error.HTTPError as exc:
            if exc.code == 404:
                return 404, None
            self._trip_backoff()
            return int(exc.code), None
        except (urllib.error.URLError, TimeoutError, OSError, json.JSONDecodeError, ValueError):
            self._trip_backoff()
            return 0, None

    def _post_json(self, path: str, payload: dict[str, Any], *, timeout_s: float | None = None) -> dict[str, Any] | None:
        if not self._base_url or self._in_backoff():
            return None
        body = json.dumps(payload).encode("utf-8")
        _status, data = self._post_bytes_raw(
            path,
            body,
            {"Content-Type": "application/json"},
            timeout_s=timeout_s,
        )
        return data


class FastVisionClient(_BaseHTTPClient):
    """Client for the local CUDA YOLO-World + CLIP fast-vision server."""

    def __init__(self, base_url: str, timeout_s: float = 8.0, *, local_lan: bool | None = None) -> None:
        super().__init__(base_url, timeout_s=timeout_s, local_lan=local_lan)
        self._use_raw: bool = bool(self._is_local)
        self._use_binary: bool = True
        self._use_batch_verify: bool = True
        self._room_prior_cache: dict[str, dict[str, float]] = {}

    def _post_image(
        self,
        bin_path: str,
        json_path: str,
        jpeg_bytes: bytes,
        instruction: str,
        *,
        json_field: str = "image_b64",
        timeout_s: float | None = None,
        extra_headers: dict[str, str] | None = None,
        extra_json: dict[str, Any] | None = None,
    ) -> dict[str, Any] | None:
        if self._use_binary:
            headers = {
                "Content-Type": "image/jpeg",
                "X-Instruction": urllib.parse.quote(str(instruction or ""), safe=""),
            }
            if extra_headers:
                headers.update(extra_headers)
            status, data = self._post_bytes_raw(
                bin_path,
                jpeg_bytes,
                headers,
                timeout_s=timeout_s,
            )
            if status == 404:
                self._use_binary = False
            else:
                return data
        payload: dict[str, Any] = {
            json_field: base64.b64encode(jpeg_bytes).decode("ascii"),
            "instruction": instruction,
        }
        if extra_json:
            payload.update(extra_json)
        return self._post_json(json_path, payload, timeout_s=timeout_s)

    def _post_image_auto(
        self,
        raw_path: str,
        bin_path: str,
        json_path: str,
        bgr: np.ndarray,
        instruction: str,
        *,
        quality: int,
        json_field: str = "image_b64",
        timeout_s: float | None = None,
        extra_headers: dict[str, str] | None = None,
        extra_json: dict[str, Any] | None = None,
    ) -> dict[str, Any] | None:
        if self._use_raw:
            arr = np.ascontiguousarray(bgr, dtype=np.uint8)
            ih, iw = arr.shape[:2]
            headers = {
                "Content-Type": "application/octet-stream",
                "X-Shape": f"{ih},{iw},3",
                "X-Instruction": urllib.parse.quote(str(instruction or ""), safe=""),
            }
            if extra_headers:
                headers.update(extra_headers)
            status, data = self._post_bytes_raw(
                raw_path,
                arr.tobytes(),
                headers,
                timeout_s=timeout_s,
            )
            if status == 404:
                self._use_raw = False
            else:
                return data
        try:
            jpeg_bytes = _encode_jpeg_bytes(bgr, quality=quality)
        except ValueError:
            return None
        return self._post_image(
            bin_path,
            json_path,
            jpeg_bytes,
            instruction,
            json_field=json_field,
            timeout_s=timeout_s,
            extra_headers=extra_headers,
            extra_json=extra_json,
        )

    def health(self) -> bool:
        data = self._get_json("/health", timeout_s=min(1.0, self._timeout_s))
        return bool(data and data.get("ok"))

    @staticmethod
    def _parse_detect_output(
        data: dict[str, Any],
        t0: float,
        scale_x: float,
        scale_y: float,
        *,
        frame_shape: tuple[int, int] | None = None,
    ) -> VisualPolicyOutput:
        detected = bool(data.get("detected", False))
        point = _clamp_norm_point(data.get("point_norm")) if detected else None
        score = float(data.get("score", 0.0) or 0.0)
        prob = float(data.get("prob", 0.0) or 0.0)
        lat_ms = float(data.get("latency_ms", (time.monotonic() - t0) * 1000.0) or 0.0)
        parsed_bbox = _parse_bbox(data.get("bbox"), scale_x, scale_y)
        reason = str(data.get("reason") or "")[:120]
        raw_area = data.get("bbox_area_frac")
        if raw_area is not None:
            try:
                area_frac = max(0.0, min(1.0, float(raw_area)))
            except (TypeError, ValueError):
                area_frac = 0.0
        elif parsed_bbox is not None and frame_shape is not None:
            fh, fw = frame_shape
            area_frac = round(
                float(max(0, parsed_bbox[2] - parsed_bbox[0]) * max(0, parsed_bbox[3] - parsed_bbox[1]))
                / float(max(1, fh * fw)),
                4,
            )
        else:
            area_frac = 0.0
        coarse_match = bool(
            data.get("coarse_match", False)
            or (detected and ("src=tile" in reason or area_frac > 0.60))
        )
        landmarks: list[dict[str, Any]] = []
        raw_lms = data.get("landmarks")
        if isinstance(raw_lms, list):
            for item in raw_lms[:8]:
                if not isinstance(item, dict):
                    continue
                lbl = str(item.get("label") or "").strip().lower()
                if not lbl:
                    continue
                bbox = _parse_bbox(item.get("bbox"), scale_x, scale_y)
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
            bbox=parsed_bbox,
            reason=reason,
            latency_ms=lat_ms,
            source="fast_vision",
            landmarks=tuple(landmarks),
            bbox_area_frac=area_frac,
            coarse_match=coarse_match,
        )

    def _detect_image(
        self, path: str, bgr: np.ndarray, instruction: str,
    ) -> tuple[VisualPolicyOutput | None, dict[str, Any]]:
        if bgr is None or bgr.size == 0:
            return None, {}
        t0 = time.monotonic()
        image = _resize_image(bgr, 640)
        data = self._post_image_auto(
            f"{path}_raw", f"{path}_bin", path, image, instruction, quality=85,
        )
        if data is None:
            return None, {}
        h, w = bgr.shape[:2]
        ih, iw = image.shape[:2]
        # Detection boxes use transmitted pixels; grounding uses the source RGB-D frame.
        return self._parse_detect_output(data, t0, w / iw, h / ih, frame_shape=(h, w)), data

    def detect(self, bgr: np.ndarray, instruction: str) -> VisualPolicyOutput | None:
        """Run open-vocabulary region proposals + CLIP attribute scoring on one frame."""
        out, _ = self._detect_image("/detect", bgr, instruction)
        return out

    def detect_and_value(
        self,
        bgr: np.ndarray,
        instruction: str,
    ) -> tuple[VisualPolicyOutput | None, tuple[float, float, float] | None]:
        """Run open-vocab detection and 3-sector directional CLIP semantic value in one call."""
        out, data = self._detect_image("/detect_and_value", bgr, instruction)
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

    @staticmethod
    def _expand_context_crop(
        bgr: np.ndarray,
        bbox: tuple[int, int, int, int] | None,
    ) -> tuple[np.ndarray, tuple[int, int, int, int]]:
        h, w = bgr.shape[:2]
        if bbox is None:
            return bgr, (0, 0, w, h)
        x0, y0, x1, y1 = max(0, int(bbox[0])), max(0, int(bbox[1])), min(w, int(bbox[2])), min(h, int(bbox[3]))
        bw, bh = x1 - x0, y1 - y0
        if bw >= 8 and bh >= 8:
            side = min(float(max(w, h)), max(float(bw), float(bh)) * 1.18)
            cx, cy = 0.5 * float(x0 + x1), 0.5 * float(y0 + y1)
            rx0 = int(round(max(0.0, min(float(w) - side, cx - 0.5 * side)) if side < w else 0.0))
            ry0 = int(round(max(0.0, min(float(h) - side, cy - 0.5 * side)) if side < h else 0.0))
            rx1 = min(w, max(rx0 + 1, int(round(rx0 + side))))
            ry1 = min(h, max(ry0 + 1, int(round(ry0 + side))))
            return bgr[ry0:ry1, rx0:rx1], (rx0, ry0, rx1, ry1)
        return bgr, (0, 0, w, h)

    @staticmethod
    def _clamp_bbox(
        bbox: tuple[int, int, int, int] | None,
        w: int,
        h: int,
    ) -> tuple[int, int, int, int]:
        if bbox is None:
            return (0, 0, w, h)
        x0 = max(0, min(w, int(bbox[0])))
        y0 = max(0, min(h, int(bbox[1])))
        x1 = max(x0, min(w, int(bbox[2])))
        y1 = max(y0, min(h, int(bbox[3])))
        return (x0, y0, x1, y1) if (x1 - x0) >= 8 and (y1 - y0) >= 8 else (0, 0, w, h)

    @staticmethod
    def _attach_full_sub_bbox(
        data: dict[str, Any],
        crop_rect: tuple[int, int, int, int],
        image_shape: tuple[int, int],
        frame_shape: tuple[int, int],
        *,
        orig_bbox: tuple[int, int, int, int] | None = None,
    ) -> dict[str, Any]:
        rx0, ry0, rx1, ry1 = crop_rect
        ox0, oy0, ox1, oy1 = orig_bbox if orig_bbox is not None else crop_rect
        h, w = frame_shape
        frame_area = float(max(1, h * w))
        input_area_frac = round(float(max(0, ox1 - ox0) * max(0, oy1 - oy0)) / frame_area, 4)
        out = dict(data)
        raw_sub = data.get("sub_bbox")
        if isinstance(raw_sub, (list, tuple)) and len(raw_sub) == 4:
            shape = data.get("crop_shape")
            if isinstance(shape, (list, tuple)) and len(shape) == 2 and float(shape[0]) > 0 and float(shape[1]) > 0:
                sh, sw = float(shape[0]), float(shape[1])
            else:
                sh, sw = float(image_shape[0]), float(image_shape[1])
            scale_x = float(max(1, rx1 - rx0)) / sw
            scale_y = float(max(1, ry1 - ry0)) / sh
            fx0 = max(0, min(w, int(round(rx0 + float(raw_sub[0]) * scale_x))))
            fy0 = max(0, min(h, int(round(ry0 + float(raw_sub[1]) * scale_y))))
            fx1 = max(fx0, min(w, int(round(rx0 + float(raw_sub[2]) * scale_x))))
            fy1 = max(fy0, min(h, int(round(ry0 + float(raw_sub[3]) * scale_y))))
            win_box = [fx0, fy0, fx1, fy1]
            out["full_sub_bbox"] = win_box
            out["bbox"] = win_box
            area_frac = round(float(max(0, fx1 - fx0) * max(0, fy1 - fy0)) / frame_area, 4)
        else:
            out["bbox"] = [ox0, oy0, ox1, oy1]
            area_frac = input_area_frac
        out["bbox_area_frac"] = area_frac
        out["input_bbox_area_frac"] = input_area_frac
        tight_yolo = bool(data.get("tight_yolo", False))
        # Context padding must not inflate a tight close-range bbox into coarse_match=True;
        # downstream bbox_depth_quality checks full_sub_bbox/bbox directly for glass dropout.
        out["coarse_match"] = bool(
            data.get("verdict") == "match"
            and not tight_yolo
            and area_frac > 0.60
        )
        return out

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
        orig_bbox = self._clamp_bbox(bbox, w, h)
        crop, rect = self._expand_context_crop(bgr, bbox)
        image = _resize_image(crop, 448)
        data = self._post_image_auto(
            "/verify_raw",
            "/verify_bin",
            "/verify",
            image,
            instruction,
            quality=85,
            json_field="crop_b64",
            timeout_s=max(self._timeout_s, 1.0),
        )
        if data is None or data.get("verdict") not in {"match", "mismatch", "uncertain"}:
            return None
        # When 1.18x square context padding pulls ceiling/adjacent distractors into a large close-range
        # bbox and drops it below match, re-check the caller's exact un-expanded crop once.
        ox0, oy0, ox1, oy1 = orig_bbox
        ow, oh = ox1 - ox0, oy1 - oy0
        rx0, ry0, rx1, ry1 = rect
        orig_area = max(1, ow * oh)
        rect_area = max(1, (rx1 - rx0) * (ry1 - ry0))
        if data.get("verdict") != "match" and min(ow, oh) >= 96 and rect_area > int(1.35 * orig_area):
            tight_img = _resize_image(bgr[oy0:oy1, ox0:ox1], 448)
            tight_data = self._post_image_auto(
                "/verify_raw",
                "/verify_bin",
                "/verify",
                tight_img,
                instruction,
                quality=85,
                json_field="crop_b64",
                timeout_s=max(self._timeout_s, 1.0),
            )
            if tight_data is not None and tight_data.get("verdict") == "match":
                return self._attach_full_sub_bbox(
                    tight_data, orig_bbox, tight_img.shape[:2], (h, w), orig_bbox=orig_bbox
                )
        return self._attach_full_sub_bbox(data, rect, image.shape[:2], (h, w), orig_bbox=orig_bbox)

    def verify_snapshot_crop(
        self,
        bgr: np.ndarray,
        instruction: str,
        bbox: tuple[int, int, int, int] | None = None,
        *,
        fast_only: bool = True,
        recall_mode: bool = False,
        max_width: int | None = None,
        timeout_s: float | None = None,
    ) -> dict[str, Any] | None:
        """Zero-shot CLIP verify a recalled GSMem snapshot or splat crop without moving the robot."""
        if bgr is None or bgr.size == 0:
            return None
        h, w = bgr.shape[:2]
        orig_bbox = self._clamp_bbox(bbox, w, h)
        crop, rect = self._expand_context_crop(bgr, bbox)
        eff_width = int(max_width) if max_width is not None else (448 if recall_mode else 320)
        image = _resize_image(crop, eff_width)
        extra_headers: dict[str, str] = {}
        extra_json: dict[str, Any] = {}
        if fast_only or recall_mode:
            extra_headers["X-Fast-Only"] = "1"
            extra_json["fast_only"] = True
        if recall_mode:
            extra_headers["X-Recall-Mode"] = "1"
            extra_json["recall_mode"] = True
        data = self._post_image_auto(
            "/verify_raw",
            "/verify_bin",
            "/verify",
            image,
            instruction,
            quality=82,
            json_field="crop_b64",
            timeout_s=timeout_s or min(self._timeout_s, 1.5),
            extra_headers=extra_headers or None,
            extra_json=extra_json or None,
        )
        if data is None or data.get("verdict") not in {"match", "mismatch", "uncertain"}:
            return None
        out = self._attach_full_sub_bbox(data, rect, image.shape[:2], (h, w), orig_bbox=orig_bbox)
        if "matched" not in out:
            out = dict(out)
            out["matched"] = out.get("verdict") == "match"
        return out

    def verify_crops(
        self,
        crops_bgr: Sequence[np.ndarray],
        instruction: str,
        *,
        fast_only: bool = True,
        recall_mode: bool = False,
        max_width: int | None = None,
        quality: int = 82,
        timeout_s: float | None = None,
    ) -> list[dict[str, Any]] | None:
        """Batch-verify multiple recalled snapshot/splat crops in one CLIP server call."""
        if not crops_bgr:
            return []
        if not self._base_url or self._in_backoff():
            return None
        capped = list(crops_bgr[:16])
        eff_width = int(max_width) if max_width is not None else (448 if recall_mode else 256)
        if self._use_batch_verify:
            valid_indices: list[int] = []
            valid_shapes: list[tuple[tuple[int, int], tuple[int, int]]] = []
            crops_b64: list[str] = []
            for idx, crop in enumerate(capped):
                if crop is None or getattr(crop, "size", 0) == 0:
                    continue
                try:
                    resized = _resize_image(crop, eff_width)
                    crops_b64.append(base64.b64encode(_encode_jpeg_bytes(resized, quality=quality)).decode("ascii"))
                    valid_indices.append(idx)
                    valid_shapes.append((crop.shape[:2], resized.shape[:2]))
                except ValueError:
                    continue
            if not crops_b64:
                return [
                    {"index": idx, "verdict": "mismatch", "matched": False, "score": 0.0, "prob": 0.0, "margin": -1.0}
                    for idx in range(len(capped))
                ]
            payload_dict: dict[str, Any] = {
                "instruction": str(instruction or ""),
                "crops_b64": crops_b64,
                "fast_only": bool(fast_only),
            }
            if recall_mode:
                payload_dict["recall_mode"] = True
            body = json.dumps(payload_dict).encode("utf-8")
            status, data = self._post_bytes_raw(
                "/verify_crops",
                body,
                {"Content-Type": "application/json"},
                timeout_s=timeout_s or min(self._timeout_s, 3.0 if recall_mode else 2.0),
            )
            if status == 404:
                self._use_batch_verify = False
            else:
                if not isinstance(data, dict) or not isinstance(data.get("results"), list):
                    return None
                aligned: list[dict[str, Any]] = [
                    {"index": idx, "verdict": "mismatch", "matched": False, "score": 0.0, "prob": 0.0, "margin": -1.0}
                    for idx in range(len(capped))
                ]
                for orig_idx, (orig_hw, sent_hw), item in zip(valid_indices, valid_shapes, data["results"]):
                    if isinstance(item, dict) and item.get("verdict") in {"match", "mismatch", "uncertain"}:
                        oh, ow = orig_hw
                        entry = self._attach_full_sub_bbox(item, (0, 0, ow, oh), sent_hw, (oh, ow))
                        entry["index"] = orig_idx
                        entry["matched"] = entry.get("verdict") == "match"
                        aligned[orig_idx] = entry
                return aligned

        fallback_out: list[dict[str, Any]] = []
        for idx, crop in enumerate(capped):
            res = self.verify_snapshot_crop(
                crop,
                instruction,
                fast_only=fast_only,
                recall_mode=recall_mode,
                max_width=eff_width,
                timeout_s=timeout_s,
            )
            if res is None:
                fallback_out.append(
                    {"index": idx, "verdict": "mismatch", "matched": False, "score": 0.0, "prob": 0.0, "margin": -1.0}
                )
            else:
                entry = dict(res)
                entry["index"] = idx
                entry["matched"] = entry.get("verdict") == "match"
                fallback_out.append(entry)
        return fallback_out

    def room_prior(self, instruction: str) -> dict[str, float] | None:
        """Fetch zero-shot CLIP/SigLIP2 room affinity deltas for an unseen instruction."""
        key = str(instruction or "").strip().lower()
        if not key or not self._base_url:
            return None
        cached = self._room_prior_cache.get(key)
        if cached is not None:
            return dict(cached)
        data = self._post_json(
            "/room_prior",
            {"instruction": str(instruction or "")},
            timeout_s=min(self._timeout_s, 3.0),
        )
        if not isinstance(data, dict):
            return None
        raw = data.get("priors", data)
        if not isinstance(raw, dict):
            return None
        out: dict[str, float] = {}
        for k, v in raw.items():
            if k in {"latency_ms", "instruction", "model"}:
                continue
            try:
                fv = float(v)
            except (TypeError, ValueError):
                continue
            if math.isfinite(fv):
                out[str(k)] = fv
        if not out:
            return None
        if len(self._room_prior_cache) > 128:
            self._room_prior_cache.clear()
        self._room_prior_cache[key] = out
        return dict(out)


class HTTPVLAPolicyClient(_BaseHTTPClient):
    """Standard adapter for LightNav-0.5 or compatible local VLA HTTP servers."""

    def __init__(self, base_url: str, timeout_s: float = 2.0) -> None:
        super().__init__(base_url, timeout_s=timeout_s)

    def predict(
        self,
        bgr: np.ndarray,
        instruction: str,
        robot_pose: PoseStamped | Sequence[float] | None = None,
        *,
        reset: bool = False,
    ) -> VisualPolicyOutput | None:
        """Query external LightNav/VLA server for pointing and optional SE(2) waypoints."""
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

        payload: dict[str, Any] = {
            "image_b64": img_b64,
            "instruction": instruction,
            "pose": pose_vec,
        }
        if reset:
            payload["reset"] = True

        t0 = time.monotonic()
        data = self._post_json("/predict", payload)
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
            waypoints=_parse_waypoints(data.get("waypoints")),
            is_stop=bool(data.get("is_stop", False)),
            is_wait=bool(data.get("is_wait", False)),
        )

"""SURFACE (VLM semantic prior + SAN open-vocabulary segmentation) terrain adapter."""

from __future__ import annotations

import base64
from dataclasses import dataclass, field
import io
import json
import os
import re
import time
import urllib.error
import urllib.request
from typing import Any

import numpy as np
from PIL import Image

from perception.terrain_semantics import (
    DEFAULT_RESOLUTION_M,
    TerrainSample,
    TerrainSemanticsPublisher,
    project_semantic_rgbd,
)

DEFAULT_SURFACE_VLM_BASE_URL = "https://api.moonshot.cn/v1"
DEFAULT_SURFACE_VLM_MODEL = "kimi-k3.1-pro"
DEFAULT_SURFACE_SAN_URL = "http://127.0.0.1:18088"
_TRANSIENT_HTTP_CODES = {429, 502, 503}

SURFACE_NATURE_PROMPT = """Let's play a role play.
I give you an image taken by an onboard camera of a robot. Please analyze the image and identify potential hazards and safe paths.
Focus on ground types (e.g., road, asphalt, concrete, sidewalk, pavement, dirt_path, grass, gravel, sand, mud, water_puddle, pothole, hole, ditch, rock, ice, snow) and obstacles (e.g., wall, fence, barrier, machine, box, crate, tree, bush, person, car).

Robot description:
As a quadruped robot designed for terrain navigation, your primary function is to analyze and navigate diverse terrains safely.
You cannot cross water puddles, spills, deep mud, deep pits/potholes/trenches, or large solid obstacles, and you must keep a safe margin around hazards.
Solid flat roads, concrete floors, sidewalks, or packed dirt trails are low risk, steppable, and preferred over grass, loose gravel/scree, or hazardous patches.

Guidelines for your analysis:
- Use simple, concise, non-directional lowercase English categories recognizable by SAN (e.g., road, asphalt, concrete, sidewalk, dirt_path, grass, gravel, water_puddle, pothole, hole, ditch, rock, wall, tree, barrier).
- Avoid similar or overlapping synonyms for the same surface (e.g., never output both concrete and floor, or both road and asphalt, or both water and water_puddle). Use "dirt_path" rather than bare "dirt" or "dirt_trail" for bare earth/dirt trails, and use "rock" rather than "boulder" for rocks/boulders (SAN separates "dirt path" and "rock" cleanly from grass/puddles). Use "sidewalk" or "concrete" rather than "stone_path" for paved walkways so SAN separates walkways from rocks/boulders. For any standing water, puddle, mud bog, or liquid/oil/coolant spill on a road, trail, or floor, always use "water_puddle" rather than bare "water".
- Do NOT use directional words like left, right, or ahead.
- Output 4 to 8 labels covering the walkable surface, any visible hazard or loose/rough patch on the ground, and background terrain/trees/walls/structures.
- Return STRICT JSON only (no markdown wrapper) with this exact schema:
{
  "description": "brief description of the scene",
  "labels": {
    "<category>": {
      "risk": <float 0.0 safe to 1.0 hazardous>,
      "steppable": <float 0.0 not steppable or 1.0 steppable>,
      "preferred_area": <float 0.0 not preferred or 1.0 best region>
    }
  }
}

Field rules:
- road, asphalt, concrete, sidewalk, pavement, dirt_path: risk=0.0, steppable=1.0, preferred_area=1.0 ONLY when it is the primary safest walkable path/road/trail (assign preferred_area=1.0 ONLY to that single best path surface, and 0.0 to everything else).
- grass: risk=0.2..0.3, steppable=1.0, preferred_area=0.0.
- gravel, sand, loose_rocks: risk=0.4..0.5, steppable=1.0, preferred_area=0.0.
- water_puddle, mud, pothole, hole, ditch, rock, wall, tree, barrier, spills, obstacles: risk=1.0, steppable=0.0, preferred_area=0.0 (deep pits, potholes, craters, and trenches are unsteppable hazards).
"""


def _encode_rgb_b64(rgb: np.ndarray, *, fmt: str = "JPEG", quality: int = 90) -> str:
    arr = np.asarray(rgb)
    if arr.ndim != 3 or arr.shape[2] < 3:
        raise ValueError(f"rgb must have shape (H, W, 3+), got {arr.shape}")
    if arr.dtype != np.uint8:
        if np.issubdtype(arr.dtype, np.floating):
            arr = np.clip(np.rint(arr * 255.0), 0, 255).astype(np.uint8)
        else:
            arr = np.clip(arr, 0, 255).astype(np.uint8)
    img = Image.fromarray(arr[:, :, :3], mode="RGB")
    buf = io.BytesIO()
    if fmt.upper() == "JPEG":
        img.save(buf, format="JPEG", quality=quality)
    else:
        img.save(buf, format="PNG")
    return base64.b64encode(buf.getvalue()).decode("ascii")


def _extract_json_object(raw_text: str) -> dict[str, Any]:
    text = raw_text.strip()
    fence = re.search(r"```(?:json)?\s*([\s\S]*?)```", text, flags=re.IGNORECASE)
    if fence:
        text = fence.group(1).strip()
    start = text.find("{")
    end = text.rfind("}")
    if start < 0 or end <= start:
        raise ValueError("VLM response did not contain a JSON object")
    return json.loads(text[start : end + 1])


def parse_vlm_labels_json(raw_text: str) -> tuple[str, dict[str, dict[str, float]]]:
    """Parse VLM JSON terrain output into `(description, {label: {risk, steppable, preferred_area}})`."""
    obj = _extract_json_object(raw_text)
    desc = str(obj.get("description", "")).strip()
    raw_labels = obj.get("labels", obj)
    if not isinstance(raw_labels, dict):
        raise ValueError("VLM JSON missing 'labels' dictionary")

    parsed: dict[str, dict[str, float]] = {}
    for raw_k, raw_v in raw_labels.items():
        if raw_k in ("description", "labels") or not isinstance(raw_v, dict):
            continue
        key = re.sub(r"[^a-z0-9_ ]+", "", str(raw_k).strip().lower()).strip().replace(" ", "_")
        if not key or key == "other":
            continue
        if "risk" not in raw_v or "steppable" not in raw_v:
            continue
        pref_val = raw_v.get("preferred_area", raw_v.get("preferred", 0.0))
        try:
            r = float(raw_v["risk"])
            s = float(raw_v["steppable"])
            p = float(pref_val)
        except (TypeError, ValueError):
            continue
        parsed[key] = {
            "risk": max(0.0, min(1.0, r)),
            "steppable": max(0.0, min(1.0, s)),
            "preferred_area": max(0.0, min(1.0, p)),
        }
    if not parsed:
        raise ValueError(f"VLM response contained no valid terrain labels: {raw_text[:240]}")
    return desc, parsed


@dataclass
class SurfaceVlmConfig:
    """Configuration for the SURFACE Vision-Language semantic prior client."""

    base_url: str = field(
        default_factory=lambda: os.environ.get("LINGTU_SURFACE_VLM_BASE_URL", DEFAULT_SURFACE_VLM_BASE_URL)
    )
    model: str = field(
        default_factory=lambda: os.environ.get("LINGTU_SURFACE_VLM_MODEL", DEFAULT_SURFACE_VLM_MODEL)
    )
    api_key: str = ""
    api_key_env: str = "MOONSHOT_API_KEY"
    timeout_s: float = 60.0
    max_retries: int = 3
    retry_backoff_s: float = 2.0
    max_tokens: int = 4096
    prompt: str = SURFACE_NATURE_PROMPT


@dataclass
class SurfaceSanResult:
    """Segmented SURFACE 3-channel terrain maps (`uint8` `[0, 255]`) plus SAN metadata."""

    risk: np.ndarray
    steppable: np.ndarray
    preferred: np.ndarray
    argmax: np.ndarray
    vocab: list[str]
    argmax_pct: dict[str, float]
    max_probs: dict[str, float]
    infer_ms: float


def _http_json(
    url: str,
    payload: dict[str, Any] | None,
    headers: dict[str, str],
    timeout_s: float,
    *,
    max_retries: int = 0,
    retry_backoff_s: float = 2.0,
) -> dict[str, Any]:
    data = None if payload is None else json.dumps(payload).encode("utf-8")
    attempts = max(1, int(max_retries) + 1)
    for attempt in range(attempts):
        req = urllib.request.Request(
            url, data=data, headers=headers, method="GET" if payload is None else "POST"
        )
        try:
            with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                return json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            body = exc.read().decode("utf-8", errors="replace")
            if exc.code in _TRANSIENT_HTTP_CODES and attempt + 1 < attempts:
                time.sleep(float(retry_backoff_s) * (2**attempt))
                continue
            raise RuntimeError(f"HTTP {exc.code} from {url}: {body[:400]}") from exc
        except (urllib.error.URLError, TimeoutError):
            if attempt + 1 < attempts:
                time.sleep(float(retry_backoff_s) * (2**attempt))
                continue
            raise
    raise RuntimeError(f"HTTP request failed after {attempts} attempts: {url}")


class SurfaceVlmLabeler:
    """Queries an OpenAI-compatible Vision LLM for SURFACE terrain class affordances."""

    def __init__(self, config: SurfaceVlmConfig | None = None) -> None:
        self.cfg = config or SurfaceVlmConfig()
        self._api_key = self.cfg.api_key or os.environ.get(self.cfg.api_key_env, "")

    @property
    def has_api_key(self) -> bool:
        return bool(self._api_key)

    def analyze(self, rgb: np.ndarray) -> tuple[str, dict[str, dict[str, float]], float]:
        if not self._api_key:
            raise RuntimeError(f"missing VLM API key in env '{self.cfg.api_key_env}'")
        b64 = _encode_rgb_b64(rgb, fmt="JPEG", quality=90)
        payload: dict[str, Any] = {
            "model": self.cfg.model,
            "messages": [
                {
                    "role": "user",
                    "content": [
                        {"type": "text", "text": self.cfg.prompt},
                        {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}},
                    ],
                }
            ],
            "max_tokens": int(self.cfg.max_tokens),
        }
        model_l = self.cfg.model.lower()
        if model_l in ("kimi-k2.5", "kimi-k2.6"):
            payload["thinking"] = {"type": "disabled"}
            payload["response_format"] = {"type": "json_object"}
        elif model_l.startswith("kimi-k3"):
            payload["reasoning_effort"] = "low"
            payload["response_format"] = {"type": "json_object"}
        else:
            payload["temperature"] = 0.2

        url = f"{self.cfg.base_url.rstrip('/')}/chat/completions"
        headers = {
            "Content-Type": "application/json",
            "Authorization": f"Bearer {self._api_key}",
        }
        t0 = time.perf_counter()
        resp = _http_json(
            url,
            payload,
            headers,
            self.cfg.timeout_s,
            max_retries=self.cfg.max_retries,
            retry_backoff_s=self.cfg.retry_backoff_s,
        )
        latency_ms = (time.perf_counter() - t0) * 1000.0
        choices = resp.get("choices") or []
        if not choices:
            raise RuntimeError(f"VLM response had no choices: {resp}")
        msg_content = choices[0].get("message", {}).get("content", "")
        if isinstance(msg_content, list):
            msg_content = "\n".join(
                part.get("text", "") for part in msg_content if isinstance(part, dict)
            )
        desc, labels = parse_vlm_labels_json(str(msg_content))
        return desc, labels, round(latency_ms, 1)


class SurfaceSanClient:
    """HTTP client for the SURFACE SAN ViT-B/16 open-vocabulary segmentation backend."""

    def __init__(
        self,
        base_url: str | None = None,
        *,
        softmax_temperature: float = 0.15,
        timeout_s: float = 15.0,
    ) -> None:
        self.base_url = (base_url or os.environ.get("LINGTU_SURFACE_SAN_URL", DEFAULT_SURFACE_SAN_URL)).rstrip("/")
        self.softmax_temperature = float(softmax_temperature)
        self.timeout_s = float(timeout_s)

    def health(self) -> dict[str, Any]:
        return _http_json(f"{self.base_url}/health", None, {}, self.timeout_s)

    def segment(
        self,
        rgb: np.ndarray,
        labels: dict[str, dict[str, float]],
        *,
        softmax_temperature: float | None = None,
    ) -> SurfaceSanResult:
        if not labels:
            raise ValueError("labels dictionary must not be empty")
        temp = self.softmax_temperature if softmax_temperature is None else float(softmax_temperature)
        b64 = _encode_rgb_b64(rgb, fmt="JPEG", quality=92)
        san_labels: dict[str, dict[str, float]] = {}
        for k, v in labels.items():
            key = "rock" if k.strip().lower() == "boulder" else k.replace("_", " ")
            entry = dict(v)
            if key in san_labels:
                prev = san_labels[key]
                san_labels[key] = {
                    "risk": max(float(prev.get("risk", 0.0)), float(entry.get("risk", 0.0))),
                    "steppable": min(float(prev.get("steppable", 1.0)), float(entry.get("steppable", 1.0))),
                    "preferred_area": min(float(prev.get("preferred_area", 0.0)), float(entry.get("preferred_area", 0.0))),
                }
            else:
                san_labels[key] = entry
        payload = {
            "image_b64": b64,
            "labels": san_labels,
            "softmax_temperature": temp,
        }
        resp = _http_json(
            f"{self.base_url}/segment",
            payload,
            {"Content-Type": "application/json"},
            self.timeout_s,
        )
        if not resp.get("ok"):
            raise RuntimeError(f"SAN segment failed: {resp}")
        ch_bytes = base64.b64decode(resp["channels_png_b64"])
        ch_arr = np.asarray(Image.open(io.BytesIO(ch_bytes)).convert("RGB"), dtype=np.uint8)
        arg_bytes = base64.b64decode(resp["argmax_png_b64"])
        arg_arr = np.asarray(Image.open(io.BytesIO(arg_bytes)).convert("L"), dtype=np.uint8)
        return SurfaceSanResult(
            risk=ch_arr[:, :, 0],
            steppable=ch_arr[:, :, 1],
            preferred=ch_arr[:, :, 2],
            argmax=arg_arr,
            vocab=[str(v) for v in resp["vocab"]],
            argmax_pct={str(k): float(v) for k, v in resp.get("argmax_pct", {}).items()},
            max_probs={str(k): float(v) for k, v in resp.get("max_probs", {}).items()},
            infer_ms=float(resp.get("infer_ms", 0.0)),
        )


class SurfaceTerrainPipeline:
    """Runs VLM prior estimation + SAN segmentation + 3D RGB-D terrain projection."""

    def __init__(
        self,
        *,
        vlm: SurfaceVlmLabeler | None = None,
        san: SurfaceSanClient | None = None,
        publisher: TerrainSemanticsPublisher | None = None,
        vlm_refresh_s: float = 0.0,
        voxel_size_m: float = DEFAULT_RESOLUTION_M,
    ) -> None:
        self.vlm = vlm or SurfaceVlmLabeler()
        self.san = san or SurfaceSanClient()
        self.publisher = publisher
        self.vlm_refresh_s = float(vlm_refresh_s)
        self.voxel_size_m = float(voxel_size_m)
        self.labels: dict[str, dict[str, float]] = {}
        self.last_description: str = ""
        self.last_vlm_latency_ms: float = 0.0
        self.vlm_calls: int = 0
        self._last_vlm_ts: float = 0.0

    def refresh_labels(self, rgb: np.ndarray) -> dict[str, dict[str, float]]:
        desc, labels, latency_ms = self.vlm.analyze(rgb)
        self.last_description = desc
        self.labels = labels
        self.last_vlm_latency_ms = latency_ms
        self.vlm_calls += 1
        self._last_vlm_ts = time.monotonic()
        return self.labels

    def segment_frame(self, rgb: np.ndarray) -> SurfaceSanResult:
        now = time.monotonic()
        need_refresh = not self.labels or (
            self.vlm_refresh_s > 0.0 and (now - self._last_vlm_ts) >= self.vlm_refresh_s
        )
        if need_refresh:
            self.refresh_labels(rgb)
        return self.san.segment(rgb, self.labels)

    def process_rgbd_frame(
        self,
        rgb: np.ndarray,
        depth_m: np.ndarray,
        K: np.ndarray,
        cam_to_world: np.ndarray,
        *,
        stride: int = 6,
        min_depth: float = 0.30,
        max_depth: float = 8.0,
        z_min: float = -0.25,
        z_max: float = 0.45,
        weight: int = 220,
        publish: bool = True,
    ) -> tuple[SurfaceSanResult, list[TerrainSample]]:
        san_res = self.segment_frame(rgb)
        samples = project_semantic_rgbd(
            san_res.risk,
            san_res.steppable,
            san_res.preferred,
            depth_m,
            K,
            cam_to_world,
            stride=stride,
            min_depth=min_depth,
            max_depth=max_depth,
            weight=weight,
        )
        ground = [item for item in samples if z_min <= item.z <= z_max]
        if publish and self.publisher is not None and ground:
            self.publisher.publish_samples(ground, voxel_size_m=self.voxel_size_m)
        return san_res, ground

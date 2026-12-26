"""Stateful per-episode quadruped camera ISP degradation pipeline."""

from __future__ import annotations

from typing import Sequence

import cv2
import numpy as np
from sim.tools.vln_sim.contracts import IspDegradationSpec


class IspDegrader:
    """Deterministic per-episode optical, exposure, noise, and codec degradation."""

    def __init__(self, spec: IspDegradationSpec) -> None:
        self.spec = spec
        self._warp_cache: dict[tuple[int, int], tuple[np.ndarray, np.ndarray]] = {}
        self.reset()

    def reset(self) -> None:
        """Reset RNG, auto-exposure state, and static per-episode biases."""
        self._rng = np.random.default_rng(int(self.spec.seed))
        ev_lo, ev_hi = self.spec.exposure_ev_range
        ev_bias = float(self._rng.uniform(ev_lo, ev_hi)) if ev_hi > ev_lo else float(ev_lo)
        self._static_gain = float(2.0 ** ev_bias)

        jitter = abs(float(self.spec.fov_jitter_deg))
        fov_delta = float(self._rng.uniform(-jitter, jitter)) if jitter > 0.0 else 0.0
        self._fov_zoom = 1.0 / max(0.75, 1.0 + fov_delta / 90.0)

        self._ema_lum: float | None = None
        self._last_frame: np.ndarray | None = None
        self._warp_cache.clear()

    def _lens_warp(self, img: np.ndarray) -> np.ndarray:
        k1 = float(self.spec.radial_k1)
        if abs(k1) < 1e-6 and abs(self._fov_zoom - 1.0) < 1e-6:
            return img

        h, w = img.shape[:2]
        key = (h, w)
        if key not in self._warp_cache:
            half_w = 0.5 * float(w)
            half_h = 0.5 * float(h)
            xn = ((np.arange(w, dtype=np.float32) + 0.5) - half_w) / half_w
            yn = ((np.arange(h, dtype=np.float32) + 0.5) - half_h) / half_w
            gx, gy = np.meshgrid(xn, yn)
            r2 = gx * gx + gy * gy
            # k1 < 0 models barrel distortion; dividing by (1 + k1 * r2) samples outward.
            radial = self._fov_zoom / np.maximum(0.3, 1.0 + k1 * r2)
            map_x = (half_w + gx * radial * half_w - 0.5).astype(np.float32)
            map_y = (half_h + gy * radial * half_w - 0.5).astype(np.float32)
            self._warp_cache[key] = (map_x, map_y)

        map_x, map_y = self._warp_cache[key]
        return cv2.remap(img, map_x, map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)

    def _motion_blur(self, img: np.ndarray, wz_radps: float) -> np.ndarray:
        scale = float(self.spec.motion_blur_scale)
        if scale <= 0.0 or abs(wz_radps) < 1e-4:
            return img

        w = img.shape[1]
        raw_len = abs(float(wz_radps)) * scale * max(4.0, float(w) / 60.0)
        k = int(round(raw_len))
        if k < 2:
            return img
        max_k = min(31, max(3, (w // 6) | 1))
        k = min(max_k, k | 1)
        kernel = np.full((1, k), 1.0 / float(k), dtype=np.float32)
        return cv2.filter2D(img, -1, kernel, borderType=cv2.BORDER_REPLICATE)

    def _ae_gain(self, img: np.ndarray) -> float:
        lum = float(
            0.299 * img[:, :, 0].mean()
            + 0.587 * img[:, :, 1].mean()
            + 0.114 * img[:, :, 2].mean()
        )
        lum = max(lum, 4.0)
        lag = int(self.spec.ae_lag_frames)
        if self._ema_lum is None or lag == 0:
            self._ema_lum = lum
            return 1.0
        alpha = 1.0 / float(lag + 1)
        self._ema_lum = (1.0 - alpha) * self._ema_lum + alpha * lum
        return float(np.clip(lum / max(self._ema_lum, 4.0), 0.35, 3.0))

    def apply(self, frame_rgb: np.ndarray, wz_radps: float = 0.0) -> np.ndarray:
        """Apply stateful ISP degradation to one RGB uint8 frame."""
        if frame_rgb.ndim != 3 or frame_rgb.shape[2] != 3:
            raise ValueError(f"expected (H, W, 3) RGB image, got shape {frame_rgb.shape}")
        img = np.ascontiguousarray(frame_rgb, dtype=np.uint8)
        if not self.spec.enabled:
            return img.copy()

        # Frame-repeat drop keeps timestamps aligned when wireless/camera packets stall.
        if (
            self._last_frame is not None
            and self.spec.drop_prob > 0.0
            and float(self._rng.random()) < self.spec.drop_prob
        ):
            return self._last_frame.copy()

        img = self._lens_warp(img)
        img = self._motion_blur(img, wz_radps)

        gain = self._static_gain * self._ae_gain(img)
        work = img.astype(np.float32) * gain
        sigma = float(self.spec.noise_sigma)
        if sigma > 0.0:
            work += self._rng.normal(0.0, sigma, size=work.shape).astype(np.float32)
        out = np.clip(np.rint(work), 0.0, 255.0).astype(np.uint8)

        quality = int(self.spec.jpeg_quality)
        if quality < 100:
            bgr = cv2.cvtColor(out, cv2.COLOR_RGB2BGR)
            ok, encoded = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
            if ok:
                decoded = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
                if decoded is not None:
                    out = cv2.cvtColor(decoded, cv2.COLOR_BGR2RGB)

        self._last_frame = out.copy()
        return out


def degrade_episode_frames(
    frames_rgb: list[np.ndarray],
    wz_radps: Sequence[float],
    spec: IspDegradationSpec,
) -> list[np.ndarray]:
    """Run ``IspDegrader`` deterministically over a full episode frame sequence."""
    if len(frames_rgb) != len(wz_radps):
        raise ValueError(
            f"frames_rgb ({len(frames_rgb)}) and wz_radps ({len(wz_radps)}) length mismatch"
        )
    degrader = IspDegrader(spec)
    return [degrader.apply(frame, float(wz)) for frame, wz in zip(frames_rgb, wz_radps)]

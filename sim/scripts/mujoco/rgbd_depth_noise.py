"""Physically grounded stereo-IR RGB-D depth degradation for MuJoCo follow stress tests."""

from __future__ import annotations

import cv2
import numpy as np

from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_fn

DEPTH_NOISE_PROFILES = ("none", "d435i", "harsh")

_PROFILE_PARAMS = {
    "d435i": {
        "shift_xy": (2.0, -1.0),
        "shift_jitter": 1.0,
        "edge_span_m": 0.25,
        "edge_drop_prob": 0.65,
        "edge_fly_prob": 0.20,
        "dark_luma": 65.0,
        "dark_drop_prob": 0.18,
        "patch_drop_prob": 0.07,
        "quad_a": 0.0045,
        "lin_b": 0.0030,
        "outlier_prob": 0.005,
        "max_range": 6.5,
    },
    "harsh": {
        "shift_xy": (4.0, -2.0),
        "shift_jitter": 2.0,
        "edge_span_m": 0.25,
        "edge_drop_prob": 0.82,
        "edge_fly_prob": 0.25,
        "dark_luma": 65.0,
        "dark_drop_prob": 0.38,
        "patch_drop_prob": 0.18,
        "quad_a": 0.0090,
        "lin_b": 0.0060,
        "outlier_prob": 0.020,
        "max_range": 5.5,
    },
}


def _py_apply_depth_degradation(
    depth_m: np.ndarray,
    rgb: np.ndarray | None,
    profile: str = "d435i",
    *,
    seed: int = 0,
) -> tuple[np.ndarray, dict[str, float]]:
    """Pure-Python reference stereo-IR RGB-D depth degradation."""
    depth = np.asarray(depth_m, dtype=np.float32)
    if profile == "none":
        valid = depth > 0.0
        return depth, {
            "valid_fraction": float(np.mean(valid)),
            "hole_fraction": float(np.mean(~valid)),
            "edge_fraction": 0.0,
        }
    if profile not in _PROFILE_PARAMS:
        raise ValueError(f"Unsupported depth noise profile: {profile!r}")

    cfg = _PROFILE_PARAMS[profile]
    rng = np.random.default_rng(int(seed))
    h, w = depth.shape[:2]

    # 1. Rigid + jittered RGB-D spatial misalignment (nearest-neighbor preserves silhouettes).
    dx = float(cfg["shift_xy"][0]) + float(rng.uniform(-cfg["shift_jitter"], cfg["shift_jitter"]))
    dy = float(cfg["shift_xy"][1]) + float(rng.uniform(-cfg["shift_jitter"], cfg["shift_jitter"]))
    affine = np.array([[1.0, 0.0, dx], [0.0, 1.0, dy]], dtype=np.float32)
    shifted = cv2.warpAffine(
        depth,
        affine,
        (w, h),
        flags=cv2.INTER_NEAREST,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=0.0,
    )

    # 2. Silhouette occlusion shadows & flying pixels along high depth-gradient edges.
    kernel = np.ones((5, 5), dtype=np.uint8)
    valid_in = shifted > 0.0
    filled_hi = np.where(valid_in, shifted, -1e6)
    filled_lo = np.where(valid_in, shifted, 1e6)
    local_max = cv2.dilate(filled_hi, kernel)
    local_min = cv2.erode(filled_lo, kernel)
    edge_mask = valid_in & (local_max > 0.0) & (local_min < 1e5) & ((local_max - local_min) > cfg["edge_span_m"])

    # 3. Correlated missing-patch blobs + dark-albedo IR dropout + sparse edge dropout/flying spikes.
    out = shifted.copy()
    low_h, low_w = max(8, h // 12), max(8, w // 12)
    low_noise = rng.random((low_h, low_w), dtype=np.float32)
    patch_field = cv2.resize(low_noise, (w, h), interpolation=cv2.INTER_LINEAR)
    patch_holes = patch_field < float(np.quantile(patch_field, float(cfg["patch_drop_prob"])))

    dark_holes = np.zeros((h, w), dtype=bool)
    if rgb is not None and rgb.shape[:2] == (h, w):
        rgb_f = rgb.astype(np.float32, copy=False)
        luma = 0.299 * rgb_f[..., 0] + 0.587 * rgb_f[..., 1] + 0.114 * rgb_f[..., 2]
        dark_holes = (luma < float(cfg["dark_luma"])) & (
            rng.random((h, w), dtype=np.float32) < float(cfg["dark_drop_prob"])
        )

    edge_draw = rng.random((h, w), dtype=np.float32)
    edge_holes = edge_mask & (edge_draw < float(cfg["edge_drop_prob"]))
    edge_fly = edge_mask & (~edge_holes) & (edge_draw < float(cfg["edge_drop_prob"]) + float(cfg["edge_fly_prob"]))
    if np.any(edge_fly):
        alpha = rng.random((h, w), dtype=np.float32)
        out[edge_fly] = local_min[edge_fly] + alpha[edge_fly] * (local_max[edge_fly] - local_min[edge_fly])

    # 4. Stereo quadratic range noise + sparse outliers + 1 mm uint16 hardware quantization.
    z_safe = np.clip(out, 0.3, 12.0)
    sigma = float(cfg["quad_a"]) * (z_safe * z_safe) + float(cfg["lin_b"]) * z_safe
    out = out + rng.normal(0.0, 1.0, size=(h, w)).astype(np.float32) * sigma

    outlier_mask = valid_in & (~edge_holes) & (rng.random((h, w), dtype=np.float32) < float(cfg["outlier_prob"]))
    if np.any(outlier_mask):
        out[outlier_mask] = rng.uniform(0.35, float(cfg["max_range"]), size=int(np.sum(outlier_mask))).astype(
            np.float32
        )

    # Zero out invalid range, holes, and quantize surviving readings to 1 mm steps.
    holes = (~valid_in) | patch_holes | dark_holes | edge_holes | (out < 0.30) | (out > float(cfg["max_range"]))
    out = np.round(np.clip(out, 0.0, float(cfg["max_range"])) * 1000.0) * np.float32(0.001)
    out[holes] = 0.0

    valid_out = out > 0.0
    return out.astype(np.float32), {
        "valid_fraction": float(np.mean(valid_out)),
        "hole_fraction": float(np.mean(~valid_out)),
        "edge_fraction": float(np.mean(edge_mask)),
    }


_rust_apply_depth_degradation = load_vision_fn("apply_depth_degradation", None)


def apply_depth_degradation(
    depth_m: np.ndarray,
    rgb: np.ndarray | None,
    profile: str = "d435i",
    *,
    seed: int = 0,
) -> tuple[np.ndarray, dict[str, float]]:
    """Inject stereo-IR holes, edge flying pixels, dark dropout, range noise, and RGB-D shift."""
    if not is_vision_core_disabled() and _rust_apply_depth_degradation is not None:
        depth = np.asarray(depth_m, dtype=np.float32)
        return _rust_apply_depth_degradation(depth, rgb, profile, int(seed))
    return _py_apply_depth_degradation(depth_m, rgb, profile, seed=seed)


def colorize_depth_with_holes(depth_m: np.ndarray, max_range: float = 8.0) -> np.ndarray:
    """Render valid depths with TURBO colormap and invalid holes in matte dark charcoal."""
    depth = np.asarray(depth_m, dtype=np.float32)
    norm = np.clip(depth / max(float(max_range), 1e-3), 0.0, 1.0)
    vis = cv2.applyColorMap((norm * 255.0).astype(np.uint8), cv2.COLORMAP_TURBO)
    vis[depth <= 0.0] = np.array([18, 18, 22], dtype=np.uint8)
    return vis

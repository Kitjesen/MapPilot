"""Physically grounded stereo-IR RGB-D depth degradation for MuJoCo sensor simulation."""

from __future__ import annotations

import cv2
import numpy as np

from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_fn

DEPTH_NOISE_PROFILES = ("none", "orbbec_355", "d435i", "harsh")

_PROFILE_ALIASES: dict[str, str] = {
    "none": "none",
    "orbbec_355": "orbbec_355",
    "orbbec355": "orbbec_355",
    "orbbec": "orbbec_355",
    "orbbec_335": "orbbec_355",
    "orbbec335": "orbbec_355",
    "orbbec_gemini_335": "orbbec_355",
    "orbbec_gemini_355": "orbbec_355",
    "gemini_335": "orbbec_355",
    "gemini335": "orbbec_355",
    "gemini_355": "orbbec_355",
    "gemini355": "orbbec_355",
    "335": "orbbec_355",
    "355": "orbbec_355",
    "奥比中光355": "orbbec_355",
    "奥比中光_355": "orbbec_355",
    "d435i": "d435i",
    "harsh": "harsh",
}

_PROFILE_PARAMS: dict[str, dict[str, object]] = {
    # Orbbec Gemini 335/355: active+passive hybrid stereo, global-shutter IR, hardware D2C.
    # Optimal 0.25-6.0 m (<= 1.5% RMSE @ 2 m) with degraded passive-stereo tail out to 10.0 m.
    "orbbec_355": {
        "shift_xy": (0.8, -0.4),
        "shift_jitter": 0.4,
        "edge_span_m": 0.25,
        "edge_drop_prob": 0.42,
        "edge_fly_prob": 0.14,
        "dark_luma": 40.0,
        "dark_drop_prob": 0.05,
        "patch_drop_prob": 0.025,
        "quad_a": 0.0028,
        "lin_b": 0.0016,
        "disparity_fb": 28.0,
        "disparity_step_px": 0.0625,
        "disparity_jitter_px": 0.075,
        "outlier_prob": 0.0,
        "far_outlier_prob": 0.004,
        "far_drop_prob": 0.14,
        "min_range": 0.25,
        "optimal_range": 6.0,
        "max_range": 10.0,
        "glass_drop_prob": 0.68,
        "glass_pass_prob": 0.18,
        "glass_spike_prob": 0.14,
    },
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
        "disparity_fb": 0.0,
        "disparity_step_px": 0.0,
        "disparity_jitter_px": 0.0,
        "outlier_prob": 0.005,
        "far_outlier_prob": 0.0,
        "far_drop_prob": 0.0,
        "min_range": 0.30,
        "optimal_range": 6.5,
        "max_range": 6.5,
        "glass_drop_prob": 0.78,
        "glass_pass_prob": 0.12,
        "glass_spike_prob": 0.10,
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
        "disparity_fb": 0.0,
        "disparity_step_px": 0.0,
        "disparity_jitter_px": 0.0,
        "outlier_prob": 0.020,
        "far_outlier_prob": 0.0,
        "far_drop_prob": 0.0,
        "min_range": 0.30,
        "optimal_range": 5.5,
        "max_range": 5.5,
        "glass_drop_prob": 0.84,
        "glass_pass_prob": 0.08,
        "glass_spike_prob": 0.08,
    },
}


def normalize_depth_noise_profile(profile: str) -> str:
    """Normalize canonical profile names and hardware aliases (e.g. ``gemini_335`` -> ``orbbec_355``)."""
    key = str(profile).strip().lower().replace("-", "_").replace(" ", "_")
    canonical = _PROFILE_ALIASES.get(key)
    if canonical is None:
        raise ValueError(f"Unsupported depth noise profile: {profile!r}")
    return canonical


def _apply_glass_ir_degradation(
    out: np.ndarray,
    shifted: np.ndarray,
    valid_in: np.ndarray,
    glass_shifted: np.ndarray,
    cfg: dict[str, object],
    rng: np.random.Generator,
) -> np.ndarray:
    """Inject IR pass-through, dropout holes, and specular reflection spikes inside glass pixels."""
    h, w = out.shape[:2]
    min_range = float(cfg["min_range"])
    max_range = float(cfg["max_range"])
    glass_active = glass_shifted & valid_in
    glass_holes = np.zeros((h, w), dtype=bool)
    if not np.any(glass_active):
        return glass_holes

    g_drop_p = float(cfg["glass_drop_prob"])
    g_pass_p = float(cfg["glass_pass_prob"])
    g_low_h, g_low_w = max(8, h // 10), max(8, w // 10)
    g_blob = cv2.resize(
        rng.random((g_low_h, g_low_w), dtype=np.float32),
        (w, h),
        interpolation=cv2.INTER_LINEAR,
    )
    g_draw = np.float32(0.65) * g_blob + np.float32(0.35) * rng.random((h, w), dtype=np.float32)

    g_vals = g_draw[glass_active]
    drop_thr = float(np.quantile(g_vals, g_drop_p))
    pass_thr = float(np.quantile(g_vals, min(1.0, g_drop_p + g_pass_p)))

    glass_holes = glass_active & (g_draw <= drop_thr)
    glass_pass = glass_active & (~glass_holes) & (g_draw <= pass_thr)
    glass_spikes = glass_active & (~glass_holes) & (~glass_pass)

    if np.any(glass_pass):
        non_glass_valid = (~glass_shifted) & valid_in
        z_glass = shifted[glass_pass]
        bg_ref = np.where(non_glass_valid, shifted, np.float32(0.0))
        bg_dil = cv2.dilate(bg_ref, np.ones((21, 21), dtype=np.uint8))
        local_bg = bg_dil[glass_pass]
        has_deeper_bg = local_bg > (z_glass + np.float32(0.35))
        synth_lo = np.minimum(np.float32(max_range - 0.1), z_glass + np.float32(0.45))
        synth_bg = np.clip(
            z_glass * rng.uniform(1.45, 2.75, size=z_glass.shape).astype(np.float32),
            synth_lo,
            np.float32(max_range),
        )
        pass_depth = np.where(has_deeper_bg, local_bg, synth_bg)
        pass_depth = pass_depth + rng.normal(0.0, 0.12, size=z_glass.shape).astype(np.float32)
        out[glass_pass] = np.clip(pass_depth, np.float32(min_range), np.float32(max_range))

    if np.any(glass_spikes):
        z_glass = shifted[glass_spikes]
        n_sp = int(np.sum(glass_spikes))
        mode = rng.random(n_sp, dtype=np.float32)
        near_hi = np.maximum(np.float32(min_range + 0.25), z_glass * np.float32(0.85))
        near_ghost = rng.uniform(min_range, near_hi).astype(np.float32)
        far_lo = np.minimum(np.float32(max_range - 0.2), z_glass + np.float32(0.15))
        far_clutter = rng.uniform(far_lo, max_range).astype(np.float32)
        glare = z_glass + rng.normal(0.0, 0.35, size=n_sp).astype(np.float32)
        spike_vals = np.where(mode < 0.40, near_ghost, np.where(mode < 0.75, far_clutter, glare))
        out[glass_spikes] = np.clip(spike_vals, np.float32(min_range), np.float32(max_range))

    return glass_holes


def _py_apply_depth_degradation(
    depth_m: np.ndarray,
    rgb: np.ndarray | None,
    profile: str = "d435i",
    *,
    seed: int = 0,
    glass_mask: np.ndarray | None = None,
) -> tuple[np.ndarray, dict[str, float]]:
    """Pure-Python reference stereo-IR RGB-D depth degradation."""
    canonical = normalize_depth_noise_profile(profile)
    depth = np.asarray(depth_m, dtype=np.float32)
    h, w = depth.shape[:2]

    glass_bool: np.ndarray | None = None
    if glass_mask is not None:
        glass_arr = np.asarray(glass_mask)
        if glass_arr.shape[:2] != (h, w):
            raise ValueError(f"glass_mask shape {glass_arr.shape[:2]} does not match depth shape {(h, w)}")
        glass_bool = glass_arr.astype(bool, copy=False)

    if canonical == "none":
        valid = depth > 0.0
        stats: dict[str, float] = {
            "valid_fraction": float(np.mean(valid)),
            "hole_fraction": float(np.mean(~valid)),
            "edge_fraction": 0.0,
        }
        if glass_bool is not None:
            stats["glass_fraction"] = float(np.mean(glass_bool))
        return depth, stats

    cfg = _PROFILE_PARAMS[canonical]
    rng = np.random.default_rng(int(seed))
    min_range = float(cfg["min_range"])
    opt_range = float(cfg["optimal_range"])
    max_range = float(cfg["max_range"])

    # 1. Rigid + jittered RGB-D spatial misalignment (nearest-neighbor preserves silhouettes).
    shift_xy = cfg["shift_xy"]
    assert isinstance(shift_xy, tuple)
    dx = float(shift_xy[0]) + float(rng.uniform(-float(cfg["shift_jitter"]), float(cfg["shift_jitter"])))
    dy = float(shift_xy[1]) + float(rng.uniform(-float(cfg["shift_jitter"]), float(cfg["shift_jitter"])))
    affine = np.array([[1.0, 0.0, dx], [0.0, 1.0, dy]], dtype=np.float32)
    shifted = cv2.warpAffine(
        depth,
        affine,
        (w, h),
        flags=cv2.INTER_NEAREST,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=0.0,
    )
    glass_shifted: np.ndarray | None = None
    if glass_bool is not None:
        glass_shifted = (
            cv2.warpAffine(
                glass_bool.astype(np.uint8),
                affine,
                (w, h),
                flags=cv2.INTER_NEAREST,
                borderMode=cv2.BORDER_CONSTANT,
                borderValue=0,
            )
            > 0
        )

    # 2. Silhouette occlusion shadows & flying pixels along high depth-gradient edges.
    kernel = np.ones((5, 5), dtype=np.uint8)
    valid_in = shifted > 0.0
    filled_hi = np.where(valid_in, shifted, -1e6)
    filled_lo = np.where(valid_in, shifted, 1e6)
    local_max = cv2.dilate(filled_hi, kernel)
    local_min = cv2.erode(filled_lo, kernel)
    edge_mask = valid_in & (local_max > 0.0) & (local_min < 1e5) & ((local_max - local_min) > float(cfg["edge_span_m"]))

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

    # 4. Stereo disparity quantization/speckle jitter + quadratic range noise + far-field tail.
    range_holes = valid_in & ((shifted < min_range) | (shifted > max_range))
    z_safe = np.clip(out, min_range, max(max_range, 12.0))
    fb = float(cfg["disparity_fb"])
    disp_step = float(cfg["disparity_step_px"])
    disp_jitter = float(cfg["disparity_jitter_px"])
    if fb > 0.0 and (disp_step > 0.0 or disp_jitter > 0.0):
        sp_h, sp_w = max(8, h // 8), max(8, w // 8)
        speckle = cv2.resize(
            rng.normal(0.0, 1.0, size=(sp_h, sp_w)).astype(np.float32),
            (w, h),
            interpolation=cv2.INTER_LINEAR,
        )
        sp_std = float(np.std(speckle))
        if sp_std > 1e-6:
            speckle = speckle / np.float32(sp_std)
        disp = np.float32(fb) / z_safe
        if disp_jitter > 0.0:
            disp = disp + speckle * np.float32(disp_jitter)
        if disp_step > 0.0:
            disp = np.round(disp / np.float32(disp_step)) * np.float32(disp_step)
        disp = np.maximum(disp, np.float32(0.25))
        out = np.where(valid_in & (~range_holes), np.float32(fb) / disp, out)

    far_span = max(max_range - opt_range, 1e-3)
    far_t = np.clip((z_safe - np.float32(opt_range)) / np.float32(far_span), 0.0, 1.0)
    sigma = float(cfg["quad_a"]) * (z_safe * z_safe) + float(cfg["lin_b"]) * z_safe
    if max_range > opt_range:
        sigma = sigma + far_t * np.float32(0.025) * z_safe
    out = out + rng.normal(0.0, 1.0, size=(h, w)).astype(np.float32) * sigma

    base_out_p = float(cfg["outlier_prob"])
    far_out_p = float(cfg["far_outlier_prob"])
    out_p = base_out_p + (far_t * far_out_p if max_range > opt_range else 0.0)
    outlier_mask = valid_in & (~edge_holes) & (~range_holes) & (rng.random((h, w), dtype=np.float32) < out_p)
    if np.any(outlier_mask):
        out[outlier_mask] = rng.uniform(0.35, max_range, size=int(np.sum(outlier_mask))).astype(np.float32)

    far_holes = np.zeros((h, w), dtype=bool)
    far_drop_p = float(cfg["far_drop_prob"])
    if max_range > opt_range and far_drop_p > 0.0:
        far_holes = valid_in & (rng.random((h, w), dtype=np.float32) < (far_t * np.float32(far_drop_p)))

    # 5. Material-aware transparent glass / specular IR pass-through & dropout.
    non_glass_holes = range_holes | patch_holes | dark_holes | edge_holes | far_holes
    if glass_shifted is not None:
        glass_holes = _apply_glass_ir_degradation(out, shifted, valid_in, glass_shifted, cfg, rng)
        holes = (
            (~valid_in)
            | range_holes
            | np.where(glass_shifted, glass_holes, non_glass_holes)
            | (out < min_range)
            | (out > max_range)
        )
    else:
        holes = (~valid_in) | non_glass_holes | (out < min_range) | (out > max_range)

    out = np.round(np.clip(out, 0.0, max_range) * 1000.0) * np.float32(0.001)
    out[holes] = 0.0

    valid_out = out > 0.0
    stats = {
        "valid_fraction": float(np.mean(valid_out)),
        "hole_fraction": float(np.mean(~valid_out)),
        "edge_fraction": float(np.mean(edge_mask)),
    }
    if glass_shifted is not None:
        stats["glass_fraction"] = float(np.mean(glass_shifted))
    return out.astype(np.float32), stats


_rust_apply_depth_degradation = load_vision_fn("apply_depth_degradation", None)


def apply_depth_degradation(
    depth_m: np.ndarray,
    rgb: np.ndarray | None,
    profile: str = "d435i",
    *,
    seed: int = 0,
    glass_mask: np.ndarray | None = None,
) -> tuple[np.ndarray, dict[str, float]]:
    """Inject stereo-IR holes, flying edge pixels, dark/block dropout, range noise, and optional glass IR faults."""
    canonical = normalize_depth_noise_profile(profile)
    depth = np.asarray(depth_m, dtype=np.float32)
    if glass_mask is not None:
        gm = np.asarray(glass_mask)
        if gm.shape[:2] != depth.shape[:2]:
            raise ValueError(
                f"glass_mask shape {gm.shape[:2]} does not match depth shape {depth.shape[:2]}"
            )
    if not is_vision_core_disabled() and _rust_apply_depth_degradation is not None:
        if glass_mask is None and canonical in ("none", "d435i", "harsh"):
            return _rust_apply_depth_degradation(depth, rgb, canonical, int(seed))
        try:
            return _rust_apply_depth_degradation(depth, rgb, canonical, int(seed), glass_mask)
        except (TypeError, ValueError):
            pass
    return _py_apply_depth_degradation(depth, rgb, canonical, seed=seed, glass_mask=glass_mask)


def apply_rgb_sensor_realism(
    rgb: np.ndarray,
    *,
    glass_mask: np.ndarray | None = None,
    seed: int = 0,
) -> np.ndarray:
    """Apply subtle Orbbec 355 CMOS shot/readout noise and optional specular glass glare realism."""
    src = np.asarray(rgb)
    if src.ndim < 2 or src.size == 0:
        return src.copy()

    h, w = src.shape[:2]
    work = src.astype(np.float32, copy=True)
    rng = np.random.default_rng(int(seed))

    # Poisson-like shot + dark readout noise (~1.5-2.0 DN RMS) preserves detector edge/color fidelity.
    sigma = np.float32(0.75) + np.float32(0.085) * np.sqrt(np.maximum(work, np.float32(0.0)))
    noise = rng.normal(0.0, 1.0, size=work.shape).astype(np.float32) * sigma
    work += noise

    if glass_mask is not None:
        gm = np.asarray(glass_mask)
        if gm.shape[:2] != (h, w):
            raise ValueError(f"glass_mask shape {gm.shape[:2]} does not match rgb shape {(h, w)}")
        glass_bool = gm.astype(bool, copy=False)
        if np.any(glass_bool):
            gh, gw = max(4, h // 16), max(4, w // 16)
            glare = cv2.resize(
                rng.uniform(0.25, 1.0, size=(gh, gw)).astype(np.float32),
                (w, h),
                interpolation=cv2.INTER_LINEAR,
            )
            if work.ndim == 3 and work.shape[2] >= 3:
                tint = np.array([8.0, 11.0, 14.0], dtype=np.float32)
                veil = glare[..., None] * tint
                work[glass_bool, :3] += veil[glass_bool]
            else:
                work[glass_bool] += glare[glass_bool] * np.float32(11.0)

    return np.clip(np.rint(work), 0.0, 255.0).astype(np.uint8)


def colorize_depth_with_holes(depth_m: np.ndarray, max_range: float = 10.0) -> np.ndarray:
    """Render valid depths with TURBO colormap and invalid holes in matte dark charcoal."""
    depth = np.asarray(depth_m, dtype=np.float32)
    norm = np.clip(depth / max(float(max_range), 1e-3), 0.0, 1.0)
    vis = cv2.applyColorMap((norm * 255.0).astype(np.uint8), cv2.COLORMAP_TURBO)
    vis[depth <= 0.0] = np.array([18, 18, 22], dtype=np.uint8)
    return vis

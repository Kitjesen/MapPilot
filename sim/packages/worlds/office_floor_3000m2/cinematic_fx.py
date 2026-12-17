#!/usr/bin/env python3
"""Physically-based optical post-processing pipeline for MuJoCo 4.1 architectural renders.

Combines MuJoCo's exact linear RGB render with its real 3D metric Z-depth buffer to add:
  1. Discontinuity-safe multi-scale Horizon Depth-SSAO (grounds furniture, wall-floor coves,
     ceiling joints, desk props & robot feet without foreground silhouette halos).
  2. Multi-tier HDR optical bloom & lens halation on emissive fixtures, opal pendants,
     recessed ceiling LEDs, screens, EXIT signs & sunlit 18F curtain windows.
  3. Subtle directional window daylight glare/scatter on interior architectural views.
  4. Calibrated ACES Filmic tone mapping, warm/cool architectural color balance, micro-contrast
     sharpening, and delicate optical lens vignette.
"""

from __future__ import annotations

import numpy as np
from PIL import Image, ImageFilter


def _gauss_blur_rgb(arr01: np.ndarray, radius: float, downscale: int = 1) -> np.ndarray:
    """Fast C-backed Gaussian blur via Pillow with optional downscale pyramid."""
    h, w, _ = arr01.shape
    u8 = np.clip(arr01 * 255.0, 0.0, 255.0).astype(np.uint8)
    im = Image.fromarray(u8, mode="RGB")
    if downscale > 1:
        im = im.resize((max(1, w // downscale), max(1, h // downscale)), Image.Resampling.BILINEAR)
    im = im.filter(ImageFilter.GaussianBlur(radius=radius))
    if downscale > 1:
        im = im.resize((w, h), Image.Resampling.BILINEAR)
    return np.asarray(im, dtype=np.float32) * (1.0 / 255.0)


def _gauss_blur_gray(arr01: np.ndarray, radius: float) -> np.ndarray:
    u8 = np.clip(arr01 * 255.0, 0.0, 255.0).astype(np.uint8)
    im = Image.fromarray(u8, mode="L").filter(ImageFilter.GaussianBlur(radius=radius))
    return np.asarray(im, dtype=np.float32) * (1.0 / 255.0)


def _shift_depth(z: np.ndarray, dy: int, dx: int) -> np.ndarray:
    """Edge-clamped 2D shift of metric depth map."""
    h, w = z.shape
    y0_src = max(0, -dy)
    y1_src = min(h, h - dy)
    x0_src = max(0, -dx)
    x1_src = min(w, w - dx)
    out = np.empty_like(z)
    out[y0_src + dy : y1_src + dy, x0_src + dx : x1_src + dx] = z[y0_src:y1_src, x0_src:x1_src]
    if dy > 0:
        out[:dy, :] = out[dy : dy + 1, :]
    elif dy < 0:
        out[h + dy :, :] = out[h + dy - 1 : h + dy, :]
    if dx > 0:
        out[:, :dx] = out[:, dx : dx + 1]
    elif dx < 0:
        out[:, w + dx :] = out[:, w + dx - 1 : w + dx]
    return out


def compute_depth_ssao(
    depth_m: np.ndarray,
    *,
    strength: float = 0.62,
    fine_radius_px: int = 4,
    wide_radius_px: int = 14,
) -> np.ndarray:
    """Range-attenuated multi-scale Horizon SSAO from exact MuJoCo metric Z-depth."""
    z = np.clip(np.nan_to_num(depth_m.astype(np.float32), nan=80.0, posinf=80.0), 0.15, 80.0)
    # Ignore skybox / far background (> 55m)
    valid = (z < 55.0).astype(np.float32)

    dirs = [(1, 0), (0, 1), (1, 1), (1, -1)]
    occ_total = np.zeros_like(z, dtype=np.float32)

    # Two physical occlusion scales: fine contact crevices (0.45m) + architectural room coves (1.35m)
    scales = [
        (fine_radius_px, 0.014, 0.48, 0.58),
        (wide_radius_px, 0.028, 1.35, 0.42),
    ]
    for rad, bias_m, max_d, weight in scales:
        occ_scale = np.zeros_like(z, dtype=np.float32)
        for dx_u, dy_u in dirs:
            dx = int(round(dx_u * rad))
            dy = int(round(dy_u * rad))
            zp = _shift_depth(z, dy, dx)
            zm = _shift_depth(z, -dy, -dx)
            # Concavity / horizon occlusion: neighbor closer than center within physical range [bias_m, max_d]
            for zn in (zp, zm):
                dz = z - zn
                in_range = (dz > bias_m) & (dz < max_d)
                # Smooth quadratic range attenuation -> zero dark halos at object silhouettes!
                t = np.clip((dz - bias_m) / max(max_d - bias_m, 1e-4), 0.0, 1.0)
                contrib = np.where(in_range, (t ** 0.72) * (1.0 - t * t), 0.0)
                occ_scale += contrib
            # Symmetric valley concavity boost (wall-floor & wall-ceiling 90-degree corners!)
            dz_avg = z - 0.5 * (zp + zm)
            val_ok = (dz_avg > bias_m * 0.8) & (np.abs(zp - zm) < max_d * 0.75) & (dz_avg < max_d * 0.8)
            tv = np.clip((dz_avg - bias_m * 0.8) / max(max_d * 0.6, 1e-4), 0.0, 1.0)
            occ_scale += np.where(val_ok, 0.9 * (tv ** 0.75) * (1.0 - tv * tv), 0.0)
        occ_total += weight * (occ_scale / (len(dirs) * 2.2))

    ao_raw = 1.0 - np.clip(occ_total * strength * 1.85, 0.0, 0.56) * valid
    # Gentle smoothing pass keeps AO silky noise-free
    return np.clip(_gauss_blur_gray(ao_raw, radius=1.2), 0.46, 1.0)


def _aces_filmic(x: np.ndarray) -> np.ndarray:
    """Narkowicz ACES Filmic tone mapping operator for photographic highlight roll-off."""
    a, b, c, d, e = 2.51, 0.03, 2.43, 0.59, 0.14
    return np.clip((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0)


def _shift_rgb(arr: np.ndarray, dy: int, dx: int) -> np.ndarray:
    """Zero-padded 2D image shift for directional volumetric god-ray accumulation."""
    h, w, c = arr.shape
    out = np.zeros_like(arr)
    y0_s = max(0, -dy)
    y1_s = min(h, h - dy)
    x0_s = max(0, -dx)
    x1_s = min(w, w - dx)
    if y1_s > y0_s and x1_s > x0_s:
        out[y0_s + dy : y1_s + dy, x0_s + dx : x1_s + dx] = arr[y0_s:y1_s, x0_s:x1_s]
    return out


def _compute_window_godrays(
    lin: np.ndarray,
    depth_m: np.ndarray,
    *,
    ray_dir_xy: tuple[float, float] = (1.0, 0.65),
    strength: float = 0.24,
) -> np.ndarray:
    """Physically-aligned 12-tap directional golden volumetric sun-shafts streaming from 18F windows."""
    z = np.clip(np.nan_to_num(depth_m.astype(np.float32), nan=80.0), 0.15, 80.0)
    lum = 0.2126 * lin[:, :, 0] + 0.7152 * lin[:, :, 1] + 0.0722 * lin[:, :, 2]
    # Isolate bright sky/window openings (distant depth > 4.2m + bright blue/gold sky chroma)
    sky_tint = np.clip((lin[:, :, 2] - lin[:, :, 0] * 0.72) * 3.5 + (lum - 0.58) * 1.8, 0.0, 1.0)
    win_mask = (z > 4.2).astype(np.float32) * (lum > 0.44).astype(np.float32) * sky_tint
    # Downscale 4x for silky smooth, fast directional Tyndall ray march
    h, w, _ = lin.shape
    sh, sw = max(1, h // 4), max(1, w // 4)
    src = np.clip(lin * win_mask[:, :, None], 0.0, 1.0)
    im_s = Image.fromarray(np.clip(src * 255.0, 0, 255).astype(np.uint8), mode="RGB").resize(
        (sw, sh), Image.Resampling.BILINEAR
    )
    seed = np.asarray(im_s, dtype=np.float32) * (1.0 / 255.0)
    acc = np.zeros_like(seed)
    dx_u, dy_u = ray_dir_xy
    n_taps = 14
    for k in range(1, n_taps + 1):
        decay = (1.0 - k / (n_taps + 2.0)) ** 1.35
        step = k * 3.8
        acc += _shift_rgb(seed, int(round(dy_u * step)), int(round(dx_u * step))) * decay
    acc *= 1.0 / (n_taps * 0.42)
    # Warm golden afternoon sunlight scatter tint (3800K Tyndall air dust glow)
    acc[:, :, 0] *= 1.24
    acc[:, :, 1] *= 1.04
    acc[:, :, 2] *= 0.76
    im_r = Image.fromarray(np.clip(acc * 255.0, 0, 255).astype(np.uint8), mode="RGB")
    im_r = im_r.filter(ImageFilter.GaussianBlur(radius=3.5)).resize((w, h), Image.Resampling.BILINEAR)
    return (np.asarray(im_r, dtype=np.float32) * (1.0 / 255.0)) * strength


def apply_cinematic_fx(
    rgb_u8: np.ndarray,
    depth_m: np.ndarray | None = None,
    *,
    interior_mode: bool = True,
    ssao_strength: float = 0.65,
    bloom_strength: float = 0.34,
    exposure: float = 1.12,
    godray_dir: tuple[float, float] = (1.0, 0.62),
    godray_strength: float = 0.26,
) -> np.ndarray:
    """Apply Depth-SSAO + Strict-Emissive HDR Bloom + Directional Window God-Rays + ACES Filmic grading."""
    srgb = rgb_u8.astype(np.float32) * (1.0 / 255.0)
    # 1. Decode to linear radiance space
    lin = np.power(np.clip(srgb, 0.0, 1.0), 2.2)

    # 2. Multiply true 3D Depth-SSAO into non-emissive surfaces (preserve self-lit LEDs/screens!)
    if depth_m is not None and ssao_strength > 1e-3:
        ao = compute_depth_ssao(
            depth_m,
            strength=ssao_strength,
            fine_radius_px=4 if interior_mode else 3,
            wide_radius_px=15 if interior_mode else 10,
        )
        lum = 0.2126 * lin[:, :, 0] + 0.7152 * lin[:, :, 1] + 0.0722 * lin[:, :, 2]
        emissive_protect = np.clip((lum - 0.78) / 0.20, 0.0, 1.0)
        ao_eff = ao * (1.0 - emissive_protect) + emissive_protect
        # Architectural cool-shadow crevice tint
        lin[:, :, 0] *= np.power(ao_eff, 1.05)
        lin[:, :, 1] *= np.power(ao_eff, 1.01)
        lin[:, :, 2] *= np.power(ao_eff, 0.94)

    # 3. Strict Emissive-Only HDR Optical Bloom (thr=0.89 linear ~= 0.95 sRGB -> ZERO white tile/whiteboard washout!)
    if bloom_strength > 1e-3:
        lum = 0.2126 * lin[:, :, 0] + 0.7152 * lin[:, :, 1] + 0.0722 * lin[:, :, 2]
        thr = 0.89 if interior_mode else 0.93
        knee = 0.07
        soft = np.clip((lum - thr + knee) / (2.0 * knee), 0.0, 1.0)
        mask = np.maximum(lum - thr, 0.0) + soft * soft * (0.5 * knee)
        scale = mask / np.maximum(lum, 1e-4)
        bright = np.clip(lin * scale[:, :, None] * 4.2, 0.0, 1.0)

        b1 = _gauss_blur_rgb(bright, radius=2.2, downscale=1)
        b2 = _gauss_blur_rgb(bright, radius=7.0, downscale=2)
        b3 = _gauss_blur_rgb(bright, radius=15.0, downscale=4)
        bloom = (0.46 * b1 + 0.34 * b2 + 0.20 * b3) * bloom_strength
        bloom[:, :, 0] *= 1.08
        bloom[:, :, 1] *= 1.01
        bloom[:, :, 2] *= 0.93
        lin = lin + bloom

    # 4. Directional Golden Afternoon Volumetric God-Rays streaming from 18F curtain windows!
    if interior_mode and depth_m is not None and godray_strength > 1e-3:
        lin = lin + _compute_window_godrays(lin, depth_m, ray_dir_xy=godray_dir, strength=godray_strength)

    # 5. Gentle shadow-toe lift (preserves dark oak/stool detail) + warm-highlight / cool-shadow split-tone + ACES Filmic
    if interior_mode:
        lin = lin + 0.010 * (1.0 - np.clip(lin * 2.5, 0.0, 1.0))
        # Subtle warm afternoon highlight / clean cool shadow architectural color grading
        lum2 = 0.2126 * lin[:, :, 0] + 0.7152 * lin[:, :, 1] + 0.0722 * lin[:, :, 2]
        hi_w = np.clip((lum2 - 0.35) / 0.55, 0.0, 1.0)
        lin[:, :, 0] *= 1.0 + 0.045 * hi_w
        lin[:, :, 1] *= 1.0 + 0.015 * hi_w
        lin[:, :, 2] *= 1.0 - 0.030 * hi_w + 0.025 * (1.0 - hi_w)

    graded = _aces_filmic(lin * exposure)
    out_srgb = np.power(np.clip(graded, 0.0, 1.0), 1.0 / 2.2)

    # 6. Subtle architectural micro-contrast sharpening (crisp stone veining, croissants & Kanban text)
    blur_micro = _gauss_blur_rgb(out_srgb, radius=0.9, downscale=1)
    out_srgb = np.clip(out_srgb + 0.18 * (out_srgb - blur_micro), 0.0, 1.0)

    # 7. Delicate 24mm architectural lens vignette (~5% corners on eye-level views)
    if interior_mode:
        h, w, _ = out_srgb.shape
        yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
        nx = (xx / max(w - 1, 1)) * 2.0 - 1.0
        ny = (yy / max(h - 1, 1)) * 2.0 - 1.0
        r2 = nx * nx + ny * ny
        vig = 1.0 - 0.055 * np.clip(r2 - 0.38, 0.0, 1.8)
        out_srgb = np.clip(out_srgb * vig[:, :, None], 0.0, 1.0)

    return np.clip(out_srgb * 255.0 + 0.5, 0.0, 255.0).astype(np.uint8)


def render_frame_fx(
    renderer: object,
    data: object,
    *,
    camera: object,
    scene_option: object,
    mujoco_mod: object,
    interior_mode: bool = True,
    ssao_strength: float = 0.65,
    bloom_strength: float = 0.34,
    exposure: float = 1.12,
    godray_dir: tuple[float, float] = (1.0, 0.62),
    godray_strength: float = 0.26,
    extra_scene_hook=None,
) -> np.ndarray:
    """Render MuJoCo RGB + exact metric Depth buffer and apply physically-based cinematic FX."""
    renderer.update_scene(data, camera=camera, scene_option=scene_option)
    renderer.scene.flags[mujoco_mod.mjtRndFlag.mjRND_SHADOW] = 1
    renderer.scene.flags[mujoco_mod.mjtRndFlag.mjRND_REFLECTION] = 1
    if extra_scene_hook is not None:
        extra_scene_hook(renderer.scene)
    rgb = renderer.render()

    renderer.enable_depth_rendering()
    try:
        depth_m = renderer.render()
    finally:
        renderer.disable_depth_rendering()

    return apply_cinematic_fx(
        rgb,
        depth_m,
        interior_mode=interior_mode,
        ssao_strength=ssao_strength,
        bloom_strength=bloom_strength,
        exposure=exposure,
        godray_dir=godray_dir,
        godray_strength=godray_strength,
    )

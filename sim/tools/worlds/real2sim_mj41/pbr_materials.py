"""Procedural multi-channel PBR textures (Albedo + Normal + ORM) and Filament lighting for MuJoCo 4.1.0."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import gaussian_filter

LIGHTING_PRESETS: dict[str, dict[str, Any]] = {
    "golden_afternoon": {
        "sky_rgb1": "0.80 0.88 0.98",
        "sky_rgb2": "0.28 0.48 0.78",
        "haze_rgba": "0.70 0.78 0.88 1",
        "headlight_diffuse": "0.06 0.07 0.08",
        "headlight_ambient": "0.06 0.07 0.09",
        "headlight_specular": "0.05 0.05 0.06",
        "lights": [
            # Primary warm late-afternoon sun balanced against cubemap IBL indirect irradiance
            '<light name="sun_key" pos="82 54 76" dir="-0.48 -0.36 -0.80" '
            'diffuse="0.72 0.65 0.54" specular="0.34 0.31 0.27" directional="true" castshadow="true"/>',
            # Subtle cool directional sky fill on shadowed north facades (IBL supplies base ambient)
            '<light name="sky_fill" pos="18 -60 58" dir="0.36 0.48 -0.80" '
            'diffuse="0.14 0.18 0.24" specular="0.06 0.08 0.10" directional="true" castshadow="false"/>',
            # Soft ground bounce rim for sculpted car fenders
            '<light name="street_rim" pos="50 20 34" dir="0.15 -0.22 -0.96" '
            'diffuse="0.06 0.06 0.06" specular="0.04 0.04 0.04" directional="true" castshadow="false"/>',
        ],
    },
    "crisp_daylight": {
        "sky_rgb1": "0.82 0.91 0.99",
        "sky_rgb2": "0.24 0.46 0.80",
        "haze_rgba": "0.80 0.87 0.95 1",
        "headlight_diffuse": "0.24 0.25 0.27",
        "headlight_ambient": "0.28 0.30 0.34",
        "headlight_specular": "0.14 0.14 0.16",
        "lights": [
            '<light name="sun_key" pos="68 42 92" dir="-0.34 -0.28 -0.90" '
            'diffuse="1.16 1.14 1.08" specular="0.46 0.46 0.44" directional="true" castshadow="true"/>',
            '<light name="sky_fill" pos="22 -52 64" dir="0.32 0.44 -0.84" '
            'diffuse="0.48 0.56 0.70" specular="0.14 0.16 0.20" directional="true" castshadow="false"/>',
        ],
    },
    "overcast_soft": {
        "sky_rgb1": "0.84 0.87 0.91",
        "sky_rgb2": "0.58 0.64 0.72",
        "haze_rgba": "0.80 0.83 0.87 1",
        "headlight_diffuse": "0.28 0.29 0.31",
        "headlight_ambient": "0.34 0.36 0.39",
        "headlight_specular": "0.12 0.12 0.14",
        "lights": [
            '<light name="sun_key" pos="60 30 96" dir="-0.22 -0.20 -0.95" '
            'diffuse="0.92 0.94 0.98" specular="0.26 0.27 0.28" directional="true" castshadow="true"/>',
            '<light name="sky_fill" pos="30 -50 70" dir="0.26 0.36 -0.89" '
            'diffuse="0.56 0.59 0.64" specular="0.10 0.10 0.12" directional="true" castshadow="false"/>',
        ],
    },
}


def get_lighting_preset(name: str = "golden_afternoon") -> dict[str, Any]:
    """Return a validated Filament lighting preset dict."""
    return LIGHTING_PRESETS.get(name, LIGHTING_PRESETS["golden_afternoon"])


def _height_to_normal(h: np.ndarray, strength: float = 3.2) -> np.ndarray:
    """Convert normalized heightmap [0, 1] into tangent-space RGB uint8 normal map."""
    gx = (np.roll(h, -1, axis=1) - np.roll(h, 1, axis=1)) * 0.5 * strength
    gy = (np.roll(h, -1, axis=0) - np.roll(h, 1, axis=0)) * 0.5 * strength
    nx, ny, nz = -gx, -gy, np.ones_like(h, dtype=np.float32)
    inv = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz + 1e-8)
    rgb = np.stack([(nx * inv * 0.5 + 0.5), (ny * inv * 0.5 + 0.5), (nz * inv * 0.5 + 0.5)], axis=-1)
    return np.clip(rgb * 255.0, 0.0, 255.0).astype(np.uint8)


def _fbm(
    size: int,
    seed: int,
    octaves: tuple[tuple[float, float], ...] = ((12.0, 0.48), (4.0, 0.32), (1.4, 0.20)),
) -> np.ndarray:
    """Seamless periodic fractional Brownian motion noise in [0, 1]."""
    rng = np.random.default_rng(seed)
    acc = np.zeros((size, size), dtype=np.float32)
    for sigma, weight in octaves:
        acc += gaussian_filter(rng.random((size, size), dtype=np.float32), sigma=sigma, mode="wrap") * weight
    lo = float(acc.min())
    span = max(float(acc.max()) - lo, 1e-6)
    return (acc - lo) / span


def _save_pbr(
    out_dir: Path,
    name: str,
    alb: np.ndarray,
    height: np.ndarray,
    ao: np.ndarray,
    rough: np.ndarray,
    metal: np.ndarray,
    normal_strength: float = 3.2,
) -> None:
    """Write albedo, tangent-space normal, and packed ORM (R=AO, G=Roughness, B=Metallic) maps."""
    Image.fromarray(np.clip(alb, 0.0, 255.0).astype(np.uint8)).save(out_dir / f"{name}_alb.png")
    Image.fromarray(_height_to_normal(height.astype(np.float32), normal_strength)).save(out_dir / f"{name}_nrm.png")
    orm = np.stack(
        [
            np.clip(ao * 255.0, 0.0, 255.0),
            np.clip(rough * 255.0, 0.0, 255.0),
            np.clip(metal * 255.0, 0.0, 255.0),
        ],
        axis=-1,
    ).astype(np.uint8)
    Image.fromarray(orm).save(out_dir / f"{name}_orm.png")


def _generate_asphalt_textures(out_dir: Path, size: int) -> None:
    rng = np.random.default_rng(101)
    n_coarse = _fbm(size, 102, ((18.0, 0.55), (6.5, 0.45)))
    n_med = _fbm(size, 103, ((3.0, 0.55), (1.2, 0.45)))
    speck = rng.random((size, size), dtype=np.float32)
    dark_speck = rng.random((size, size), dtype=np.float32)

    # Subtle polished tire-wear tracks along the tile U-axis (lower roughness, slightly darker)
    yy = np.linspace(0.0, 1.0, size, dtype=np.float32)[:, None]
    track = np.exp(-((yy - 0.28) / 0.11) ** 2) + np.exp(-((yy - 0.72) / 0.11) ** 2)
    track = np.clip(track, 0.0, 1.0)

    # Meandering tar-sealed cracks (periodic wrap via tiled drawing)
    crack_img = Image.new("L", (size, size), 0)
    cdraw = ImageDraw.Draw(crack_img)
    for c_idx in range(4):
        cx = float(rng.uniform(0.0, size))
        cy = float(rng.uniform(0.0, size))
        ang = float(rng.uniform(0.0, 2.0 * math.pi))
        pts = [(cx, cy)]
        steps = 26 + c_idx * 6
        for _ in range(steps):
            ang += float(rng.uniform(-0.48, 0.48))
            cx += math.cos(ang) * (size * 0.022)
            cy += math.sin(ang) * (size * 0.022)
            pts.append((cx, cy))
        for ox in (-size, 0, size):
            for oy in (-size, 0, size):
                shifted = [(px + ox, py + oy) for px, py in pts]
                cdraw.line(shifted, fill=255, width=max(1, size // 240))
    crack = gaussian_filter(np.asarray(crack_img, dtype=np.float32) / 255.0, sigma=0.85, mode="wrap")
    crack = np.clip(crack * 1.45, 0.0, 1.0)

    h_asp = 0.42 * n_coarse + 0.42 * n_med + 0.16 * speck - 0.28 * crack
    h_asp = np.clip(h_asp, 0.0, 1.0)

    base = 56.0 + 18.0 * n_coarse + 14.0 * n_med
    base += (speck > 0.92).astype(np.float32) * 34.0
    base -= (dark_speck > 0.90).astype(np.float32) * 14.0
    base -= track * 7.5
    base = base * (1.0 - 0.48 * crack) + 26.0 * crack

    alb = np.stack([base * 0.97, base * 0.99, base * 1.04], axis=-1)
    ao = np.clip(0.80 + 0.20 * h_asp - 0.26 * crack, 0.35, 1.0)
    rough = np.clip(0.84 - 0.14 * n_coarse - 0.14 * track - 0.28 * crack, 0.36, 0.96)
    metal = np.zeros((size, size), dtype=np.float32)
    _save_pbr(out_dir, "asphalt", alb, h_asp, ao, rough, metal, normal_strength=3.6)

    # Weathered thermoplastic white road marking / crosswalk paint over asphalt micro-grain
    wear = _fbm(size, 115, ((10.0, 0.5), (2.2, 0.5)))
    paint_mask = np.clip(0.86 + 0.24 * (wear - 0.5) - 0.35 * crack, 0.45, 1.0)
    paint_v = 232.0 * paint_mask + base * (1.0 - paint_mask)
    alb_mk = np.stack([paint_v * 1.00, paint_v * 0.99, paint_v * 0.96], axis=-1)
    _save_pbr(
        out_dir,
        "road_marking",
        alb_mk,
        np.clip(0.65 + 0.30 * h_asp, 0.0, 1.0),
        0.84 + 0.14 * h_asp,
        np.clip(0.58 + 0.18 * (1.0 - paint_mask), 0.45, 0.85),
        metal,
        normal_strength=2.2,
    )


def _generate_sidewalk_and_curb_textures(out_dir: Path, size: int) -> None:
    rng = np.random.default_rng(201)
    n_sw = _fbm(size, 202, ((12.0, 0.45), (3.0, 0.35), (1.0, 0.20)))
    metal = np.zeros((size, size), dtype=np.float32)

    # 60cm European concrete slabs in running-bond offset rows with beveled chamfers
    rows, cols = 8, 8
    rh, cw = size // rows, size // cols
    joint = np.ones((size, size), dtype=np.float32)
    bevel = np.ones((size, size), dtype=np.float32)
    slab_tint = np.zeros((size, size), dtype=np.float32)
    for r in range(rows):
        y0, y1 = r * rh, (r + 1) * rh
        off = (cw // 2) if (r % 2 == 1) else 0
        joint[y0 : min(size, y0 + 3), :] = 0.0
        bevel[y0 : min(size, y0 + 6), :] = np.minimum(bevel[y0 : min(size, y0 + 6), :], 0.65)
        bevel[max(0, y1 - 3) : y1, :] = np.minimum(bevel[max(0, y1 - 3) : y1, :], 0.65)
        for c in range(-1, cols + 1):
            x0 = c * cw + off
            x1 = x0 + cw
            xs0, xs1 = max(0, x0), min(size, x1)
            if xs1 > xs0:
                slab_tint[y0:y1, xs0:xs1] = float(rng.uniform(-11.0, 11.0))
            if 0 <= x0 < size:
                joint[y0:y1, x0 : min(size, x0 + 3)] = 0.0
                bevel[y0:y1, x0 : min(size, x0 + 6)] = np.minimum(bevel[y0:y1, x0 : min(size, x0 + 6)], 0.65)
            if 0 < x1 <= size:
                bevel[y0:y1, max(0, x1 - 3) : x1] = np.minimum(bevel[y0:y1, max(0, x1 - 3) : x1], 0.65)

    h_sw = gaussian_filter(0.55 * joint + 0.25 * bevel + 0.20 * n_sw, sigma=0.7, mode="wrap")
    sw_v = 172.0 + 18.0 * (n_sw - 0.5) + slab_tint
    sw_v = np.where(joint < 0.5, sw_v * 0.54, sw_v)
    alb_sw = np.stack([sw_v * 1.01, sw_v * 1.00, sw_v * 0.96], axis=-1)
    # Subtle warm dust / moss hint in mortar crevices
    moss_mask = (joint < 0.5) & (n_sw > 0.58)
    alb_sw[moss_mask, 1] += 10.0
    _save_pbr(
        out_dir,
        "sidewalk",
        alb_sw,
        h_sw,
        np.clip(0.56 + 0.44 * h_sw, 0.45, 1.0),
        np.clip(0.76 + 0.16 * (1.0 - joint), 0.68, 0.94),
        metal,
        normal_strength=4.2,
    )

    # Dressed concrete/granite beveled curbstone with expansion joints every 1m
    n_cb = _fbm(size, 212, ((8.0, 0.5), (1.6, 0.5)))
    cb_joint = np.ones((size, size), dtype=np.float32)
    step = size // 4
    for x in range(0, size, step):
        cb_joint[:, x : min(size, x + 4)] = 0.10
    yy = np.linspace(0.0, 1.0, size, dtype=np.float32)[:, None]
    edge_grime = 1.0 - 0.16 * np.exp(-((1.0 - yy) / 0.18) ** 2)
    cb_v = (182.0 + 22.0 * (n_cb - 0.5)) * edge_grime
    cb_v = np.where(cb_joint < 0.5, cb_v * 0.58, cb_v)
    alb_cb = np.stack([cb_v * 1.00, cb_v * 0.99, cb_v * 0.96], axis=-1)
    h_cb = gaussian_filter(0.65 * cb_joint + 0.35 * n_cb, sigma=0.8, mode="wrap")
    _save_pbr(out_dir, "curb", alb_cb, h_cb, 0.62 + 0.38 * cb_joint, np.full((size, size), 0.80, np.float32), metal, normal_strength=3.8)


def _generate_facade_textures(out_dir: Path, size: int) -> None:
    """Generate 4 European residential stucco facades with shutters, balconies, doors, and plain gables."""
    n_pl = _fbm(size, 401, ((14.0, 0.42), (3.6, 0.36), (1.0, 0.22)))
    n_weather = gaussian_filter(_fbm(size, 402, ((24.0, 0.6), (8.0, 0.4))), sigma=(16.0, 2.5), mode="wrap")
    yy = np.linspace(0.0, 1.0, size, dtype=np.float32)[:, None]
    eave_shade = 1.0 - 0.09 * np.exp(-((yy) / 0.08) ** 2)

    variants = [
        ("stucco_cream", "gable_cream", (228, 217, 198), (112, 134, 108), (132, 92, 62)),      # warm cream + sage shutters
        ("stucco_ochre", "gable_ochre", (220, 191, 148), (104, 84, 66), (118, 78, 52)),        # Tuscan ochre + timber shutters
        ("stucco_stone", "gable_stone", (204, 209, 214), (82, 106, 128), (94, 72, 58)),        # alpine limestone + slate-blue shutters
        ("stucco_terracotta", "gable_terracotta", (214, 174, 154), (92, 114, 96), (106, 68, 52)),  # muted rose-terracotta + olive shutters
    ]

    for fname, gname, base_rgb, shutter_rgb, door_rgb in variants:
        # 1) Plain matching gable plaster (zero windows!)
        g_arr = np.zeros((size, size, 3), dtype=np.float32)
        for ch in range(3):
            g_arr[..., ch] = base_rgb[ch] * eave_shade + (n_pl - 0.5) * 18.0 + (n_weather - 0.5) * 10.0
        _save_pbr(
            out_dir,
            gname,
            g_arr,
            0.76 + 0.14 * n_pl,
            np.full((size, size), 0.92, dtype=np.float32),
            np.full((size, size), 0.86, dtype=np.float32),
            np.zeros((size, size), dtype=np.float32),
            normal_strength=2.6,
        )

        # 2) Full 2-story European architectural facade (PIL y=0 top -> v=1 eave; y=size bottom -> v=0 plinth)
        img = Image.new("RGB", (size, size), base_rgb)
        draw = ImageDraw.Draw(img)
        h_f = np.full((size, size), 0.78, dtype=np.float32) + 0.08 * n_pl
        ao_f = np.full((size, size), 0.95, dtype=np.float32)
        ro_f = np.full((size, size), 0.85, dtype=np.float32)
        me_f = np.zeros((size, size), dtype=np.float32)

        # Dressed stone foundation plinth at bottom (y = 0.86..1.0)
        py0 = int(size * 0.86)
        draw.rectangle([0, py0, size, size], fill=(134, 131, 125))
        draw.rectangle([0, py0 - 6, size, py0 + 2], fill=(208, 204, 196))  # water-table stone cap
        for sy in range(py0 + 18, size, 22):
            draw.line([(0, sy), (size, sy)], fill=(96, 94, 90), width=2)
            h_f[sy : min(size, sy + 2), :] = 0.52
        for idx_r, sy in enumerate(range(py0, size, 22)):
            off = 24 if idx_r % 2 else 0
            for sx in range(off, size, 48):
                draw.line([(sx, sy), (sx, min(size, sy + 22))], fill=(98, 96, 92), width=2)
        h_f[py0 - 6 : py0 + 2, :] = 0.95
        h_f[py0 + 2 :, :] = np.maximum(h_f[py0 + 2 :, :], 0.86)
        ao_f[max(0, py0 - 10) : py0 - 5, :] = 0.72
        ao_f[py0 + 2 : min(size, py0 + 8), :] = 0.62

        # Mid-story string-course cornice trim
        cy0, cy1 = int(size * 0.455), int(size * 0.485)
        draw.rectangle([0, cy0, size, cy1], fill=(242, 238, 230))
        h_f[cy0:cy1, :] = 0.94
        ao_f[cy1 : min(size, cy1 + 8), :] = 0.64

        # Subtle eave crown molding at top edge
        draw.rectangle([0, 0, size, int(size * 0.032)], fill=(238, 234, 226))
        h_f[0 : int(size * 0.032), :] = 0.95
        ao_f[int(size * 0.032) : int(size * 0.062), :] = 0.66

        win_cols = [int(size * 0.12), int(size * 0.415), int(size * 0.71)]
        win_rows = [int(size * 0.11), int(size * 0.53)]
        ww, wh = int(size * 0.17), int(size * 0.255)
        sh_w = int(ww * 0.42)

        for r_idx, ry in enumerate(win_rows):
            for c_idx, cx in enumerate(win_cols):
                # Ground-floor center bay = European paneled wooden entrance door!
                if r_idx == 1 and c_idx == 1:
                    dx0, dy0 = cx - 4, ry - 6
                    dx1, dy1 = cx + ww + 4, py0 + 4
                    # Stone doorway architrave
                    draw.rectangle([dx0 - 7, dy0 - 7, dx1 + 7, dy1], fill=(236, 232, 224))
                    h_f[dy0 - 7 : dy1, dx0 - 7 : dx1 + 7] = 0.92
                    # Recessed timber door
                    draw.rectangle([dx0, dy0, dx1, dy1], fill=door_rgb)
                    # Transom glass fanlight at top of doorway
                    tr_y1 = dy0 + int((dy1 - dy0) * 0.20)
                    draw.rectangle([dx0 + 5, dy0 + 5, dx1 - 5, tr_y1], fill=(42, 58, 76))
                    draw.line([(dx0 + (dx1 - dx0) // 2, dy0 + 5), (dx0 + (dx1 - dx0) // 2, tr_y1)], fill=(232, 228, 220), width=2)
                    # Raised wooden door panels
                    mid_x = (dx0 + dx1) // 2
                    for p_y0, p_y1 in [(tr_y1 + 10, tr_y1 + 54), (tr_y1 + 64, dy1 - 14)]:
                        if p_y1 > p_y0 + 8:
                            draw.rectangle([dx0 + 8, p_y0, mid_x - 4, p_y1], outline=(76, 48, 32), width=2)
                            draw.rectangle([mid_x + 4, p_y0, dx1 - 8, p_y1], outline=(76, 48, 32), width=2)
                    # Brass handle accent
                    draw.rectangle([mid_x + 7, tr_y1 + 54, mid_x + 12, tr_y1 + 65], fill=(212, 184, 96))
                    h_f[dy0:dy1, dx0:dx1] = 0.34
                    ao_f[dy0 - 2 : dy0 + 8, dx0 - 2 : dx1 + 2] = 0.45
                    ro_f[dy0 + 5 : tr_y1, dx0 + 5 : dx1 - 5] = 0.08
                    ro_f[tr_y1 + 4 : dy1, dx0:dx1] = 0.56
                    me_f[dy0 + 5 : tr_y1, dx0 + 5 : dx1 - 5] = 0.24
                    continue

                # Louvered wooden shutters on outer bays (left & right columns)
                if c_idx in (0, 2):
                    for sx0, sx1 in [(cx - 5 - sh_w, cx - 5), (cx + ww + 5, cx + ww + 5 + sh_w)]:
                        xs0, xs1 = max(2, sx0), min(size - 2, sx1)
                        if xs1 > xs0 + 4:
                            draw.rectangle([xs0, ry - 2, xs1, ry + wh + 2], fill=shutter_rgb)
                            darker = tuple(max(12, int(v * 0.68)) for v in shutter_rgb)
                            draw.rectangle([xs0, ry - 2, xs1, ry + wh + 2], outline=darker, width=2)
                            for ly in range(ry + 6, ry + wh - 4, 7):
                                draw.line([(xs0 + 3, ly), (xs1 - 3, ly)], fill=darker, width=2)
                                h_f[ly : ly + 2, xs0 + 3 : xs1 - 3] = 0.72
                            h_f[ry - 2 : ry + wh + 2, xs0:xs1] = np.maximum(h_f[ry - 2 : ry + wh + 2, xs0:xs1], 0.87)
                            ro_f[ry - 2 : ry + wh + 2, xs0:xs1] = 0.54
                            ao_f[ry : ry + wh + 4, max(0, xs0 - 3) : xs0] = 0.62
                            ao_f[ry : ry + wh + 4, xs1 : min(size, xs1 + 3)] = 0.62

                # Molded window surround, header lintel & projecting stone sill
                draw.rectangle([cx - 5, ry - 5, cx + ww + 5, ry + wh + 5], fill=(242, 239, 232))
                draw.rectangle([cx - 8, ry - 9, cx + ww + 8, ry - 3], fill=(230, 226, 218))
                draw.rectangle([cx - 9, ry + wh + 2, cx + ww + 9, ry + wh + 11], fill=(192, 188, 180))
                h_f[ry - 9 : ry - 3, cx - 8 : cx + ww + 8] = 0.94
                h_f[ry + wh + 2 : ry + wh + 11, cx - 9 : cx + ww + 9] = 0.96
                ao_f[ry + wh + 11 : min(size, ry + wh + 20), cx - 7 : cx + ww + 7] = 0.60

                # Recessed dark blue-slate sky-reflective glass gradient + interior curtain hint
                draw.rectangle([cx, ry, cx + ww, ry + wh], fill=(32, 46, 64))
                draw.rectangle([cx + 4, ry + 4, cx + ww - 4, ry + int(wh * 0.55)], fill=(58, 82, 108))
                draw.rectangle([cx + 6, ry + 6, cx + int(ww * 0.36), ry + wh - 6], fill=(46, 62, 82))
                # White casement mullion cross
                mx = cx + ww // 2
                my = ry + int(wh * 0.38)
                draw.rectangle([mx - 2, ry, mx + 2, ry + wh], fill=(236, 235, 230))
                draw.rectangle([cx, my - 2, cx + ww, my + 2], fill=(236, 235, 230))

                # Physical PBR channels for recessed glass
                h_f[ry : ry + wh, cx : cx + ww] = 0.22
                ao_f[ry - 4 : ry + 6, cx - 4 : cx + ww + 4] = 0.46
                ro_f[ry + 3 : ry + wh - 3, cx + 3 : cx + ww - 3] = 0.07
                me_f[ry + 3 : ry + wh - 3, cx + 3 : cx + ww - 3] = 0.24

                # Wrought-iron Juliette balcony railing on upper-center window
                if r_idx == 0 and c_idx == 1:
                    by0, by1 = ry + int(wh * 0.62), ry + wh + 3
                    draw.rectangle([cx - 8, by0, cx + ww + 8, by0 + 3], fill=(42, 46, 52))
                    draw.rectangle([cx - 8, by1 - 3, cx + ww + 8, by1], fill=(42, 46, 52))
                    for bx in range(cx - 6, cx + ww + 7, 9):
                        draw.line([(bx, by0), (bx, by1)], fill=(42, 46, 52), width=2)
                    h_f[by0:by1, cx - 8 : cx + ww + 8] = np.maximum(h_f[by0:by1, cx - 8 : cx + ww + 8], 0.94)
                    ro_f[by0:by1, cx - 8 : cx + ww + 8] = 0.42
                    me_f[by0:by1, cx - 8 : cx + ww + 8] = 0.35

        arr_f = np.asarray(img, dtype=np.float32) * eave_shade[..., None]
        arr_f += (n_pl[..., None] - 0.5) * 16.0 + (n_weather[..., None] - 0.5) * 8.0
        _save_pbr(out_dir, fname, arr_f, h_f, ao_f, ro_f, me_f, normal_strength=4.6)


def _generate_roof_and_brick_textures(out_dir: Path, size: int) -> None:
    rng = np.random.default_rng(501)
    metal = np.zeros((size, size), dtype=np.float32)

    # 1) Sculpted European terracotta barrel clay tiles
    yy, xx = np.meshgrid(np.linspace(0.0, 1.0, size, dtype=np.float32), np.linspace(0.0, 1.0, size, dtype=np.float32), indexing="ij")
    cols_t, rows_t = 16, 12
    wave_x = 0.5 + 0.5 * np.sin(xx * 2.0 * math.pi * cols_t)
    row_phase = (yy * rows_t) % 1.0
    h_rt = np.clip(0.58 * (wave_x ** 0.85) + 0.42 * (1.0 - row_phase), 0.0, 1.0)
    n_rt = _fbm(size, 502, ((7.0, 0.5), (1.8, 0.5)))

    # Per-tile kiln variation
    r_idx = np.clip((yy * rows_t).astype(np.int32), 0, rows_t - 1)
    c_idx = np.clip((xx * cols_t).astype(np.int32), 0, cols_t - 1)
    tile_var = rng.uniform(-14.0, 14.0, size=(rows_t, cols_t)).astype(np.float32)[r_idx, c_idx]

    shade_t = 0.72 + 0.34 * h_rt + 0.14 * (n_rt - 0.5)
    alb_t = np.stack(
        [
            (172.0 + tile_var) * shade_t,
            (80.0 + tile_var * 0.55) * shade_t,
            (50.0 + tile_var * 0.35) * shade_t,
        ],
        axis=-1,
    )
    ao_t = np.clip(0.50 + 0.50 * h_rt - 0.22 * (row_phase > 0.90).astype(np.float32), 0.35, 1.0)
    ro_t = np.clip(0.68 + 0.14 * (1.0 - wave_x) + 0.08 * (n_rt - 0.5), 0.50, 0.88)
    _save_pbr(out_dir, "roof_terracotta", alb_t, h_rt, ao_t, ro_t, metal, normal_strength=5.8)

    # 2) Staggered dark charcoal-blue European slate shingles
    s_rows, s_cols = 14, 10
    sr = np.clip((yy * s_rows).astype(np.int32), 0, s_rows - 1)
    x_stagger = (xx * s_cols + (sr % 2) * 0.5) % s_cols
    sc = np.clip(x_stagger.astype(np.int32), 0, s_cols - 1)
    y_in = (yy * s_rows) % 1.0
    x_in = x_stagger % 1.0
    gap = (y_in > 0.91) | (x_in < 0.05) | (x_in > 0.95)
    h_sl = np.where(gap, 0.18, 0.55 + 0.38 * (1.0 - y_in) + 0.12 * n_rt)
    sl_var = rng.uniform(-10.0, 10.0, size=(s_rows, s_cols)).astype(np.float32)[sr, sc]
    shade_s = 0.78 + 0.26 * h_sl
    alb_s = np.stack(
        [
            (68.0 + sl_var) * shade_s,
            (75.0 + sl_var) * shade_s,
            (86.0 + sl_var * 1.1) * shade_s,
        ],
        axis=-1,
    )
    ao_s = np.where(gap, 0.42, 0.72 + 0.28 * (1.0 - y_in))
    ro_s = np.clip(0.54 + 0.16 * (1.0 - n_rt), 0.42, 0.78)
    _save_pbr(out_dir, "roof_slate", alb_s, h_sl, ao_s, ro_s, metal, normal_strength=5.2)

    # 3) Running-bond brick garden wall with recessed mortar & weathered variation
    h_br = np.full((size, size), 0.86, dtype=np.float32)
    alb_br = np.zeros((size, size, 3), dtype=np.float32)
    n_br = _fbm(size, 601, ((5.0, 0.5), (1.3, 0.5)))
    b_rows, b_cols = 16, 8
    rh, cw = size // b_rows, size // b_cols
    for r in range(b_rows):
        off = (cw // 2) if (r % 2 == 1) else 0
        for c in range(-1, b_cols + 1):
            y0, y1 = r * rh, (r + 1) * rh
            x0, x1 = c * cw + off, (c + 1) * cw + off
            tone = float(rng.uniform(-22.0, 20.0))
            bcol = np.array([158.0 + tone, 92.0 + tone * 0.62, 68.0 + tone * 0.45], dtype=np.float32)
            xs0, xs1 = max(0, x0 + 2), min(size, x1 - 2)
            ys0, ys1 = max(0, y0 + 2), min(size, y1 - 2)
            if xs1 > xs0 and ys1 > ys0:
                alb_br[ys0:ys1, xs0:xs1] = bcol
        h_br[r * rh : min(size, r * rh + 3), :] = 0.14
    mortar = alb_br.sum(axis=-1) < 1.0
    alb_br[mortar] = [176.0, 170.0, 158.0]
    h_br[mortar] = 0.14
    alb_br += (n_br[..., None] - 0.5) * 20.0
    _save_pbr(
        out_dir,
        "brick_wall",
        alb_br,
        gaussian_filter(h_br * 0.82 + n_br * 0.18, sigma=0.6, mode="wrap"),
        np.where(mortar, 0.50, 0.94),
        np.where(mortar, 0.92, 0.82),
        metal,
        normal_strength=4.8,
    )


def _generate_botanical_textures(out_dir: Path, size: int) -> None:
    """Generate crisp multi-leaf botanical foliage textures, fissured bark, and natural lawn."""
    metal = np.zeros((size, size), dtype=np.float32)

    def build_leaf_atlas(
        name: str,
        seed: int,
        base_dark: tuple[int, int, int],
        leaf_colors: list[tuple[int, int, int]],
        n_leaves: int,
        rx_range: tuple[float, float],
        ry_range: tuple[float, float],
    ) -> None:
        rng = np.random.default_rng(seed)
        alb_im = Image.new("RGB", (size, size), base_dark)
        h_im = Image.new("L", (size, size), 32)
        ao_im = Image.new("L", (size, size), 115)
        ro_im = Image.new("L", (size, size), 195)

        da = ImageDraw.Draw(alb_im)
        dh = ImageDraw.Draw(h_im)
        dao = ImageDraw.Draw(ao_im)
        dro = ImageDraw.Draw(ro_im)

        # Paint overlapping pointed botanical leaves wrapped periodically across tile boundaries
        for i in range(n_leaves):
            layer_t = i / max(1, n_leaves - 1)
            cx = float(rng.uniform(0.0, size))
            cy = float(rng.uniform(0.0, size))
            ang = float(rng.uniform(0.0, 2.0 * math.pi))
            lr = float(rng.uniform(*rx_range))
            wr = float(rng.uniform(*ry_range))
            ca, sa = math.cos(ang), math.sin(ang)

            # Pointed ovate leaf contour (8 vertices)
            local_pts = [
                (-lr, 0.0),
                (-0.55 * lr, 0.68 * wr),
                (0.05 * lr, wr),
                (0.62 * lr, 0.62 * wr),
                (lr, 0.0),
                (0.62 * lr, -0.62 * wr),
                (0.05 * lr, -wr),
                (-0.55 * lr, -0.68 * wr),
            ]
            rot_pts = [(cx + px * ca - py * sa, cy + px * sa + py * ca) for px, py in local_pts]
            rib_a = (cx - 0.85 * lr * ca, cy - 0.85 * lr * sa)
            rib_b = (cx + 0.85 * lr * ca, cy + 0.85 * lr * sa)

            c_base = leaf_colors[int(rng.integers(0, len(leaf_colors)))]
            jitter = float(rng.uniform(-12.0, 14.0))
            col = tuple(int(np.clip(c_base[k] * (0.80 + 0.34 * layer_t) + jitter, 14, 245)) for k in range(3))
            vein_col = tuple(int(np.clip(col[k] * 1.18 + 8, 20, 252)) for k in range(3))
            edge_col = tuple(int(np.clip(col[k] * 0.72, 8, 220)) for k in range(3))
            hv = int(70 + 175 * layer_t)
            aov = int(145 + 105 * layer_t)
            rov = int(128 + 38 * (1.0 - layer_t))  # waxy leaf sheen ~0.50-0.65

            # Periodic wrap around borders when leaf crosses edge
            ox_list = [0]
            oy_list = [0]
            if cx - lr < 0:
                ox_list.append(size)
            elif cx + lr >= size:
                ox_list.append(-size)
            if cy - lr < 0:
                oy_list.append(size)
            elif cy + lr >= size:
                oy_list.append(-size)

            for ox in ox_list:
                for oy in oy_list:
                    poly = [(px + ox, py + oy) for px, py in rot_pts]
                    da.polygon(poly, fill=col, outline=edge_col)
                    da.line([(rib_a[0] + ox, rib_a[1] + oy), (rib_b[0] + ox, rib_b[1] + oy)], fill=vein_col, width=1)
                    dh.polygon(poly, fill=hv, outline=max(20, hv - 45))
                    dao.polygon(poly, fill=aov, outline=max(60, aov - 65))
                    dro.polygon(poly, fill=rov)

        alb_arr = np.asarray(alb_im, dtype=np.float32)
        h_arr = gaussian_filter(np.asarray(h_im, dtype=np.float32) / 255.0, sigma=0.75, mode="wrap")
        ao_arr = gaussian_filter(np.asarray(ao_im, dtype=np.float32) / 255.0, sigma=0.8, mode="wrap")
        ro_arr = np.asarray(ro_im, dtype=np.float32) / 255.0
        _save_pbr(out_dir, name, alb_arr, h_arr, ao_arr, ro_arr, metal, normal_strength=5.2)

    # Sunlit canopy tips, natural mid-canopy oak/linden, deep interior shade, and dense privet hedge
    build_leaf_atlas(
        "foliage_sun",
        701,
        (46, 74, 30),
        [(94, 146, 56), (112, 160, 62), (82, 134, 52), (124, 168, 70)],
        n_leaves=680,
        rx_range=(size * 0.032, size * 0.056),
        ry_range=(size * 0.015, size * 0.028),
    )
    build_leaf_atlas(
        "foliage_mid",
        702,
        (28, 54, 24),
        [(62, 114, 46), (76, 128, 52), (52, 102, 42), (86, 134, 56)],
        n_leaves=720,
        rx_range=(size * 0.030, size * 0.054),
        ry_range=(size * 0.014, size * 0.027),
    )
    build_leaf_atlas(
        "foliage_deep",
        703,
        (18, 36, 18),
        [(38, 78, 34), (48, 92, 40), (32, 68, 30), (56, 98, 44)],
        n_leaves=720,
        rx_range=(size * 0.030, size * 0.052),
        ry_range=(size * 0.014, size * 0.026),
    )
    build_leaf_atlas(
        "hedge_leaf",
        704,
        (22, 44, 20),
        [(54, 104, 40), (70, 120, 48), (46, 92, 36), (84, 132, 52)],
        n_leaves=980,
        rx_range=(size * 0.020, size * 0.036),
        ry_range=(size * 0.010, size * 0.019),
    )
    # Keep "foliage" alias pointing to mid-canopy botanical leaf atlas for Round 2 compatibility
    for suffix in ("alb", "nrm", "orm"):
        src = out_dir / f"foliage_mid_{suffix}.png"
        dst = out_dir / f"foliage_{suffix}.png"
        dst.write_bytes(src.read_bytes())

    # Deeply fissured vertical tree bark with lichen flecks
    rng_bk = np.random.default_rng(710)
    fissure = gaussian_filter(rng_bk.random((size, size), dtype=np.float32), sigma=(16.0, 1.5), mode="wrap")
    fissure = (fissure - fissure.min()) / max(float(fissure.max() - fissure.min()), 1e-6)
    micro_bk = _fbm(size, 711, ((4.0, 0.5), (1.0, 0.5)))
    ridge = np.clip(0.76 * fissure + 0.24 * micro_bk, 0.0, 1.0)
    lichen = (_fbm(size, 712, ((6.0, 0.6), (2.0, 0.4))) > 0.78).astype(np.float32) * 0.32
    alb_bk = np.stack(
        [
            (64.0 + 48.0 * ridge) * (1.0 - lichen) + 122.0 * lichen,
            (50.0 + 38.0 * ridge) * (1.0 - lichen) + 130.0 * lichen,
            (38.0 + 26.0 * ridge) * (1.0 - lichen) + 104.0 * lichen,
        ],
        axis=-1,
    )
    _save_pbr(out_dir, "bark", alb_bk, ridge, 0.46 + 0.54 * ridge, np.full((size, size), 0.92, np.float32), metal, normal_strength=6.0)

    # Natural lawn grass with fine directional blade micro-texture & sunlit mottling
    n_g1 = _fbm(size, 301, ((22.0, 0.55), (6.5, 0.45)))
    n_g2 = _fbm(size, 302, ((1.6, 0.6), (0.6, 0.4)))
    blades = gaussian_filter(np.random.default_rng(303).random((size, size), dtype=np.float32), sigma=(2.2, 0.55), mode="wrap")
    blades = (blades - blades.min()) / max(float(blades.max() - blades.min()), 1e-6)
    alb_g = np.stack(
        [
            68.0 + 36.0 * n_g1 + 14.0 * n_g2 + 12.0 * (blades - 0.5),
            114.0 + 42.0 * n_g1 + 18.0 * n_g2 + 16.0 * (blades - 0.5),
            48.0 + 22.0 * n_g1 + 10.0 * n_g2 + 8.0 * (blades - 0.5),
        ],
        axis=-1,
    )
    h_g = 0.35 * n_g1 + 0.35 * n_g2 + 0.30 * blades
    _save_pbr(out_dir, "lawn", alb_g, h_g, 0.72 + 0.28 * blades, np.full((size, size), 0.88, np.float32), metal, normal_strength=3.0)

    # Neutral studio apron ground plinth
    n_plth = _fbm(size, 801, ((16.0, 0.6), (4.0, 0.4)))
    v_p = 180.0 + 14.0 * n_plth
    _save_pbr(
        out_dir,
        "plinth",
        np.stack([v_p * 0.97, v_p * 0.99, v_p * 1.02], axis=-1),
        n_plth,
        np.full((size, size), 0.95, np.float32),
        np.full((size, size), 0.90, np.float32),
        metal,
        normal_strength=1.2,
    )


def _generate_skybox_cubemap(out_dir: Path, size: int) -> None:
    """Generate a procedural outdoor daylight skybox cubemap (3x4 horizontal cross) for sky + Filament IBL reflections."""
    tile = max(128, min(256, size // 2))
    canvas = np.zeros((3 * tile, 4 * tile, 3), dtype=np.float32)

    # Smooth horizontal-seamless cumulus cloud layer across the 4 side faces (width = 4 * tile)
    rng = np.random.default_rng(909)
    strip_h, strip_w = tile, 4 * tile
    c1 = gaussian_filter(rng.random((strip_h, strip_w), dtype=np.float32), sigma=(tile * 0.055, tile * 0.14), mode="wrap")
    c2 = gaussian_filter(rng.random((strip_h, strip_w), dtype=np.float32), sigma=(tile * 0.024, tile * 0.055), mode="wrap")
    clouds = 0.65 * ((c1 - c1.min()) / max(float(c1.max() - c1.min()), 1e-6)) + 0.35 * (
        (c2 - c2.min()) / max(float(c2.max() - c2.min()), 1e-6)
    )
    clouds = np.clip((clouds - 0.56) * 3.1, 0.0, 1.0)

    yy = np.linspace(0.0, 1.0, tile, dtype=np.float32)[:, None]  # 0=top(+Z), 0.5=horizon, 1=bottom(-Z)
    # Filament generates full physical IBL irradiance from file-backed skyboxes; mid-tone sky values prevent blowout.
    sky_t = np.clip(yy / 0.54, 0.0, 1.0) ** 1.45
    zenith = np.array([42.0, 76.0, 134.0], dtype=np.float32)
    horizon = np.array([124.0, 142.0, 168.0], dtype=np.float32)
    sky_grad = zenith * (1.0 - sky_t[..., None]) + horizon * sky_t[..., None]

    # Cloud visibility peaks mid-sky above horizon and fades smoothly into horizon mist
    cloud_band = np.exp(-((yy - 0.30) / 0.13) ** 2) * (yy < 0.50).astype(np.float32)
    cloud_alpha = clouds * cloud_band * 0.65
    cloud_col = np.array([178.0, 182.0, 188.0], dtype=np.float32)
    upper = sky_grad * (1.0 - cloud_alpha[..., None]) + cloud_col * cloud_alpha[..., None]

    # Warm late-afternoon sun glow on +X/+Y quadrant (seam between F and R faces)
    xx = np.linspace(0.0, 1.0, strip_w, dtype=np.float32)[None, :]
    d_sun = np.hypot((xx - 0.56) * 4.0, (yy - 0.24) * 1.4)
    sun_glow = np.exp(-(d_sun / 0.24) ** 2) * 0.45 + np.exp(-(d_sun / 0.06) ** 2) * 0.72
    sun_col = np.array([224.0, 208.0, 180.0], dtype=np.float32)
    upper = np.clip(upper + sun_glow[..., None] * (sun_col - upper) * 0.60, 0.0, 255.0)

    # Lower hemisphere smoothly transitions from horizon haze into muted ground bounce (no grey horizon band)
    gnd_t = np.clip((yy - 0.54) / 0.46, 0.0, 1.0) ** 0.85
    gnd_near = horizon * 0.94
    gnd_deep = np.array([62.0, 68.0, 66.0], dtype=np.float32)
    lower = gnd_near * (1.0 - gnd_t[..., None]) + gnd_deep * gnd_t[..., None]

    side_strip = np.where(yy[..., None] <= 0.54, upper, lower)
    canvas[tile : 2 * tile, :, :] = side_strip

    # Top face (+Z zenith) with faint high wispy cirrus matching upper rim of side faces
    zc = gaussian_filter(rng.random((tile, tile), dtype=np.float32), sigma=tile * 0.09, mode="wrap")
    zc = np.clip(((zc - zc.min()) / max(float(zc.max() - zc.min()), 1e-6) - 0.62) * 2.2, 0.0, 0.35)
    up_face = zenith[None, None, :] * (1.0 - zc[..., None]) + cloud_col[None, None, :] * zc[..., None]
    canvas[0:tile, tile : 2 * tile, :] = up_face

    # Bottom face (-Z ground bounce)
    canvas[2 * tile : 3 * tile, tile : 2 * tile, :] = gnd_deep[None, None, :]

    Image.fromarray(np.clip(canvas, 0.0, 255.0).astype(np.uint8)).save(out_dir / "skybox_day.png")


def generate_pbr_suite(out_dir: Path, size: int = 512) -> dict[str, Path]:
    """Generate the full multi-channel PBR texture suite (albedo + normal + ORM) and daylight skybox in out_dir."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    _generate_asphalt_textures(out_dir, size)
    _generate_sidewalk_and_curb_textures(out_dir, size)
    _generate_facade_textures(out_dir, size)
    _generate_roof_and_brick_textures(out_dir, size)
    _generate_botanical_textures(out_dir, size)
    _generate_skybox_cubemap(out_dir, size)
    return {p.stem: p for p in sorted(out_dir.glob("*.png"))}


def _pbr_mat_xml(
    textures_dir: Path,
    name: str,
    tex_base: str,
    texrepeat: str = "1 1",
    texuniform: bool = False,
) -> list[str]:
    """Emit MuJoCo 4.1.0 Filament PBR texture + material XML (no colorspace attribute)."""
    tu = ' texuniform="true"' if texuniform else ""
    alb = (textures_dir / f"{tex_base}_alb.png").as_posix()
    nrm = (textures_dir / f"{tex_base}_nrm.png").as_posix()
    orm = (textures_dir / f"{tex_base}_orm.png").as_posix()
    return [
        f'<texture name="t_{name}_alb" type="2d" file="{alb}"/>',
        f'<texture name="t_{name}_nrm" type="2d" file="{nrm}"/>',
        f'<texture name="t_{name}_orm" type="2d" file="{orm}"/>',
        f'<material name="mat_{name}" texrepeat="{texrepeat}"{tu}>'
        f'<layer texture="t_{name}_alb" role="rgb"/>'
        f'<layer texture="t_{name}_nrm" role="normal"/>'
        f'<layer texture="t_{name}_orm" role="orm"/>'
        f"</material>",
    ]


def build_material_and_lighting_xml(
    textures_dir: Path,
    *,
    lighting_preset: str = "golden_afternoon",
    show_visual: bool = True,
    show_colliders: bool = False,
    collider_alpha: float = 0.42,
) -> tuple[list[str], list[str]]:
    """Build MuJoCo 4.1.0 Filament PBR <asset> material/texture XML and <worldbody> lighting XML."""
    textures_dir = Path(textures_dir)
    preset = get_lighting_preset(lighting_preset)
    col_a = 1.0 if not show_visual else collider_alpha

    sky_path = textures_dir / "skybox_day.png"
    if sky_path.is_file():
        material_xml: list[str] = [
            f'<texture name="skybox_env" type="skybox" file="{sky_path.as_posix()}" '
            'gridsize="3 4" gridlayout=".U..LFRB.D.."/>',
        ]
    else:
        material_xml = [
            f'<texture type="skybox" builtin="gradient" rgb1="{preset["sky_rgb1"]}" '
            f'rgb2="{preset["sky_rgb2"]}" width="512" height="512"/>',
        ]

    # Textured multi-channel PBR materials (albedo + normal + ORM)
    material_xml += _pbr_mat_xml(textures_dir, "asphalt", "asphalt")
    material_xml += _pbr_mat_xml(textures_dir, "road_marking", "road_marking")
    material_xml += _pbr_mat_xml(textures_dir, "curb_stone", "curb", "0.5 1.0", texuniform=True)
    material_xml += _pbr_mat_xml(textures_dir, "sidewalk", "sidewalk")
    material_xml += _pbr_mat_xml(textures_dir, "lawn", "lawn")

    # 4 European residential facade styles + matching plain gable stuccos
    facade_names = ["stucco_cream", "stucco_ochre", "stucco_stone", "stucco_terracotta"]
    gable_names = ["gable_cream", "gable_ochre", "gable_stone", "gable_terracotta"]
    for idx, (fname, gname) in enumerate(zip(facade_names, gable_names)):
        material_xml += _pbr_mat_xml(textures_dir, f"stucco_{idx}", fname)
        material_xml += _pbr_mat_xml(textures_dir, f"gable_{idx}", gname)

    material_xml += _pbr_mat_xml(textures_dir, "roof_terracotta", "roof_terracotta")
    material_xml += _pbr_mat_xml(textures_dir, "roof_slate", "roof_slate")
    material_xml += _pbr_mat_xml(textures_dir, "brick_wall", "brick_wall", "0.42 0.52", texuniform=True)
    material_xml += _pbr_mat_xml(textures_dir, "brick_wall_uv", "brick_wall")

    # Botanical foliage & bark PBR materials (for UV-mapped leaf clusters & trunks)
    material_xml += _pbr_mat_xml(textures_dir, "foliage_sun", "foliage_sun")
    material_xml += _pbr_mat_xml(textures_dir, "foliage_mid", "foliage_mid")
    material_xml += _pbr_mat_xml(textures_dir, "foliage_deep", "foliage_deep")
    material_xml += _pbr_mat_xml(textures_dir, "hedge_leaf", "hedge_leaf")
    material_xml += _pbr_mat_xml(textures_dir, "foliage", "foliage", "0.42 0.42", texuniform=True)
    material_xml += _pbr_mat_xml(textures_dir, "bark", "bark")
    material_xml += _pbr_mat_xml(textures_dir, "bark_uniform", "bark", "0.8 0.5", texuniform=True)
    material_xml += _pbr_mat_xml(textures_dir, "plinth", "plinth", "0.08 0.08", texuniform=True)

    # Architectural trim, street furniture, daylight-calibrated automotive clearcoat, robot & colliders
    material_xml += [
        '<material name="mat_curb" rgba="0.76 0.75 0.72 1" roughness="0.80" metallic="0.0"/>',
        '<material name="mat_coping" rgba="0.82 0.80 0.75 1" roughness="0.74" metallic="0.0"/>',
        '<material name="mat_marking" rgba="0.95 0.96 0.96 1" roughness="0.60" metallic="0.0"/>',
        '<material name="mat_gable" rgba="0.86 0.81 0.74 1" roughness="0.85" metallic="0.0"/>',
        '<material name="mat_fascia" rgba="0.93 0.92 0.89 1" roughness="0.70" metallic="0.0"/>',
        '<material name="mat_soffit" rgba="0.78 0.74 0.68 1" roughness="0.86" metallic="0.0"/>',
        '<material name="mat_plinth_stone" rgba="0.54 0.53 0.51 1" roughness="0.86" metallic="0.0"/>',
        '<material name="mat_ridge_terracotta" rgba="0.62 0.28 0.18 1" roughness="0.68" metallic="0.0"/>',
        '<material name="mat_ridge_slate" rgba="0.24 0.27 0.31 1" roughness="0.58" metallic="0.0"/>',
        '<material name="mat_chimney" rgba="0.58 0.34 0.26 1" roughness="0.86" metallic="0.0"/>',
        '<material name="mat_chimney_cap" rgba="0.74 0.72 0.69 1" roughness="0.78" metallic="0.0"/>',
        '<material name="mat_pole_metal" rgba="0.64 0.68 0.72 1" roughness="0.32" metallic="0.46"/>',
        '<material name="mat_lamp_glow" rgba="0.99 0.96 0.84 1" roughness="0.14" metallic="0.04" emission="0.58"/>',
        # Daylight-balanced European automotive clearcoat palette calibrated for skybox reflections
        '<material name="r3_car_0" rgba="0.16 0.36 0.64 1" roughness="0.12" metallic="0.32"/>',  # metallic sapphire
        '<material name="r3_car_1" rgba="0.76 0.80 0.84 1" roughness="0.13" metallic="0.38"/>',  # liquid silver
        '<material name="r3_car_2" rgba="0.26 0.30 0.36 1" roughness="0.14" metallic="0.30"/>',  # graphite grey
        '<material name="r3_car_3" rgba="0.66 0.14 0.16 1" roughness="0.12" metallic="0.32"/>',  # crimson metallic
        '<material name="r3_car_4" rgba="0.90 0.91 0.92 1" roughness="0.14" metallic="0.20"/>',  # pearl white
        '<material name="r3_car_5" rgba="0.14 0.34 0.24 1" roughness="0.13" metallic="0.30"/>',  # forest green
        '<material name="r3_car_6" rgba="0.60 0.54 0.44 1" roughness="0.14" metallic="0.34"/>',  # champagne bronze
        # Round 2 aliases for side-by-side showcase compatibility
        '<material name="r2_car_0" rgba="0.22 0.44 0.72 1" roughness="0.18" metallic="0.26"/>',
        '<material name="r2_car_1" rgba="0.76 0.79 0.83 1" roughness="0.20" metallic="0.32"/>',
        '<material name="r2_car_2" rgba="0.34 0.38 0.44 1" roughness="0.22" metallic="0.24"/>',
        '<material name="r2_car_3" rgba="0.70 0.22 0.22 1" roughness="0.18" metallic="0.26"/>',
        '<material name="r2_car_4" rgba="0.90 0.91 0.92 1" roughness="0.18" metallic="0.18"/>',
        '<material name="car_glass" rgba="0.09 0.15 0.22 1" roughness="0.04" metallic="0.32"/>',
        '<material name="car_trim" rgba="0.14 0.15 0.17 1" roughness="0.72" metallic="0.08"/>',
        '<material name="car_tire" rgba="0.10 0.10 0.11 1" roughness="0.90" metallic="0.0"/>',
        '<material name="car_alloy" rgba="0.82 0.85 0.88 1" roughness="0.16" metallic="0.54"/>',
        '<material name="car_headlight" rgba="0.99 0.98 0.92 1" roughness="0.08" metallic="0.10" emission="0.48"/>',
        '<material name="car_taillight" rgba="0.88 0.12 0.10 1" roughness="0.12" metallic="0.08" emission="0.36"/>',
        '<material name="car_plate" rgba="0.95 0.96 0.98 1" roughness="0.48" metallic="0.02"/>',
        # Quadruped robot materials
        '<material name="robot_body" rgba="0.94 0.96 0.98 1" roughness="0.24" metallic="0.22"/>',
        '<material name="robot_dark" rgba="0.18 0.21 0.26 1" roughness="0.42" metallic="0.26"/>',
        '<material name="robot_accent" rgba="0.04 0.78 0.96 1" roughness="0.26" emission="0.24"/>',
        # Round 0 clay baseline materials
        '<material name="clay_bldg" rgba="0.82 0.75 0.65 1" roughness="0.90"/>',
        '<material name="clay_fence" rgba="0.62 0.44 0.35 1" roughness="0.90"/>',
        '<material name="clay_veg" rgba="0.28 0.54 0.30 1" roughness="0.92"/>',
        '<material name="clay_veh" rgba="0.26 0.48 0.72 1" roughness="0.45"/>',
        # Crisp matte physics collider visualization materials calibrated for IBL
        '<material name="col_ground" rgba="0.18 0.34 0.36 1.0" roughness="0.94" metallic="0.0"/>',
        f'<material name="col_car" rgba="0.80 0.28 0.14 {col_a:.2f}" roughness="{0.92 if not show_visual else 0.84:.2f}" metallic="0.0"/>',
        f'<material name="col_wall" rgba="0.34 0.22 0.66 {col_a * (1.0 if not show_visual else 0.74):.2f}" roughness="0.94" metallic="0.0"/>',
        f'<material name="col_cyl" rgba="0.86 0.64 0.12 {1.0 if not show_visual else 0.80:.2f}" roughness="0.90" metallic="0.0"/>',
        f'<material name="col_overhang" rgba="0.14 0.60 0.52 {col_a:.2f}" roughness="0.92" metallic="0.0"/>',
        f'<material name="robot_col" rgba="0.04 0.72 0.84 {0.96 if not show_visual else 0.52:.2f}" roughness="0.84" metallic="0.0"/>',
    ]

    lighting_xml = list(preset["lights"])
    return material_xml, lighting_xml

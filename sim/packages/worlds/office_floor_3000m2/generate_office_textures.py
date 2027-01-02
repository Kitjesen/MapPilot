#!/usr/bin/env python3
"""Generate calibrated photorealistic architectural surfaces, screens, 18F skyline & signage textures.

Color-grades downloaded CC0 Poly Haven photographic textures to true Grade-A skyscraper office
albedos (preserving photographic grain/grout/stone flecks while eliminating muddy brown walls,
sandy floors, and white-clipped marble) and generates crisp multi-screen UIs, café menu/tiles,
18F urban skyline backdrop, elevator displays, acoustic ceiling grid, and framed artwork.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

PKG_DIR = Path(__file__).resolve().parent
ASSETS_PBR = PKG_DIR / "assets" / "pbr"


def _load_font(size: int, bold: bool = True) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = (
        [r"C:\Windows\Fonts\segoeuib.ttf", r"C:\Windows\Fonts\arialbd.ttf", r"C:\Windows\Fonts\msyhbd.ttc"]
        if bold
        else [r"C:\Windows\Fonts\segoeui.ttf", r"C:\Windows\Fonts\arial.ttf", r"C:\Windows\Fonts\msyh.ttc"]
    )
    for fp in candidates:
        if Path(fp).is_file():
            try:
                return ImageFont.truetype(fp, size)
            except Exception:
                pass
    return ImageFont.load_default()


def _regrade_photo_surface(
    src_path: Path,
    dst_path: Path,
    target_rgb: tuple[float, float, float],
    *,
    contrast: float = 0.85,
    sat_keep: float = 0.25,
    size: int = 1024,
) -> None:
    """Color-grade a real CC0 Poly Haven photo texture to exact architectural albedo & hue."""
    if src_path.is_file():
        im = Image.open(src_path).convert("RGB")
        if max(im.size) > size:
            im.thumbnail((size, size), Image.Resampling.LANCZOS)
        arr = np.asarray(im, dtype=np.float32) / 255.0
        lum = np.mean(arr, axis=2, keepdims=True)
        # Blend original chroma with neutral luminance to remove unwanted muddy tint
        desat = lum * (1.0 - sat_keep) + arr * sat_keep
        mean_l = max(float(np.mean(lum)), 0.05)
        detail = 1.0 + contrast * ((desat / mean_l) - 1.0)
        out = np.empty_like(arr)
        for c in range(3):
            out[:, :, c] = detail[:, :, c] * target_rgb[c]
    else:
        rng = np.random.default_rng(42)
        out = np.ones((512, 512, 3), dtype=np.float32) * np.array(target_rgb, dtype=np.float32)
        out += rng.normal(0.0, 0.015, out.shape).astype(np.float32)
    Image.fromarray(np.clip(out * 255.0, 0, 255).astype(np.uint8), mode="RGB").save(
        dst_path, format="PNG", optimize=True
    )


def _make_photo_carpet_tiles(
    src_fabric: Path,
    dst_path: Path,
    tint_rgb: tuple[float, float, float],
    *,
    heather_amp: float = 0.055,
    grid_n: int = 4,
    size: int = 512,
) -> None:
    """High-contrast woven commercial heathered carpet tiles (zero baby-blue plastic look!)."""
    tile_sz = size // grid_n
    if src_fabric.is_file():
        fab = Image.open(src_fabric).convert("L").resize((tile_sz, tile_sz), Image.Resampling.LANCZOS)
        lum = np.asarray(fab, dtype=np.float32) / 255.0
        mean_l = max(float(np.mean(lum)), 0.05)
        weave = 1.0 + 0.95 * ((lum / mean_l) - 1.0)
    else:
        weave = np.ones((tile_sz, tile_sz), dtype=np.float32)

    rng = np.random.default_rng(int(sum(tint_rgb) * 10000))
    # Add fine directional commercial tufted yarn striations
    yy, xx = np.mgrid[0:tile_sz, 0:tile_sz].astype(np.float32)
    tuft = 0.045 * np.sin(xx * (np.pi / 2.0)) + rng.normal(0.0, heather_amp, (tile_sz, tile_sz)).astype(np.float32)
    base_tile = np.repeat((weave + tuft)[:, :, None], 3, axis=2)

    canvas = np.zeros((size, size, 3), dtype=np.float32)
    for gy in range(grid_n):
        for gx in range(grid_n):
            rot = np.rot90(base_tile, (gx + gy) % 2)
            sheen = 1.035 if ((gx + gy) % 2 == 0) else 0.965
            jitter = float(rng.uniform(-0.018, 0.018))
            patch = np.empty_like(rot)
            for ch in range(3):
                patch[:, :, ch] = rot[:, :, ch] * tint_rgb[ch] * (sheen + jitter)
            patch[0:2, :, :] *= 0.80
            patch[:, 0:2, :] *= 0.80
            y0, x0 = gy * tile_sz, gx * tile_sz
            canvas[y0 : y0 + tile_sz, x0 : x0 + tile_sz] = patch

    Image.fromarray(np.clip(canvas * 255.0, 0, 255).astype(np.uint8), mode="RGB").save(
        dst_path, format="PNG", optimize=True
    )


def _make_venetian_terrazzo(src_path: Path, dst_path: Path, size: int = 1024) -> None:
    """Pale warm-grey/ivory Italian architectural terrazzo with fine marble aggregate & subtle tile grid."""
    _regrade_photo_surface(src_path, dst_path, (0.76, 0.75, 0.73), contrast=0.70, sat_keep=0.14, size=size)
    im = Image.open(dst_path).convert("RGB")
    w, h = im.size
    draw = ImageDraw.Draw(im)
    rng = np.random.default_rng(909)
    flecks = [(158, 160, 162), (128, 132, 136), (218, 215, 210), (176, 170, 162), (108, 112, 118)]
    for _ in range(1800):
        x = int(rng.integers(0, w))
        y = int(rng.integers(0, h))
        r = int(rng.integers(1, 4))
        draw.ellipse((x - r, y - r, x + r, y + r), fill=flecks[int(rng.integers(0, len(flecks)))])
    # Crisp architectural 2x2 large-format limestone/terrazzo grout lines
    grout = (152, 150, 146)
    for k in range(2):
        p = k * (w // 2)
        draw.line([(0, p), (w, p)], fill=grout, width=2)
        draw.line([(p, 0), (p, h)], fill=grout, width=2)
    im.save(dst_path, format="PNG", optimize=True)


def _make_carrara_marble(rng: np.random.Generator, path: Path, size: int = 512) -> None:
    """Calibrated Italian Carrara marble (albedo ~0.77 so veins stay crisp under sunlight, zero white blowout!)."""
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32) * (2.0 * np.pi / size)
    warp = 1.8 * np.sin(xx * 2.0 + 0.9 * np.cos(yy * 2.0)) + 0.9 * np.cos(yy * 3.0 - xx)
    vein1 = np.clip(1.0 - np.abs(np.sin(xx * 1.4 + yy * 1.1 + warp)), 0.0, 1.0) ** 5.0
    vein2 = np.clip(1.0 - np.abs(np.sin(xx * 2.6 - yy * 1.8 + 0.7 * warp)), 0.0, 1.0) ** 8.0
    cloud = 0.5 + 0.5 * np.sin(xx + yy * 1.8 + 0.5 * warp)
    base = np.full((size, size, 3), [198.0, 196.0, 193.0], dtype=np.float32)
    base -= cloud[:, :, None] * 14.0
    base -= vein1[:, :, None] * np.array([54.0, 52.0, 50.0], dtype=np.float32)
    base -= vein2[:, :, None] * np.array([32.0, 31.0, 30.0], dtype=np.float32)
    base += rng.normal(0.0, 1.4, (size, size, 1)).astype(np.float32)
    Image.fromarray(np.clip(base, 0, 255).astype(np.uint8), mode="RGB").save(path, format="PNG", optimize=True)


def _make_ceiling_acoustic_grid(path: Path, size: int = 512) -> None:
    """Clean architectural suspended acoustic ceiling tile grid with recessed trim seams."""
    arr = np.full((size, size, 3), [224.0, 222.0, 218.0], dtype=np.float32)
    rng = np.random.default_rng(314)
    arr += rng.normal(0.0, 1.8, (size, size, 1)).astype(np.float32)
    im = Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8), mode="RGB")
    dr = ImageDraw.Draw(im)
    step = size // 4
    for k in range(4):
        p = k * step
        dr.line([(0, p), (size, p)], fill=(182, 180, 176), width=3)
        dr.line([(p, 0), (p, size)], fill=(182, 180, 176), width=3)
    im.save(path, format="PNG", optimize=True)


def _make_city_skyline_18f(path: Path) -> None:
    """Crisp sunny golden-afternoon 18th-floor urban CBD skyline with blue-gold sky & sunlit glass towers."""
    w, h = 1024, 384
    # Vibrant sunny blue-to-warm-golden-horizon architectural sky gradient (ZERO foggy grey!)
    yy = np.linspace(0.0, 1.0, h, dtype=np.float32)[:, None]
    top_col = np.array([76.0, 136.0, 208.0], dtype=np.float32)
    mid_col = np.array([152.0, 198.0, 236.0], dtype=np.float32)
    hor_col = np.array([246.0, 224.0, 188.0], dtype=np.float32)
    sky = np.where(
        yy < 0.55,
        top_col * (1.0 - yy / 0.55) + mid_col * (yy / 0.55),
        mid_col * (1.0 - (yy - 0.55) / 0.45) + hor_col * ((yy - 0.55) / 0.45),
    )
    arr = np.broadcast_to(sky[:, None, :], (h, w, 3)).copy()
    # Soft warm afternoon sun glow disk near upper-left-center sky
    yg, xg = np.mgrid[0:h, 0:w].astype(np.float32)
    sun_d = np.hypot((xg - w * 0.28) / 260.0, (yg - h * 0.28) / 140.0)
    sun_glow = np.exp(-sun_d * sun_d * 2.2)[:, :, None]
    arr += sun_glow * np.array([58.0, 44.0, 22.0], dtype=np.float32)
    im = Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8), mode="RGB")
    dr = ImageDraw.Draw(im)
    rng = np.random.default_rng(1818)

    # Crisp sunlit wispy cumulus clouds with warm cream tops
    for _ in range(14):
        cx = int(rng.integers(0, w))
        cy = int(rng.integers(24, 138))
        rx = int(rng.integers(58, 145))
        ry = int(rng.integers(12, 26))
        dr.ellipse((cx - rx, cy - ry, cx + rx, cy + ry), fill=(244, 242, 238))

    # Distant blue-haze CBD skyline silhouettes
    x = 0
    while x < w:
        bw = int(rng.integers(32, 74))
        bh = int(rng.integers(95, 225))
        t = int(rng.integers(134, 166))
        dr.rectangle((x, h - bh, x + bw - 3, h), fill=(t - 10, t + 6, t + 26))
        x += bw

    # Mid-ground architectural glass curtain-wall skyscrapers with sunlit warm left face & cool blue right face!
    x = 10
    while x < w:
        bw = int(rng.integers(46, 94))
        bh = int(rng.integers(90, 226))
        y0 = h - bh
        split = x + int(bw * 0.34)
        # Warm golden sun-lit facade edge
        warm_c = (int(rng.integers(186, 214)), int(rng.integers(178, 200)), int(rng.integers(164, 184)))
        # Cool sky-reflecting glass curtain wall
        cool_c = (int(rng.integers(84, 114)), int(rng.integers(114, 144)), int(rng.integers(146, 176)))
        dr.rectangle((x, y0, split, h), fill=warm_c)
        dr.rectangle((split, y0, x + bw - 6, h), fill=cool_c, outline=(66, 86, 108), width=1)
        # Sparkling glass ribbon bands & sunlit highlights
        for fy in range(y0 + 8, h - 4, 10):
            dr.rectangle((x + 3, fy, split - 2, fy + 4), fill=(246, 232, 204))
            dr.rectangle((split + 3, fy, x + bw - 10, fy + 4), fill=(154, 194, 224))
        x += bw + int(rng.integers(8, 26))

    # Subtle golden horizon atmospheric perspective glow along bottom 28%
    arr2 = np.asarray(im, dtype=np.float32)
    mist = np.clip((yy - 0.64) / 0.36, 0.0, 1.0) ** 1.7 * 0.36
    arr2 = arr2 * (1.0 - mist[:, :, None]) + np.array([242.0, 226.0, 202.0]) * mist[:, :, None]
    Image.fromarray(np.clip(arr2, 0, 255).astype(np.uint8), mode="RGB").save(path, format="PNG", optimize=True)


def _make_honed_limestone_slabs(src_path: Path, dst_path: Path, size: int = 1024) -> None:
    """Unified, low-contrast monolithic warm-ivory honed limestone slabs (ZERO chessboard contrast!)."""
    _regrade_photo_surface(src_path, dst_path, (0.72, 0.70, 0.67), contrast=0.38, sat_keep=0.10, size=size)
    im = Image.open(dst_path).convert("RGB")
    arr = np.asarray(im, dtype=np.float32)
    rng = np.random.default_rng(707)
    # Subtle natural sedimentary travertine veining across unified stone tone
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32) * (2.0 * np.pi / size)
    vein = np.sin(xx * 2.0 + 0.6 * np.sin(yy * 3.0)) * 5.0 + np.cos(yy * 4.0) * 3.0
    arr += vein[:, :, None] + rng.normal(0.0, 1.5, (size, size, 1)).astype(np.float32)
    # Very subtle per-slab tone variation (+/- 2.5% only, never checkerboard!)
    im = Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8), mode="RGB")
    dr = ImageDraw.Draw(im)
    tile = size // 4
    grout = (148, 145, 140)
    for k in range(4):
        p = k * tile
        dr.line([(0, p), (size, p)], fill=grout, width=2)
        dr.line([(p, 0), (p, size)], fill=grout, width=2)
    im.save(dst_path, format="PNG", optimize=True)


def _make_cafe_subway_tile(path: Path, size: int = 512) -> None:
    """Crisp creamy-white glazed ceramic subway tile backsplash with clean mortar grout."""
    im = Image.new("RGB", (size, size), (168, 166, 162))
    dr = ImageDraw.Draw(im)
    rng = np.random.default_rng(555)
    rh, cw = 32, 96
    for r in range(size // rh):
        shift = (cw // 2) if (r % 2 == 1) else 0
        for c in range(-1, size // cw + 2):
            x0, y0 = c * cw + shift, r * rh
            v = int(rng.integers(236, 248))
            dr.rectangle((x0 + 2, y0 + 2, x0 + cw - 3, y0 + rh - 3), fill=(v, v - 1, v - 3))
            # Subtle upper glaze highlight rim
            dr.line([(x0 + 3, y0 + 3), (x0 + cw - 4, y0 + 3)], fill=(252, 251, 248), width=1)
    im.save(path, format="PNG", optimize=True)


def _make_dcim_wall_monitor(path: Path) -> None:
    """High-contrast Tier-4 Data Center Infrastructure Management (DCIM) wall display."""
    w, h = 640, 320
    im = Image.new("RGB", (w, h), (14, 21, 32))
    dr = ImageDraw.Draw(im)
    f_h = _load_font(22, bold=True)
    f_big = _load_font(34, bold=True)
    f_m = _load_font(15, bold=True)
    f_s = _load_font(13, bold=False)

    dr.rectangle((0, 0, w, 40), fill=(22, 34, 52))
    dr.rectangle((0, 38, w, 41), fill=(46, 206, 248))
    dr.text((18, 8), "DCIM · TIER-4 SERVER ROOM TELEMETRY", font=f_h, fill=(242, 248, 255))
    dr.rounded_rectangle((w - 118, 8, w - 14, 32), radius=5, fill=(38, 214, 142))
    dr.text((w - 104, 12), "NOMINAL", font=f_m, fill=(12, 22, 28))

    # 3 KPI header cards: PUE, Cold Aisle Temp, Total Load
    kpis = [
        ("PUE INDEX", "1.18", (46, 232, 156)),
        ("COLD AISLE", "21.5°C", (58, 204, 248)),
        ("TOTAL LOAD", "48.2 kW", (246, 192, 62)),
    ]
    for i, (lbl, val, col) in enumerate(kpis):
        x0 = 18 + i * 204
        dr.rounded_rectangle((x0, 54, x0 + 190, 128), radius=8, fill=(20, 31, 46), outline=(52, 78, 108), width=2)
        dr.text((x0 + 14, 62), lbl, font=f_s, fill=(154, 184, 212))
        dr.text((x0 + 14, 82), val, font=f_big, fill=col)

    # Bottom-left: 8-Rack Live Power Bar Chart (R1..R8)
    dr.rounded_rectangle((18, 144, 384, 304), radius=8, fill=(18, 28, 42), outline=(48, 72, 98), width=2)
    dr.text((32, 154), "RACK POWER DRAW (W1-W4 / E1-E4)", font=f_m, fill=(186, 214, 242))
    heights = [72, 88, 80, 64, 92, 76, 84, 70]
    labels = ["W1", "W2", "W3", "W4", "E1", "E2", "E3", "E4"]
    for i, (bh, lb) in enumerate(zip(heights, labels)):
        bx = 36 + i * 42
        col = (46, 218, 162) if bh < 85 else (246, 182, 54)
        dr.rectangle((bx, 276 - bh, bx + 26, 276), fill=col)
        dr.text((bx + 3, 281), lb, font=f_s, fill=(184, 206, 228))

    # Bottom-right: UPS & Cooling Redundancy Status
    dr.rounded_rectangle((400, 144, w - 18, 304), radius=8, fill=(18, 28, 42), outline=(48, 72, 98), width=2)
    dr.text((414, 154), "COOLING & UPS 2N", font=f_m, fill=(186, 214, 242))
    items = [
        ("CRAC-01 FLOW", "98% OK", (46, 232, 156)),
        ("UPS BUS A/B", "100% CHG", (58, 204, 248)),
        ("HUMIDITY", "44% RH", (46, 232, 156)),
        ("FIRE SUPPR", "ARMED", (246, 192, 62)),
    ]
    for i, (k, v, col) in enumerate(items):
        y = 184 + i * 28
        dr.text((414, y), k, font=f_s, fill=(198, 218, 236))
        dr.text((536, y), v, font=f_s, fill=col)
    im.save(path, format="PNG", optimize=True)


def _make_crac_louver_grille(path: Path) -> None:
    """Brushed stainless CRAC data-center cooling intake louver grille (replaces blank black box)."""
    w, h = 512, 256
    im = Image.new("RGB", (w, h), (138, 146, 156))
    dr = ImageDraw.Draw(im)
    dr.rectangle((6, 6, w - 7, h - 7), outline=(72, 80, 90), width=6)
    for col in range(3):
        x0 = 20 + col * 162
        x1 = x0 + 148
        dr.rectangle((x0, 20, x1, h - 20), fill=(52, 58, 66), outline=(176, 184, 194), width=2)
        for ly in range(28, h - 26, 12):
            dr.rectangle((x0 + 6, ly, x1 - 6, ly + 4), fill=(154, 162, 172))
            dr.rectangle((x0 + 6, ly + 4, x1 - 6, ly + 8), fill=(32, 36, 42))
    im.save(path, format="PNG", optimize=True)


def _make_exit_sign(path: Path) -> None:
    """Illuminated emerald commercial building EXIT overhead hanging sign."""
    w, h = 256, 96
    im = Image.new("RGB", (w, h), (18, 134, 82))
    dr = ImageDraw.Draw(im)
    dr.rectangle((4, 4, w - 5, h - 5), outline=(228, 252, 238), width=4)
    f_big = _load_font(44, bold=True)
    dr.text((22, 18), "EXIT", font=f_big, fill=(244, 255, 248))
    # Clean running-person / directional arrow pictogram
    dr.polygon([(164, 48), (206, 48), (206, 30), (236, 48), (206, 66), (206, 48)], fill=(244, 255, 248))
    im.save(path, format="PNG", optimize=True)
    im.transpose(Image.Transpose.FLIP_LEFT_RIGHT).save(
        path.with_name("exit_sign_flip.png"), format="PNG", optimize=True
    )


def _make_room_tablet(path: Path, room_name: str, status: str, accent: tuple[int, int, int], flip_h: bool = False) -> None:
    """Glass wall-mounted conference room booking tablet with glowing status sidebar."""
    w, h = 256, 160
    im = Image.new("RGB", (w, h), (18, 24, 34))
    dr = ImageDraw.Draw(im)
    dr.rectangle((0, 0, 22, h), fill=accent)
    dr.rectangle((2, 2, w - 3, h - 3), outline=accent, width=3)
    f_h = _load_font(22, bold=True)
    f_m = _load_font(16, bold=True)
    f_s = _load_font(14, bold=False)
    dr.text((34, 18), room_name, font=f_h, fill=(244, 248, 252))
    dr.rounded_rectangle((34, 56, 178, 88), radius=6, fill=accent)
    dr.text((46, 63), status, font=f_m, fill=(14, 20, 28))
    dr.text((34, 106), "14:00 - 15:30  NAV SYNC", font=f_s, fill=(176, 198, 218))
    dr.text((34, 128), "BOOK NOW  ·  ROOM 18F", font=f_s, fill=(124, 152, 178))
    if flip_h:
        im = im.transpose(Image.Transpose.FLIP_LEFT_RIGHT)
    im.save(path, format="PNG", optimize=True)


def _make_world_clocks(path: Path) -> None:
    """NOC illuminated 4-city global operations clock strip."""
    w, h = 640, 96
    im = Image.new("RGB", (w, h), (16, 21, 30))
    dr = ImageDraw.Draw(im)
    dr.rectangle((2, 2, w - 3, h - 3), outline=(58, 76, 98), width=2)
    f_c = _load_font(15, bold=True)
    f_t = _load_font(32, bold=True)
    cities = [("SHANGHAI", "14:28", (54, 224, 164)), ("SAN FRANCISCO", "22:28", (58, 198, 248)),
              ("TOKYO", "15:28", (246, 196, 72)), ("UTC", "06:28", (226, 236, 246))]
    for i, (city, tm, col) in enumerate(cities):
        x0 = 16 + i * 156
        dr.text((x0, 12), city, font=f_c, fill=(154, 176, 198))
        dr.text((x0, 38), tm, font=f_t, fill=col)
        if i > 0:
            dr.line([(x0 - 10, 14), (x0 - 10, h - 14)], fill=(44, 58, 76), width=2)
    im.save(path, format="PNG", optimize=True)


def _make_mail_cubbies(path: Path) -> None:
    """Wall-mounted 4x6 walnut employee mail pigeonholes stocked with envelopes & folders."""
    w, h = 512, 320
    im = Image.new("RGB", (w, h), (92, 66, 46))
    dr = ImageDraw.Draw(im)
    rng = np.random.default_rng(88)
    cw, ch = w // 6, h // 4
    env_cols = [(238, 234, 224), (218, 186, 134), (62, 108, 148), (192, 82, 64), (232, 228, 218)]
    for r in range(4):
        for c in range(6):
            x0, y0 = c * cw + 6, r * ch + 6
            x1, y1 = (c + 1) * cw - 6, (r + 1) * ch - 6
            dr.rectangle((x0, y0, x1, y1), fill=(36, 28, 22), outline=(128, 96, 68), width=2)
            # Nameplate strip below slot
            dr.rectangle((x0 + 10, y1 - 10, x1 - 10, y1 - 2), fill=(198, 186, 158))
            if rng.random() < 0.78:
                ec = env_cols[int(rng.integers(0, len(env_cols)))]
                sh = int(rng.integers(14, 34))
                dr.rectangle((x0 + 6, y1 - 12 - sh, x1 - 8, y1 - 12), fill=ec)
    im.save(path, format="PNG", optimize=True)


def _make_wayfinding_pillar(path: Path) -> None:
    """Architectural brushed-slate & champagne-bronze corridor intersection wayfinding sign."""
    w, h = 256, 384
    im = Image.new("RGB", (w, h), (26, 31, 38))
    dr = ImageDraw.Draw(im)
    dr.rectangle((4, 4, w - 5, h - 5), outline=(176, 154, 114), width=3)
    f_h = _load_font(22, bold=True)
    f_i = _load_font(16, bold=True)
    dr.rectangle((0, 0, w, 58), fill=(36, 44, 54))
    dr.text((22, 16), "FLOOR 18F  GUIDE", font=f_h, fill=(238, 214, 158))
    rows = [
        ("<-  18A  RECEPTION", (52, 220, 156)),
        ("<-  18D  ESPRESSO CAFE", (242, 164, 96)),
        ("->  18B  HORIZON ROOM", (64, 198, 246)),
        ("->  18C  SHOWROOM", (246, 196, 72)),
        ("^   18E  R&D BULLPEN", (64, 198, 246)),
        ("^   18G  SERVER / NOC", (52, 220, 156)),
        ("->  18F  HW STUDIO", (188, 152, 246)),
    ]
    for i, (txt, col) in enumerate(rows):
        y = 74 + i * 42
        dr.rectangle((16, y + 6, 24, y + 26), fill=col)
        dr.text((36, y + 6), txt, font=f_i, fill=(236, 242, 248))
        dr.line([(16, y + 36), (w - 16, y + 36)], fill=(48, 56, 68), width=1)
    im.save(path, format="PNG", optimize=True)


def _make_cafe_menu_board(path: Path) -> None:
    """Crisp high-contrast specialty espresso menu chalkboard (+X facing)."""
    w, h = 512, 256
    im = Image.new("RGB", (w, h), (24, 27, 32))
    dr = ImageDraw.Draw(im)
    dr.rectangle((6, 6, w - 7, h - 7), outline=(196, 166, 114), width=4)
    f_t = _load_font(28, bold=True)
    f_i = _load_font(19, bold=True)
    dr.text((26, 16), "ROASTERY & ESPRESSO BAR", font=f_t, fill=(248, 218, 152))
    dr.line([(26, 54), (w - 26, 54)], fill=(166, 142, 98), width=3)
    left_items = [("ESPRESSO", "$4"), ("FLAT WHITE", "$5"), ("OAT LATTE", "$5"), ("POUR OVER", "$6")]
    right_items = [("MATCHA", "$5"), ("COLD BREW", "$5"), ("CROISSANT", "$4"), ("ALMOND TART", "$5")]
    for i, (nm, pr) in enumerate(left_items):
        y = 70 + i * 42
        dr.text((28, y), nm, font=f_i, fill=(246, 244, 238))
        dr.text((208, y), pr, font=f_i, fill=(236, 202, 134))
    for i, (nm, pr) in enumerate(right_items):
        y = 70 + i * 42
        dr.text((274, y), nm, font=f_i, fill=(246, 244, 238))
        dr.text((454, y), pr, font=f_i, fill=(236, 202, 134))
    im.save(path, format="PNG", optimize=True)


def _make_agile_whiteboard(path: Path) -> None:
    """Living engineering Scrum sprint whiteboard with architecture diagram & sticky notes."""
    w, h = 512, 320
    im = Image.new("RGB", (w, h), (238, 241, 244))
    dr = ImageDraw.Draw(im)
    f_h = _load_font(20, bold=True)
    f_s = _load_font(14, bold=True)
    dr.rectangle((0, 0, w, 40), fill=(36, 54, 76))
    dr.text((18, 9), "SPRINT 18 · AUTONOMOUS NAVIGATION", font=f_h, fill=(242, 248, 255))
    # 3 Kanban columns with pastel sticky notes
    cols = [("BACKLOG", 18), ("IN PROGRESS", 142), ("VERIFIED", 266)]
    note_cols = [(248, 224, 118), (156, 224, 246), (166, 234, 184), (246, 186, 166)]
    for ci, (lbl, x0) in enumerate(cols):
        dr.text((x0, 50), lbl, font=f_s, fill=(56, 72, 92))
        dr.line([(x0 + 114, 48), (x0 + 114, h - 16)], fill=(196, 204, 214), width=2)
        for ni in range(3):
            ny = 76 + ni * 74
            nc = note_cols[(ci + ni) % len(note_cols)]
            dr.rectangle((x0 + 4, ny, x0 + 102, ny + 56), fill=nc, outline=(146, 152, 160), width=1)
            dr.line([(x0 + 14, ny + 18), (x0 + 88, ny + 18)], fill=(66, 72, 82), width=3)
            dr.line([(x0 + 14, ny + 34), (x0 + 72, ny + 34)], fill=(96, 102, 112), width=2)
    # Right side hand-drawn robotics path diagram
    dr.text((394, 50), "TopoNav3D PATH", font=f_s, fill=(42, 88, 128))
    dr.ellipse((402, 84, 492, 166), outline=(42, 128, 186), width=3)
    dr.line([(406, 274), (434, 224), (464, 198), (492, 148)], fill=(214, 78, 56), width=4)
    dr.line([(402, 274), (496, 274)], fill=(62, 74, 88), width=2)
    im.save(path, format="PNG", optimize=True)
    im.transpose(Image.Transpose.FLIP_LEFT_RIGHT).save(
        path.with_name("agile_whiteboard_flip.png"), format="PNG", optimize=True
    )


def _make_elev_display(path: Path) -> None:
    """Sleek amber/white 18F LED elevator header indicator."""
    w, h = 256, 96
    im = Image.new("RGB", (w, h), (18, 20, 24))
    dr = ImageDraw.Draw(im)
    dr.rectangle((3, 3, w - 4, h - 4), outline=(112, 118, 128), width=3)
    f_big = _load_font(48, bold=True)
    dr.text((48, 18), "18F", font=f_big, fill=(252, 198, 86))
    dr.polygon([(192, 26), (170, 66), (214, 66)], fill=(76, 232, 152))
    im.save(path, format="PNG", optimize=True)


def _make_studio_pegboard(path: Path) -> None:
    """Hardware prototyping wall tool pegboard with organized wrenches, calipers & cables."""
    w, h = 512, 256
    im = Image.new("RGB", (w, h), (54, 60, 68))
    dr = ImageDraw.Draw(im)
    for py in range(16, h - 12, 16):
        for px in range(16, w - 12, 16):
            dr.ellipse((px - 2, py - 2, px + 2, py + 2), fill=(26, 30, 36))
    # Stylized hanging wrenches, pliers, calipers & coiled cable silhouette
    for i in range(6):
        x = 40 + i * 32
        dr.rectangle((x, 42, x + 10, 140 + i * 10), fill=(192, 200, 210))
        dr.ellipse((x - 5, 32, x + 15, 52), fill=(192, 200, 210))
    for i in range(4):
        x = 262 + i * 42
        dr.rectangle((x, 46, x + 14, 156), fill=(214, 72, 48))
        dr.rectangle((x + 3, 156, x + 11, 212), fill=(196, 202, 210))
    dr.ellipse((430, 56, 488, 134), outline=(238, 184, 46), width=8)
    dr.ellipse((430, 146, 488, 224), outline=(56, 188, 226), width=8)
    im.save(path, format="PNG", optimize=True)


def _make_room_sign(path: Path, code: str, title: str, flip_h: bool = False) -> None:
    """Brushed dark-bronze architectural room signage plaque."""
    w, h = 320, 128
    im = Image.new("RGB", (w, h), (30, 34, 40))
    dr = ImageDraw.Draw(im)
    dr.rectangle((4, 4, w - 5, h - 5), outline=(176, 152, 108), width=3)
    dr.rectangle((14, 18, 22, h - 18), fill=(186, 158, 106))
    f_c = _load_font(28, bold=True)
    f_t = _load_font(22, bold=True)
    dr.text((38, 20), code, font=f_c, fill=(224, 198, 146))
    dr.text((38, 66), title, font=f_t, fill=(240, 244, 248))
    if flip_h:
        im = im.transpose(Image.Transpose.FLIP_LEFT_RIGHT)
    im.save(path, format="PNG", optimize=True)


def _make_server_floor_tile(rng: np.random.Generator, path: Path, size: int = 512) -> None:
    arr = np.full((size, size, 3), [142.0, 148.0, 156.0], dtype=np.float32)
    arr += rng.normal(0.0, 2.0, (size, size, 1)).astype(np.float32)
    tile = size // 4
    img = Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8), mode="RGB")
    draw = ImageDraw.Draw(img)
    for gy in range(4):
        for gx in range(4):
            x0, y0 = gx * tile, gy * tile
            x1, y1 = x0 + tile - 1, y0 + tile - 1
            draw.rectangle((x0, y0, x1, y1), outline=(78, 86, 96), width=2)
            draw.rectangle((x0 + 2, y0 + 2, x1 - 2, y1 - 2), outline=(168, 176, 186), width=1)
            for sx in (x0 + 7, x1 - 7):
                for sy in (y0 + 7, y1 - 7):
                    draw.ellipse((sx - 2, sy - 2, sx + 2, sy + 2), fill=(72, 80, 90))
            if (gx + gy) % 2 == 0:
                for py in range(y0 + 18, y1 - 14, 11):
                    for px in range(x0 + 18, x1 - 14, 11):
                        draw.rectangle((px, py, px + 4, py + 4), fill=(48, 56, 66))
    img.save(path, format="PNG", optimize=True)


def _make_rack_front_42u(rng: np.random.Generator, path: Path) -> None:
    w, h = 256, 512
    img = Image.new("RGB", (w, h), (32, 37, 46))
    draw = ImageDraw.Draw(img)
    draw.rectangle((4, 4, w - 5, h - 5), outline=(112, 124, 140), width=4)
    draw.rectangle((14, 14, w - 15, h - 15), fill=(18, 22, 28), outline=(78, 90, 108), width=2)
    n_blades = 18
    top, bot = 22, h - 22
    step = (bot - top) // n_blades
    for i in range(n_blades):
        y0 = top + i * step
        y1 = y0 + step - 4
        draw.rectangle((20, y0, w - 21, y1), fill=(42, 48, 60), outline=(88, 100, 118), width=1)
        for vx in range(32, w - 86, 10):
            draw.rectangle((vx, y0 + 5, vx + 5, y1 - 5), fill=(14, 18, 24))
        draw.rectangle((22, y0 + 3, 28, y1 - 3), fill=(168, 178, 194))
        draw.rectangle((w - 29, y0 + 3, w - 23, y1 - 3), fill=(168, 178, 194))
        cy = (y0 + y1) // 2
        draw.rectangle((w - 74, cy - 3, w - 60, cy + 3), fill=(46, 252, 158))
        draw.rectangle((w - 54, cy - 3, w - 42, cy + 3), fill=(48, 222, 255))
        if i % 3 == 1 or rng.random() < 0.30:
            draw.rectangle((w - 38, cy - 3, w - 30, cy + 3), fill=(255, 190, 44))
    img.save(path, format="PNG", optimize=True)


def _make_safety_ramp(rng: np.random.Generator, path: Path, size: int = 256) -> None:
    arr = np.full((size, size, 3), [118.0, 124.0, 132.0], dtype=np.float32)
    arr += rng.normal(0.0, 2.6, (size, size, 1)).astype(np.float32)
    img = Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8), mode="RGB")
    draw = ImageDraw.Draw(img)
    for y in range(6, size, 12):
        draw.line([(24, y), (size - 24, y)], fill=(86, 92, 100), width=2)
    for side_x0, side_x1 in ((0, 20), (size - 20, size)):
        draw.rectangle((side_x0, 0, side_x1, size), fill=(214, 162, 34))
        for y in range(-size, size * 2, 24):
            draw.polygon([(side_x0, y), (side_x1, y + 12), (side_x1, y + 22), (side_x0, y + 10)], fill=(36, 40, 46))
    img.save(path, format="PNG", optimize=True)


def _make_logo_feature_wall(path: Path) -> None:
    w, h = 640, 320
    img = Image.new("RGB", (w, h), (42, 27, 19))
    draw = ImageDraw.Draw(img)
    for x in range(0, w, 16):
        draw.rectangle((x, 0, x + 10, h), fill=(76, 50, 34))
        draw.rectangle((x + 10, 0, x + 16, h), fill=(24, 15, 10))
    draw.rounded_rectangle((54, 48, w - 54, h - 48), radius=12, fill=(18, 23, 30), outline=(102, 212, 238), width=4)
    draw.rectangle((96, 206, w - 96, 212), fill=(62, 222, 248))
    f_big = _load_font(84, bold=True)
    f_sub = _load_font(22, bold=True)
    tb = draw.textbbox((0, 0), "LINGTU", font=f_big)
    tw = tb[2] - tb[0]
    draw.text(((w - tw) // 2, 88), "LINGTU", font=f_big, fill=(250, 252, 255))
    sub = "AUTONOMOUS ROBOTICS  ·  HQ 18F"
    sb = draw.textbbox((0, 0), sub, font=f_sub)
    sw = sb[2] - sb[0]
    draw.text(((w - sw) // 2, 226), sub, font=f_sub, fill=(198, 234, 248))
    img.transpose(Image.Transpose.FLIP_LEFT_RIGHT).save(path, format="PNG", optimize=True)


def _make_boardroom_deck(path: Path) -> None:
    w, h = 640, 320
    img = Image.new("RGB", (w, h), (16, 22, 34))
    draw = ImageDraw.Draw(img)
    f_h = _load_font(26, bold=True)
    f_m = _load_font(16, bold=True)
    f_s = _load_font(14, bold=False)

    draw.rectangle((0, 0, w, 46), fill=(24, 34, 52))
    draw.rectangle((0, 44, w, 47), fill=(48, 198, 242))
    draw.text((22, 9), "Q4 AUTONOMOUS NAVIGATION ARCHITECTURE", font=f_h, fill=(242, 248, 255))
    stages = [
        ("01  TopoNav3D GRAPH", "Multi-level surface support", (46, 196, 242)),
        ("02  MPPI-3D + SCAN", "50 Hz collision-free rollouts", (42, 224, 152)),
        ("03  WAYPOINT FLEET", "Continuous pass-through tours", (246, 186, 56)),
    ]
    for i, (st, sub, col) in enumerate(stages):
        y0 = 66 + i * 78
        draw.rounded_rectangle((22, y0, 316, y0 + 64), radius=8, fill=(24, 34, 48), outline=col, width=2)
        draw.rectangle((22, y0 + 10, 29, y0 + 54), fill=col)
        draw.text((40, y0 + 10), st, font=f_m, fill=(242, 248, 255))
        draw.text((40, y0 + 36), sub, font=f_s, fill=(166, 188, 212))
    draw.rounded_rectangle((336, 66, w - 22, h - 22), radius=8, fill=(20, 30, 44), outline=(56, 78, 108), width=2)
    draw.text((352, 78), "3000m² FLOOR BENCHMARK", font=f_m, fill=(182, 216, 242))
    curve = [(356, 242), (396, 206), (438, 178), (482, 146), (532, 126), (594, 114)]
    draw.line(curve, fill=(44, 232, 156), width=5)
    for px, py in curve:
        draw.ellipse((px - 5, py - 5, px + 5, py + 5), fill=(245, 250, 255), outline=(44, 232, 156), width=2)
    draw.text((356, 260), "9/9 WAYPOINTS   |   0 CONTACTS   |   1.05 m/s", font=f_s, fill=(138, 244, 198))
    img.transpose(Image.Transpose.FLIP_LEFT_RIGHT).save(path, format="PNG", optimize=True)


def _make_showroom_wall(path: Path) -> None:
    w, h = 640, 320
    img = Image.new("RGB", (w, h), (15, 20, 28))
    draw = ImageDraw.Draw(img)
    f_big = _load_font(38, bold=True)
    f_m = _load_font(18, bold=True)
    f_s = _load_font(15, bold=False)

    draw.rectangle((0, 0, w, 6), fill=(46, 206, 246))
    draw.text((28, 24), "THUNDER V4", font=f_big, fill=(246, 250, 255))
    draw.text((28, 72), "ALL-TERRAIN AUTONOMOUS QUADRUPED", font=f_m, fill=(76, 214, 246))
    specs = [("PAYLOAD", "12 kg"), ("CRUISE", "1.5 m/s"), ("LIDAR", "MID-360 3D"), ("RAMP / STAIR", "35° CLIMB")]
    for i, (k, v) in enumerate(specs):
        x0 = 28 + (i % 2) * 180
        y0 = 116 + (i // 2) * 90
        draw.rounded_rectangle((x0, y0, x0 + 164, y0 + 74), radius=8, fill=(24, 34, 48), outline=(58, 92, 124), width=2)
        draw.text((x0 + 14, y0 + 12), k, font=f_s, fill=(142, 174, 204))
        draw.text((x0 + 14, y0 + 38), v, font=f_m, fill=(242, 248, 255))
    cx, cy = 510, 175
    for r in (92, 66, 40):
        draw.ellipse((cx - r, cy - r, cx + r, cy + r), outline=(42, 146, 186), width=2)
    draw.polygon([(cx, cy), (cx + 70, cy - 52), (cx + 88, cy - 12)], fill=(34, 178, 216))
    draw.ellipse((cx - 10, cy - 10, cx + 10, cy + 10), fill=(46, 236, 154))
    img.save(path, format="PNG", optimize=True)


def _make_lobby_directory(path: Path) -> None:
    w, h = 320, 512
    img = Image.new("RGB", (w, h), (16, 22, 32))
    draw = ImageDraw.Draw(img)
    f_h = _load_font(26, bold=True)
    f_m = _load_font(16, bold=True)
    f_s = _load_font(14, bold=False)

    draw.rectangle((0, 0, w, 74), fill=(24, 36, 52))
    draw.text((22, 14), "FLOOR 18", font=f_h, fill=(244, 248, 252))
    draw.text((22, 46), "LINGTU HEADQUARTERS", font=f_s, fill=(84, 214, 246))
    zones = [
        ("18A", "GRAND RECEPTION", (46, 224, 152)),
        ("18B", "HORIZON BOARDROOM", (58, 194, 246)),
        ("18C", "ROBOTICS SHOWROOM", (246, 182, 54)),
        ("18D", "ESPRESSO CAFE", (236, 128, 86)),
        ("18E", "R&D OPEN BULLPEN", (58, 194, 246)),
        ("18F", "HARDWARE STUDIO", (184, 148, 246)),
        ("18G", "SERVER ROOM & NOC", (46, 224, 152)),
        ("18H", "EXECUTIVE LIBRARY", (236, 196, 118)),
    ]
    for i, (code, name, col) in enumerate(zones):
        y0 = 92 + i * 48
        draw.rounded_rectangle((18, y0, w - 18, y0 + 38), radius=6, fill=(24, 33, 46), outline=(44, 62, 84), width=1)
        draw.rounded_rectangle((24, y0 + 7, 72, y0 + 31), radius=4, fill=col)
        draw.text((31, y0 + 10), code, font=f_s, fill=(16, 22, 30))
        draw.text((84, y0 + 10), name, font=f_m, fill=(234, 242, 250))
    img.transpose(Image.Transpose.FLIP_LEFT_RIGHT).save(path, format="PNG", optimize=True)


def _make_noc_screens(tex_dir: Path) -> None:
    w, h = 512, 256
    f_h = _load_font(18, bold=True)
    f_s = _load_font(13, bold=False)

    def base_panel(title: str, badge: str, badge_col: tuple[int, int, int]) -> tuple[Image.Image, ImageDraw.ImageDraw]:
        im = Image.new("RGB", (w, h), (13, 19, 28))
        dr = ImageDraw.Draw(im)
        dr.rectangle((0, 0, w, 34), fill=(20, 30, 44))
        dr.ellipse((12, 11, 24, 23), fill=badge_col)
        dr.text((32, 7), title, font=f_h, fill=(236, 244, 252))
        dr.rounded_rectangle((w - 110, 7, w - 12, 27), radius=4, fill=badge_col)
        dr.text((w - 98, 9), badge, font=f_s, fill=(14, 20, 28))
        return im, dr

    im, dr = base_panel("01 · FLOOR 18 FLEET MAP", "LIVE TRACK", (46, 226, 152))
    for gx in range(28, w - 20, 42):
        dr.line([(gx, 46), (gx, h - 16)], fill=(24, 38, 54), width=1)
    for gy in range(56, h - 16, 36):
        dr.line([(20, gy), (w - 20, gy)], fill=(24, 38, 54), width=1)
    route = [(52, 212), (144, 206), (144, 134), (264, 134), (264, 66), (434, 134), (434, 212), (230, 212), (52, 212)]
    dr.line(route, fill=(46, 204, 248), width=4)
    for px, py in route[:-1]:
        dr.ellipse((px - 6, py - 6, px + 6, py + 6), fill=(46, 232, 152), outline=(14, 20, 30), width=2)
    im.save(tex_dir / "noc_map.png", format="PNG", optimize=True)

    im, dr = base_panel("02 · 3D LIDAR OCTOMAP", "MID-360", (54, 198, 248))
    rng = np.random.default_rng(102)
    for _ in range(950):
        px = int(rng.integers(24, w - 24))
        py = int(rng.integers(48, h - 20))
        z = (h - py) / h
        col = (int(40 + 180 * z), int(210 - 60 * z), int(248 - 110 * z))
        dr.rectangle((px, py, px + 2, py + 2), fill=col)
    dr.line([(256, 220), (140, 88), (380, 88), (256, 220)], fill=(248, 204, 58), width=2)
    im.save(tex_dir / "noc_cloud3d.png", format="PNG", optimize=True)

    im, dr = base_panel("03 · ROBOT CAMERAS (4CH)", "30 FPS", (246, 178, 54))
    cams = [("CAM-01 FRONT RGB", (46, 78, 104)), ("CAM-02 DEPTH", (34, 112, 138)),
            ("CAM-03 LOBBY PTZ", (74, 68, 86)), ("CAM-04 SERVER AISLE", (32, 92, 118))]
    for i, (lbl, bg) in enumerate(cams):
        x0 = 14 + (i % 2) * 246
        y0 = 44 + (i // 2) * 100
        dr.rounded_rectangle((x0, y0, x0 + 236, y0 + 92), radius=6, fill=bg, outline=(86, 114, 144), width=2)
        dr.line([(x0 + 12, y0 + 70), (x0 + 90, y0 + 36), (x0 + 170, y0 + 54), (x0 + 224, y0 + 28)], fill=(196, 232, 248), width=2)
        dr.text((x0 + 10, y0 + 8), lbl, font=f_s, fill=(240, 248, 255))
    im.save(tex_dir / "noc_cameras.png", format="PNG", optimize=True)

    im, dr = base_panel("04 · MOTION TELEMETRY", "1.05 m/s", (46, 226, 152))
    xs = np.linspace(26, w - 26, 24)
    p1 = [(int(x), int(146 - 48 * np.sin(i * 0.45) - 18)) for i, x in enumerate(xs)]
    p2 = [(int(x), int(186 - 30 * np.cos(i * 0.35))) for i, x in enumerate(xs)]
    dr.line(p1, fill=(46, 228, 154), width=4)
    dr.line(p2, fill=(58, 194, 248), width=3)
    dr.text((26, 222), "VX CMD: 1.04 m/s   |   ROLL: 1.2°   |   CONTACTS: 0", font=f_s, fill=(176, 224, 212))
    im.save(tex_dir / "noc_fleet_kpi.png", format="PNG", optimize=True)

    im, dr = base_panel("05 · STACK HEALTH LOGS", "ALL OK", (46, 226, 152))
    rows = [
        ("OK", "navd · MPPI-3D + SCAN 50Hz nominal", (46, 226, 152)),
        ("OK", "slamd · Localization tracking 0.02m RMSE", (46, 226, 152)),
        ("OK", "gateway · Waypoint mission 9/9 active", (58, 194, 248)),
        ("OK", "driver · ThunderV4 torque 500Hz locked", (46, 226, 152)),
        ("INFO", "server_room · +12cm ADA ramp cleared", (246, 186, 56)),
    ]
    for i, (tag, txt, col) in enumerate(rows):
        y0 = 48 + i * 39
        dr.rounded_rectangle((16, y0, 68, y0 + 28), radius=4, fill=col)
        dr.text((24, y0 + 6), tag, font=f_s, fill=(14, 20, 28))
        dr.text((80, y0 + 6), txt, font=f_s, fill=(226, 238, 248))
    im.save(tex_dir / "noc_alerts.png", format="PNG", optimize=True)

    im, dr = base_panel("06 · RACK THERMAL & POWER", "21.4°C", (246, 146, 58))
    heat_cols = [(44, 196, 168), (58, 214, 142), (242, 196, 56), (242, 128, 56)]
    for c in range(8):
        for r in range(4):
            x0 = 24 + c * 58
            y0 = 50 + r * 46
            col = heat_cols[(c + r * 2) % len(heat_cols)]
            dr.rounded_rectangle((x0, y0, x0 + 48, y0 + 36), radius=5, fill=col)
            dr.text((x0 + 8, y0 + 10), f"R{c+1}-{r+1}", font=f_s, fill=(16, 22, 28))
    im.save(tex_dir / "noc_power_heat.png", format="PNG", optimize=True)


def _make_ide_screens(tex_dir: Path) -> None:
    w, h = 320, 180
    im = Image.new("RGB", (w, h), (20, 24, 32))
    dr = ImageDraw.Draw(im)
    dr.rectangle((0, 0, w, 18), fill=(30, 36, 48))
    dr.rectangle((0, 18, 52, h), fill=(24, 30, 40))
    colors = [(110, 194, 246), (132, 232, 168), (244, 198, 108), (196, 154, 244), (170, 184, 202)]
    for row in range(15):
        y = 26 + row * 10
        indent = 62 + ((row * 17) % 3) * 12
        length = 54 + ((row * 37) % 100)
        dr.rectangle((indent, y, min(224, indent + length), y + 4), fill=colors[row % len(colors)])
    dr.rounded_rectangle((232, 26, 310, 168), radius=4, fill=(14, 24, 36), outline=(48, 82, 112), width=1)
    dr.line([(242, 148), (264, 108), (284, 78), (300, 46)], fill=(48, 218, 248), width=3)
    im.save(tex_dir / "ide_code.png", format="PNG", optimize=True)

    im2 = Image.new("RGB", (w, h), (18, 24, 34))
    dr2 = ImageDraw.Draw(im2)
    dr2.rectangle((0, 0, w, 18), fill=(28, 38, 52))
    for gx in range(20, w - 16, 28):
        dr2.line([(gx, 24), (gx, h - 12)], fill=(28, 42, 58), width=1)
    for gy in range(30, h - 12, 24):
        dr2.line([(16, gy), (w - 16, gy)], fill=(28, 42, 58), width=1)
    dr2.ellipse((78, 42, 232, 152), outline=(58, 204, 248), width=3)
    dr2.polygon([(118, 128), (160, 58), (218, 118)], outline=(46, 232, 156), width=3)
    dr2.line([(42, 146), (118, 128), (194, 86), (278, 52)], fill=(248, 186, 56), width=3)
    im2.save(tex_dir / "ide_cad.png", format="PNG", optimize=True)


def _make_modern_artworks(tex_dir: Path) -> None:
    w, h = 256, 360
    im1 = Image.new("RGB", (w, h), (236, 230, 218))
    d1 = ImageDraw.Draw(im1)
    d1.pieslice((24, 34, 232, 242), 180, 360, fill=(188, 92, 64))
    d1.rectangle((24, 138, 232, 324), fill=(188, 92, 64))
    d1.ellipse((74, 142, 214, 282), fill=(32, 52, 78))
    d1.rectangle((48, 232, 156, 294), fill=(224, 178, 92))
    im1.save(tex_dir / "art_01.png", format="PNG", optimize=True)

    im2 = Image.new("RGB", (w, h), (242, 240, 234))
    d2 = ImageDraw.Draw(im2)
    d2.rectangle((30, 36, 158, 224), fill=(42, 48, 58))
    d2.rectangle((106, 132, 226, 320), fill=(168, 142, 102))
    d2.ellipse((62, 108, 194, 240), outline=(218, 182, 98), width=8)
    d2.line([(28, 286), (228, 286)], fill=(36, 40, 48), width=5)
    im2.save(tex_dir / "art_02.png", format="PNG", optimize=True)

    im3 = Image.new("RGB", (w, h), (226, 232, 228))
    d3 = ImageDraw.Draw(im3)
    d3.polygon([(0, 220), (110, 142), (256, 190), (256, 360), (0, 360)], fill=(44, 82, 96))
    d3.polygon([(0, 274), (146, 206), (256, 246), (256, 360), (0, 360)], fill=(78, 118, 102))
    d3.ellipse((152, 48, 222, 118), fill=(214, 166, 94))
    im3.save(tex_dir / "art_03.png", format="PNG", optimize=True)


def generate_all_textures(tex_dir: Path) -> list[Path]:
    tex_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(20261217)

    # 1. Color-calibrated CC0 photo architectural surfaces (bright sunlit Grade-A skyscraper palette!)
    _regrade_photo_surface(ASSETS_PBR / "beige_wall_001_rgb.png", tex_dir / "wall_plaster_clean.png", (0.93, 0.92, 0.89), contrast=0.40, sat_keep=0.08, size=512)
    _regrade_photo_surface(ASSETS_PBR / "grey_plaster_rgb.png", tex_dir / "wall_accent_stone.png", (0.85, 0.86, 0.87), contrast=0.50, sat_keep=0.08, size=512)
    _make_venetian_terrazzo(ASSETS_PBR / "terrazzo_tiles_rgb.png", tex_dir / "terrazzo_venetian.png", size=1024)
    _make_honed_limestone_slabs(ASSETS_PBR / "terrazzo_tiles_rgb.png", tex_dir / "corridor_stone_clean.png", size=1024)
    # Refined satin-sealed troweled architectural micro-cement (smooth sheen, low noise, zero gritty rough patch!)
    _regrade_photo_surface(ASSETS_PBR / "hangar_concrete_floor_rgb.png", tex_dir / "studio_concrete_clean.png", (0.58, 0.60, 0.63), contrast=0.38, sat_keep=0.06, size=1024)
    _regrade_photo_surface(ASSETS_PBR / "herringbone_parquet_rgb.png", tex_dir / "exec_walnut_parquet.png", (0.34, 0.24, 0.17), contrast=0.95, sat_keep=0.30, size=1024)

    # 2. Rich heathered dark commercial modular carpet tiles (zero baby-blue plastic squares!)
    _make_photo_carpet_tiles(ASSETS_PBR / "denim_fabric_05_rgb.png", tex_dir / "carpet_bullpen.png", (0.29, 0.33, 0.38), heather_amp=0.065, grid_n=4)
    _make_photo_carpet_tiles(ASSETS_PBR / "denim_fabric_05_rgb.png", tex_dir / "carpet_boardroom.png", (0.24, 0.27, 0.32), heather_amp=0.065, grid_n=4)
    _make_photo_carpet_tiles(ASSETS_PBR / "caban_rgb.png", tex_dir / "carpet_lounge.png", (0.62, 0.59, 0.54), heather_amp=0.055, grid_n=4)

    # 3. Architectural details, ceiling, 18F skyline, cafe bar & signage
    _make_carrara_marble(rng, tex_dir / "carrara_marble.png")
    _make_ceiling_acoustic_grid(tex_dir / "ceiling_acoustic_grid.png")
    _make_city_skyline_18f(tex_dir / "city_skyline_18f.png")
    _make_cafe_subway_tile(tex_dir / "cafe_subway_tile.png")
    _make_cafe_menu_board(tex_dir / "cafe_menu_board.png")
    _make_agile_whiteboard(tex_dir / "agile_whiteboard.png")
    _make_dcim_wall_monitor(tex_dir / "dcim_wall_monitor.png")
    _make_crac_louver_grille(tex_dir / "crac_louver_grille.png")
    _make_exit_sign(tex_dir / "exit_sign.png")
    _make_room_tablet(tex_dir / "tablet_horizon.png", "HORIZON 1801", "AVAILABLE", (46, 224, 148), flip_h=True)
    _make_room_tablet(tex_dir / "tablet_nova.png", "NOVA 1803", "IN MEETING", (246, 168, 52), flip_h=True)
    _make_room_tablet(tex_dir / "tablet_studio.png", "HW STUDIO 1806", "LAB ACTIVE", (58, 198, 248), flip_h=True)
    _make_world_clocks(tex_dir / "world_clocks.png")
    _make_mail_cubbies(tex_dir / "mail_cubbies.png")
    _make_wayfinding_pillar(tex_dir / "wayfinding_pillar.png")
    _make_elev_display(tex_dir / "elev_display_18f.png")
    _make_studio_pegboard(tex_dir / "studio_pegboard.png")
    _make_room_sign(tex_dir / "sign_horizon.png", "1801", "HORIZON BOARDROOM", flip_h=True)
    _make_room_sign(tex_dir / "sign_cafe.png", "1802", "ESPRESSO CAFE", flip_h=False)
    _make_room_sign(tex_dir / "sign_server.png", "1805", "SERVER ROOM · TIER 4", flip_h=False)
    _make_room_sign(tex_dir / "sign_studio.png", "1806", "HARDWARE STUDIO", flip_h=True)
    _make_room_sign(tex_dir / "sign_lobby.png", "1800", "GRAND RECEPTION", flip_h=True)
    _make_room_sign(tex_dir / "sign_nova.png", "1803", "NOVA MEETING", flip_h=True)
    _make_room_sign(tex_dir / "sign_showroom.png", "1804", "ROBOTICS SHOWROOM", flip_h=True)
    _make_room_sign(tex_dir / "sign_library.png", "1807", "FOCUS LIBRARY", flip_h=False)
    _make_room_sign(tex_dir / "sign_noc.png", "1808", "IT NOC OPS", flip_h=False)
    _make_room_sign(tex_dir / "sign_mail.png", "1809", "MAIL & PRINT HUB", flip_h=False)

    _make_server_floor_tile(rng, tex_dir / "server_floor_tile.png")
    _make_rack_front_42u(rng, tex_dir / "rack_front_42u.png")
    _make_safety_ramp(rng, tex_dir / "safety_hazard_ramp.png")
    _make_logo_feature_wall(tex_dir / "logo_feature_wall.png")
    _make_boardroom_deck(tex_dir / "boardroom_deck.png")
    _make_showroom_wall(tex_dir / "showroom_wall.png")
    _make_lobby_directory(tex_dir / "lobby_directory.png")
    _make_noc_screens(tex_dir)
    _make_ide_screens(tex_dir)
    _make_modern_artworks(tex_dir)

    return sorted(tex_dir.glob("*.png"))


if __name__ == "__main__":
    out_dir = PKG_DIR / "textures"
    made = generate_all_textures(out_dir)
    print(f"Generated {len(made)} Round 3 architectural/PBR/UI textures in {out_dir}")

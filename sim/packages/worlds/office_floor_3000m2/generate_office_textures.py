#!/usr/bin/env python3
"""Deterministic procedural architectural texture synthesizer for office_floor_3000m2.

Generates compact tileable PNG textures (materials, flooring, wood, acoustic carpet,
raised server-room floor, 42U server rack fronts, and UI displays) using NumPy + Pillow.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont


def _save_rgb(arr: np.ndarray, path: Path) -> None:
    clipped = np.clip(np.rint(arr), 0, 255).astype(np.uint8)
    Image.fromarray(clipped, mode="RGB").save(path, format="PNG", optimize=True)


def _load_font(size: int, bold: bool = True) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = (
        [r"C:\Windows\Fonts\segoeui.ttf", r"C:\Windows\Fonts\arialbd.ttf", r"C:\Windows\Fonts\msyhbd.ttc"]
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


def _make_terrazzo_lobby(rng: np.random.Generator, path: Path, size: int = 512) -> None:
    base = np.full((size, size, 3), [194.0, 188.0, 178.0], dtype=np.float32)
    # Soft organic stone mottling
    noise = rng.normal(0.0, 3.6, (size, size, 1)).astype(np.float32)
    base += noise
    # Large-format 4x4 limestone/terrazzo tiles with distinct per-tile tone variation & crisp grout
    tile = size // 4
    for gy in range(4):
        for gx in range(4):
            y0, y1 = gy * tile, (gy + 1) * tile
            x0, x1 = gx * tile, (gx + 1) * tile
            delta = rng.uniform(-7.0, 7.0)
            base[y0:y1, x0:x1] += delta
    # Fine terrazzo mineral flecks (warm sand, grey granite, ivory quartz)
    img = Image.fromarray(np.clip(base, 0, 255).astype(np.uint8), mode="RGB")
    draw = ImageDraw.Draw(img)
    fleck_colors = [(154, 146, 134), (130, 128, 124), (222, 217, 208), (170, 156, 138), (112, 118, 126)]
    for _ in range(1600):
        fx = int(rng.integers(0, size))
        fy = int(rng.integers(0, size))
        r = int(rng.integers(1, 4))
        col = fleck_colors[int(rng.integers(0, len(fleck_colors)))]
        draw.ellipse((fx - r, fy - r, fx + r, fy + r), fill=col)
    # Crisp 2px architectural grout lines
    grout = (142, 136, 128)
    for k in range(4):
        p = k * tile
        draw.line([(0, p), (size, p)], fill=grout, width=2)
        draw.line([(p, 0), (p, size)], fill=grout, width=2)
    img.save(path, format="PNG", optimize=True)


def _make_corridor_travertine(rng: np.random.Generator, path: Path, size: int = 512) -> None:
    arr = np.full((size, size, 3), [208.0, 202.0, 192.0], dtype=np.float32)
    # Horizontal travertine stone veining
    y_idx = np.linspace(0, 6.0 * np.pi, size, dtype=np.float32)[:, None]
    x_idx = np.linspace(0, 2.0 * np.pi, size, dtype=np.float32)[None, :]
    vein = 4.5 * np.sin(y_idx * 2.3 + 0.7 * np.sin(x_idx)) + 2.5 * np.cos(y_idx * 5.0)
    arr += vein[:, :, None] + rng.normal(0.0, 2.0, (size, size, 1)).astype(np.float32)
    # Staggered rectangular architectural pavers (4 rows x 2 cols)
    row_h = size // 4
    col_w = size // 2
    for r in range(4):
        y0, y1 = r * row_h, (r + 1) * row_h
        shift = (col_w // 2) if (r % 2 == 1) else 0
        for c in range(3):
            x0 = (c * col_w + shift - col_w) % size
            # Subtle per-paver tint
            tone = rng.uniform(-4.5, 4.5)
            xs = (np.arange(col_w) + x0) % size
            arr[y0:y1, xs] += tone
    img = Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8), mode="RGB")
    draw = ImageDraw.Draw(img)
    seam = (192, 186, 176)
    for r in range(4):
        y = r * row_h
        draw.line([(0, y), (size, y)], fill=seam, width=2)
        shift = (col_w // 2) if (r % 2 == 1) else 0
        for c in range(2):
            x = (c * col_w + shift) % size
            draw.line([(x, y), (x, y + row_h)], fill=seam, width=2)
    img.save(path, format="PNG", optimize=True)


def _make_wood_planks(
    rng: np.random.Generator,
    path: Path,
    base_rgb: tuple[float, float, float],
    grain_amp: float,
    plank_rows: int,
    size: int = 512,
) -> None:
    arr = np.zeros((size, size, 3), dtype=np.float32)
    row_h = size // plank_rows
    x_grid = np.linspace(0.0, 2.0 * np.pi, size, dtype=np.float32)[None, :]
    for r in range(plank_rows):
        y0, y1 = r * row_h, (r + 1) * row_h
        h = y1 - y0
        y_local = np.linspace(0.0, 1.0, h, dtype=np.float32)[:, None]
        # Staggered plank butt-joint
        split = int(((r * 173 + 64) % size))
        for seg_idx in range(2):
            if seg_idx == 0:
                xs = slice(0, split)
                w = split
            else:
                xs = slice(split, size)
                w = size - split
            if w <= 0:
                continue
            tone = rng.uniform(-11.0, 11.0)
            freq = rng.uniform(5.0, 11.0)
            phase = rng.uniform(0.0, 6.28)
            xw = x_grid[:, xs]
            grain = (
                grain_amp * np.sin(y_local * freq * np.pi + 0.35 * np.sin(xw * 2.0 + phase))
                + 0.45 * grain_amp * np.sin(y_local * freq * 2.4 * np.pi + phase)
            )
            speck = rng.normal(0.0, 1.8, (h, w)).astype(np.float32)
            for ch in range(3):
                scale = 1.0 if ch == 0 else (0.88 if ch == 1 else 0.72)
                arr[y0:y1, xs, ch] = base_rgb[ch] + (tone + grain + speck) * scale
        # Dark beveled horizontal plank seam
        arr[y0 : y0 + 2, :, :] *= 0.68
        if 1 < split < size - 1:
            arr[y0:y1, split - 1 : split + 1, :] *= 0.66
    _save_rgb(arr, path)


def _make_carpet_tiles(
    rng: np.random.Generator,
    path: Path,
    base_rgb: tuple[float, float, float],
    grid_n: int = 4,
    ribbed: bool = False,
    size: int = 512,
) -> None:
    arr = np.zeros((size, size, 3), dtype=np.float32)
    tile = size // grid_n
    for gy in range(grid_n):
        for gx in range(grid_n):
            y0, y1 = gy * tile, (gy + 1) * tile
            x0, x1 = gx * tile, (gx + 1) * tile
            # Quarter-turn corporate modular carpet sheen difference
            checker_bias = 4.0 if ((gx + gy) % 2 == 0) else -4.0
            tone = checker_bias + rng.uniform(-2.5, 2.5)
            h, w = y1 - y0, x1 - x0
            yy, xx = np.mgrid[0:h, 0:w]
            if ribbed or ((gx + gy) % 2 == 0):
                weave = 4.2 * np.sin(xx * (np.pi / 2.0)) + 2.0 * np.sin(yy * (np.pi / 4.0))
            else:
                weave = 4.2 * np.sin(yy * (np.pi / 2.0)) + 2.0 * np.sin(xx * (np.pi / 4.0))
            grain = rng.normal(0.0, 4.2, (h, w)).astype(np.float32)
            for ch in range(3):
                arr[y0:y1, x0:x1, ch] = base_rgb[ch] + tone + weave + grain
            # Subtle carpet tile border seam
            arr[y0 : y0 + 2, x0:x1, :] *= 0.84
            arr[y0:y1, x0 : x0 + 2, :] *= 0.84
    _save_rgb(arr, path)


def _make_concrete_studio(rng: np.random.Generator, path: Path, size: int = 512) -> None:
    arr = np.full((size, size, 3), [174.0, 178.0, 182.0], dtype=np.float32)
    # Soft troweled concrete clouds (low-freq periodic sinusoids + fine grain)
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32) * (2.0 * np.pi / size)
    cloud = (
        6.5 * np.sin(xx + 0.8 * np.cos(yy * 2.0))
        + 4.5 * np.cos(yy * 2.0 - xx)
        + 3.0 * np.sin(xx * 3.0 + yy * 3.0)
    )
    arr += cloud[:, :, None] + rng.normal(0.0, 3.0, (size, size, 1)).astype(np.float32)
    # Control joint grid (2x2 large slabs)
    half = size // 2
    for p in (0, half):
        arr[p : p + 2, :, :] *= 0.78
        arr[:, p : p + 2, :] *= 0.78
    _save_rgb(arr, path)


def _make_server_floor_tile(rng: np.random.Generator, path: Path, size: int = 512) -> None:
    arr = np.full((size, size, 3), [150.0, 158.0, 168.0], dtype=np.float32)
    arr += rng.normal(0.0, 2.2, (size, size, 1)).astype(np.float32)
    tile = size // 4
    img = Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8), mode="RGB")
    draw = ImageDraw.Draw(img)
    for gy in range(4):
        for gx in range(4):
            x0, y0 = gx * tile, gy * tile
            x1, y1 = x0 + tile - 1, y0 + tile - 1
            # Subtle silver-grey metal bevel frame
            draw.rectangle((x0, y0, x1, y1), outline=(92, 100, 112), width=2)
            draw.rectangle((x0 + 2, y0 + 2, x1 - 2, y1 - 2), outline=(176, 184, 194), width=1)
            # Corner locking screws
            for sx in (x0 + 7, x1 - 7):
                for sy in (y0 + 7, y1 - 7):
                    draw.ellipse((sx - 2, sy - 2, sx + 2, sy + 2), fill=(86, 94, 106))
            # Perforated cold-aisle airflow tile pattern on alternating tiles
            if (gx + gy) % 2 == 0:
                for py in range(y0 + 18, y1 - 14, 12):
                    for px in range(x0 + 18, x1 - 14, 12):
                        draw.rectangle((px, py, px + 4, py + 4), fill=(62, 72, 84))
    img.save(path, format="PNG", optimize=True)


def _make_wall_plaster(rng: np.random.Generator, path: Path, size: int = 512) -> None:
    arr = np.full((size, size, 3), [236.0, 234.0, 228.0], dtype=np.float32)
    arr += rng.normal(0.0, 2.4, (size, size, 1)).astype(np.float32)
    # Subtle architectural drywall / acoustic vertical panel reveals every 128px
    for x in range(0, size, 128):
        arr[:, x : x + 2, :] *= 0.93
    _save_rgb(arr, path)


def _make_rack_front_42u(rng: np.random.Generator, path: Path) -> None:
    w, h = 256, 512
    img = Image.new("RGB", (w, h), (30, 35, 44))
    draw = ImageDraw.Draw(img)
    # Outer anodized cabinet bezel
    draw.rectangle((4, 4, w - 5, h - 5), outline=(84, 96, 112), width=4)
    draw.rectangle((14, 14, w - 15, h - 15), fill=(18, 22, 28), outline=(66, 76, 92), width=2)
    # 18 visible 2U server blades with silver rails, ventilation slots + bright status LEDs
    n_blades = 18
    top, bot = 22, h - 22
    step = (bot - top) // n_blades
    for i in range(n_blades):
        y0 = top + i * step
        y1 = y0 + step - 4
        draw.rectangle((20, y0, w - 21, y1), fill=(36, 42, 54), outline=(74, 86, 102), width=1)
        # Ventilation slots
        for vx in range(32, w - 84, 11):
            draw.rectangle((vx, y0 + 5, vx + 6, y1 - 5), fill=(14, 17, 22))
        # Brushed silver rack ears
        draw.rectangle((22, y0 + 3, 27, y1 - 3), fill=(142, 152, 168))
        draw.rectangle((w - 28, y0 + 3, w - 23, y1 - 3), fill=(142, 152, 168))
        # Crisp bright status LED clusters
        cy = (y0 + y1) // 2
        draw.rectangle((w - 72, cy - 3, w - 60, cy + 3), fill=(44, 250, 156))
        draw.rectangle((w - 54, cy - 3, w - 42, cy + 3), fill=(42, 218, 255))
        if i % 3 == 1 or rng.random() < 0.30:
            draw.rectangle((w - 38, cy - 3, w - 30, cy + 3), fill=(255, 192, 42))
    img.save(path, format="PNG", optimize=True)


def _make_dashboard_screen(path: Path, *, flip_h: bool = False) -> None:
    w, h = 512, 256
    img = Image.new("RGB", (w, h), (13, 19, 28))
    draw = ImageDraw.Draw(img)
    f_hdr = _load_font(18, bold=True)
    f_sm = _load_font(12, bold=False)

    # Top sleek telemetry header bar
    draw.rectangle((0, 0, w, 34), fill=(20, 30, 44))
    draw.ellipse((14, 11, 26, 23), fill=(34, 224, 146))
    draw.text((34, 7), "LINGTU FLEET OPS  |  FLOOR 18", font=f_hdr, fill=(232, 242, 250))
    draw.rounded_rectangle((w - 104, 7, w - 12, 27), radius=5, fill=(20, 92, 66))
    draw.text((w - 92, 10), "ONLINE 99.9%", font=f_sm, fill=(196, 252, 228))

    # Left panel: architectural floorplan + cyan route preview
    draw.rounded_rectangle((12, 46, 292, 242), radius=8, fill=(18, 27, 39), outline=(42, 62, 86), width=2)
    for gx in range(32, 280, 34):
        draw.line([(gx, 56), (gx, 232)], fill=(28, 42, 58), width=1)
    for gy in range(66, 232, 30):
        draw.line([(22, gy), (282, gy)], fill=(28, 42, 58), width=1)
    # Stylized route polyline + waypoint nodes
    pts = [(42, 210), (96, 204), (96, 134), (168, 134), (168, 76), (254, 134), (254, 206), (146, 206), (42, 210)]
    draw.line(pts, fill=(46, 204, 248), width=4)
    for px, py in pts[:-1]:
        draw.ellipse((px - 5, py - 5, px + 5, py + 5), fill=(38, 232, 150), outline=(14, 22, 32), width=2)

    # Right top panel: live bar chart metrics
    draw.rounded_rectangle((304, 46, 500, 144), radius=8, fill=(18, 27, 39), outline=(42, 62, 86), width=2)
    draw.text((316, 54), "TELEMETRY LOAD", font=f_sm, fill=(148, 178, 206))
    bars = [42, 58, 36, 62, 50, 66, 48, 56]
    for idx, bh in enumerate(bars):
        bx = 318 + idx * 21
        col = (46, 204, 248) if idx % 2 == 0 else (38, 226, 148)
        draw.rounded_rectangle((bx, 134 - bh, bx + 13, 134), radius=3, fill=col)

    # Right bottom panel: mission KPI cards
    draw.rounded_rectangle((304, 154, 500, 242), radius=8, fill=(18, 27, 39), outline=(42, 62, 86), width=2)
    draw.text((316, 164), "ACTIVE TOUR: 9/9 PTS", font=f_sm, fill=(224, 240, 250))
    draw.rounded_rectangle((316, 188, 486, 202), radius=4, fill=(32, 46, 64))
    draw.rounded_rectangle((316, 188, 462, 202), radius=4, fill=(38, 226, 148))
    draw.text((316, 212), "SAFETY: 0 CONTACTS", font=f_sm, fill=(120, 244, 188))
    if flip_h:
        img = img.transpose(Image.Transpose.FLIP_LEFT_RIGHT)
    img.save(path, format="PNG", optimize=True)


def _make_ide_screen(path: Path) -> None:
    w, h = 256, 160
    img = Image.new("RGB", (w, h), (18, 22, 30))
    draw = ImageDraw.Draw(img)
    # Sidebar + editor code lines + right plot
    draw.rectangle((0, 0, w, 16), fill=(28, 34, 46))
    draw.rectangle((0, 16, 42, h), fill=(22, 27, 36))
    colors = [(110, 194, 246), (132, 232, 168), (244, 198, 108), (196, 154, 244), (170, 184, 202)]
    for row in range(14):
        y = 24 + row * 9
        indent = 52 + ((row * 17) % 3) * 10
        length = 45 + ((row * 37) % 85)
        draw.rectangle((indent, y, min(176, indent + length), y + 4), fill=colors[row % len(colors)])
    # Right side miniature 3D viewport preview
    draw.rounded_rectangle((184, 24, 248, 148), radius=4, fill=(14, 24, 34), outline=(44, 72, 98), width=1)
    draw.line([(194, 130), (212, 96), (228, 72), (240, 44)], fill=(48, 218, 248), width=3)
    draw.ellipse((235, 39, 245, 49), fill=(38, 232, 148))
    img.save(path, format="PNG", optimize=True)


def _make_logo_feature_wall(path: Path) -> None:
    w, h = 512, 256
    img = Image.new("RGB", (w, h), (52, 34, 24))
    draw = ImageDraw.Draw(img)
    # Architectural vertical walnut acoustic slats
    for x in range(0, w, 16):
        draw.rectangle((x, 0, x + 10, h), fill=(78, 52, 36))
        draw.rectangle((x + 10, 0, x + 16, h), fill=(32, 20, 14))
    # Brushed dark metal emblem backing plate + glowing cyan accent line
    draw.rounded_rectangle((66, 56, w - 66, h - 56), radius=10, fill=(20, 26, 34), outline=(66, 186, 218), width=3)
    draw.rectangle((92, 164, w - 92, 169), fill=(40, 210, 240))
    f_big = _load_font(56, bold=True)
    f_sub = _load_font(18, bold=False)
    tb = draw.textbbox((0, 0), "LINGTU", font=f_big)
    tw = tb[2] - tb[0]
    draw.text(((w - tw) // 2, 82), "LINGTU", font=f_big, fill=(240, 246, 252))
    sub = "AUTONOMOUS ROBOTICS  ·  HQ"
    sb = draw.textbbox((0, 0), sub, font=f_sub)
    sw = sb[2] - sb[0]
    draw.text(((w - sw) // 2, 178), sub, font=f_sub, fill=(166, 214, 232))
    # MuJoCo +Y box face maps U right-to-left; pre-flip so text reads left-to-right from the lobby.
    img = img.transpose(Image.Transpose.FLIP_LEFT_RIGHT)
    img.save(path, format="PNG", optimize=True)


def _make_safety_ramp(rng: np.random.Generator, path: Path, size: int = 256) -> None:
    arr = np.full((size, size, 3), [126.0, 134.0, 144.0], dtype=np.float32)
    arr += rng.normal(0.0, 3.0, (size, size, 1)).astype(np.float32)
    img = Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8), mode="RGB")
    draw = ImageDraw.Draw(img)
    # Brushed anti-slip transverse grooves
    for y in range(6, size, 12):
        draw.line([(24, y), (size - 24, y)], fill=(96, 104, 114), width=2)
    # Crisp amber/charcoal safety hazard edge strips on left & right sides
    for side_x0, side_x1 in ((0, 22), (size - 22, size)):
        draw.rectangle((side_x0, 0, side_x1, size), fill=(238, 178, 28))
        for y in range(-size, size * 2, 24):
            draw.polygon([(side_x0, y), (side_x1, y + 12), (side_x1, y + 22), (side_x0, y + 10)], fill=(36, 40, 46))
    img.save(path, format="PNG", optimize=True)


def generate_all_textures(tex_dir: Path) -> list[Path]:
    tex_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(20261217)
    files = {
        "terrazzo_lobby.png": lambda p: _make_terrazzo_lobby(rng, p),
        "corridor_travertine.png": lambda p: _make_corridor_travertine(rng, p),
        "oak_plank.png": lambda p: _make_wood_planks(rng, p, (186.0, 148.0, 106.0), 9.0, 8),
        "walnut_wood.png": lambda p: _make_wood_planks(rng, p, (94.0, 62.0, 42.0), 8.0, 6),
        "carpet_bullpen.png": lambda p: _make_carpet_tiles(rng, p, (104.0, 118.0, 136.0), grid_n=4, ribbed=False),
        "carpet_boardroom.png": lambda p: _make_carpet_tiles(rng, p, (86.0, 96.0, 108.0), grid_n=4, ribbed=True),
        "carpet_lounge.png": lambda p: _make_carpet_tiles(rng, p, (166.0, 154.0, 138.0), grid_n=4, ribbed=False),
        "concrete_studio.png": lambda p: _make_concrete_studio(rng, p),
        "server_floor_tile.png": lambda p: _make_server_floor_tile(rng, p),
        "wall_plaster.png": lambda p: _make_wall_plaster(rng, p),
        "rack_front_42u.png": lambda p: _make_rack_front_42u(rng, p),
        "dashboard_screen.png": lambda p: _make_dashboard_screen(p, flip_h=False),
        "dashboard_screen_pos_y.png": lambda p: _make_dashboard_screen(p, flip_h=True),
        "ide_screen.png": _make_ide_screen,
        "logo_feature_wall.png": _make_logo_feature_wall,
        "safety_hazard_ramp.png": lambda p: _make_safety_ramp(rng, p),
    }
    created: list[Path] = []
    for name, fn in files.items():
        out = tex_dir / name
        fn(out)
        created.append(out)
    return created


if __name__ == "__main__":
    out_dir = Path(__file__).resolve().parent / "textures"
    made = generate_all_textures(out_dir)
    print(f"Generated {len(made)} architectural textures in {out_dir}")

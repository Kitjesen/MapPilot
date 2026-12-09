"""Generate deterministic crisp signage, screen, and decal PNGs for v3 Blender bake."""

from __future__ import annotations

from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


def _font(size: int) -> ImageFont.ImageFont:
    for cand in (
        "C:/Windows/Fonts/arialbd.ttf",
        "C:/Windows/Fonts/arial.ttf",
        "C:/Windows/Fonts/segoeui.ttf",
    ):
        if Path(cand).is_file():
            return ImageFont.truetype(cand, size=size)
    return ImageFont.load_default()


def _make_sign(text: str, accent: tuple[int, int, int], path: Path) -> None:
    im = Image.new("RGB", (1024, 256), (26, 32, 36))
    d = ImageDraw.Draw(im)
    d.rectangle([0, 0, 1023, 255], outline=accent, width=10)
    d.rectangle([16, 16, 48, 239], fill=accent)
    d.text((80, 82), text, fill=(242, 246, 244), font=_font(72))
    im.save(path)


def _make_dashboard(path: Path) -> None:
    im = Image.new("RGB", (512, 320), (14, 24, 34))
    d = ImageDraw.Draw(im)
    d.rectangle([14, 14, 498, 52], fill=(22, 68, 86))
    d.text((28, 22), "DOSO FACTORY TELEMETRY v3.0", fill=(180, 240, 235), font=_font(20))
    cols = [(44, 195, 130), (235, 165, 45), (70, 175, 245), (235, 90, 75)]
    for i, c in enumerate(cols):
        x0 = 24 + i * 118
        d.rectangle([x0, 72, x0 + 104, 165], fill=(22, 38, 52), outline=c, width=2)
        d.rectangle([x0 + 12, 130 - (i * 12), x0 + 90, 152], fill=c)
    d.rectangle([24, 182, 488, 300], fill=(18, 32, 44), outline=(55, 95, 120), width=2)
    for k in range(8):
        x = 42 + k * 56
        h = 30 + ((k * 37) % 68)
        d.rectangle([x, 286 - h, x + 36, 286], fill=(56, 188, 178))
    im.save(path)


def _make_campus_map(path: Path) -> None:
    im = Image.new("RGB", (512, 512), (24, 34, 40))
    d = ImageDraw.Draw(im)
    d.text((28, 18), "DOSO CAMPUS FLOORPLAN 3.0", fill=(235, 242, 240), font=_font(24))
    boxes = [
        (36, 70, 220, 175, (72, 135, 175), "ELECTRICAL"),
        (235, 70, 355, 175, (52, 165, 125), "CHARGING"),
        (375, 70, 476, 225, (195, 135, 52), "RACKS"),
        (36, 210, 185, 340, (205, 110, 45), "CNC & ARM"),
        (200, 345, 325, 445, (70, 125, 190), "OFFICE"),
        (290, 225, 425, 335, (90, 165, 185), "QC LAB"),
        (430, 240, 485, 445, (215, 170, 45), "DOCK"),
    ]
    for x0, y0, x1, y1, c, lbl in boxes:
        d.rectangle([x0, y0, x1, y1], fill=(34, 48, 56), outline=c, width=4)
        d.text((x0 + 8, (y0 + y1) // 2 - 10), lbl, fill=(235, 240, 240), font=_font(16))
    d.ellipse([238, 458, 266, 486], fill=(45, 220, 95))
    d.text((275, 462), "YOU ARE HERE", fill=(180, 250, 195), font=_font(16))
    im.save(path)


def _make_scope(path: Path) -> None:
    im = Image.new("RGB", (384, 256), (12, 28, 22))
    d = ImageDraw.Draw(im)
    for gx in range(0, 384, 32):
        d.line([(gx, 0), (gx, 255)], fill=(24, 60, 46), width=1)
    for gy in range(0, 256, 32):
        d.line([(0, gy), (383, gy)], fill=(24, 60, 46), width=1)
    import math
    pts = [(x, int(128 + 68 * math.sin(x * 0.055) * math.cos(x * 0.014))) for x in range(0, 384, 4)]
    d.line(pts, fill=(68, 245, 145), width=4)
    im.save(path)


def _make_vending_front(path: Path) -> None:
    im = Image.new("RGB", (384, 640), (156, 22, 22))
    d = ImageDraw.Draw(im)
    # Crimson industrial enamel frame + illuminated header banner
    d.rectangle([0, 0, 383, 639], fill=(158, 22, 22))
    d.rectangle([22, 18, 362, 74], fill=(24, 34, 42), outline=(210, 218, 224), width=3)
    d.text((64, 33), "DOSO REFRESH", fill=(235, 245, 248), font=_font(28))
    # Dark refrigerated glass showcase bay
    d.rectangle([28, 86, 304, 472], fill=(18, 25, 32), outline=(215, 222, 228), width=5)
    bottles = [
        (36, 130, 195), (28, 165, 110), (185, 58, 45), (225, 168, 42), (48, 92, 168),
    ]
    for row in range(5):
        y = 102 + row * 72
        # Glass shelf & cool white LED undershelf glow
        d.rectangle([34, y + 52, 298, y + 56], fill=(185, 200, 210))
        d.rectangle([34, y + 56, 298, y + 63], fill=(42, 52, 60))
        for col in range(5):
            x = 46 + col * 48
            c = bottles[(row + col) % len(bottles)]
            # Slender chilled bottle silhouette (neck, cap, label)
            d.rectangle([x + 10, y + 6, x + 22, y + 13], fill=(225, 228, 232))
            d.rectangle([x + 8, y + 13, x + 24, y + 21], fill=c)
            d.rectangle([x + 4, y + 21, x + 28, y + 51], fill=c, outline=(28, 34, 40), width=1)
            d.rectangle([x + 5, y + 29, x + 27, y + 41], fill=(236, 238, 240))
            d.rectangle([x + 7, y + 57, x + 25, y + 62], fill=(230, 234, 236))
    # Right keypad / card reader / coin panel
    d.rectangle([314, 150, 362, 340], fill=(32, 38, 44), outline=(140, 148, 156), width=2)
    d.rectangle([322, 166, 354, 196], fill=(30, 95, 125))
    for r in range(4):
        for c in range(3):
            kx = 323 + c * 11
            ky = 212 + r * 14
            d.rectangle([kx, ky, kx + 8, ky + 10], fill=(188, 195, 200))
    # Stainless retrieval flap
    d.rectangle([34, 502, 296, 590], fill=(22, 26, 30), outline=(175, 182, 188), width=4)
    d.rectangle([42, 512, 288, 534], fill=(145, 154, 162))
    im.save(path)


def _make_barcode_label(path: Path) -> None:
    im = Image.new("RGB", (256, 160), (242, 240, 234))
    d = ImageDraw.Draw(im)
    d.rectangle([6, 6, 250, 154], outline=(36, 40, 44), width=3)
    d.text((18, 14), "DOSO FREIGHT", fill=(28, 32, 36), font=_font(22))
    d.line([(16, 44), (240, 44)], fill=(40, 44, 48), width=2)
    for idx in range(32):
        x = 22 + idx * 6
        w = 2 if idx % 3 == 0 else (4 if idx % 5 == 0 else 1)
        d.rectangle([x, 58, x + w, 124], fill=(22, 24, 26))
    d.text((22, 128), "LT-300-PKG-09", fill=(40, 44, 48), font=_font(16))
    im.save(path)


def _make_poster(path: Path) -> None:
    im = Image.new("RGB", (384, 288), (238, 232, 218))
    d = ImageDraw.Draw(im)
    d.rectangle([12, 12, 372, 276], outline=(38, 46, 54), width=8)
    d.polygon([(192, 48), (310, 232), (74, 232)], fill=(235, 178, 36), outline=(26, 30, 34))
    d.text((120, 238), "SAFETY FIRST", fill=(26, 32, 36), font=_font(24))
    im.save(path)


def generate_all_textures(out_dir: Path) -> dict[str, str]:
    """Create all PNG assets needed by Blender v3 baking and return name->path map."""
    out_dir.mkdir(parents=True, exist_ok=True)
    specs = {
        "sign_office": ("OFFICE & LOUNGE", (58, 145, 205)),
        "sign_qc": ("QC METROLOGY LAB", (42, 175, 175)),
        "sign_elec": ("ELECTRICAL & SERVER", (230, 162, 38)),
        "sign_dock": ("LOADING & DISPATCH", (225, 148, 34)),
        "sign_charge": ("CHARGING & SERVICE", (48, 190, 118)),
    }
    paths: dict[str, str] = {}
    for key, (label, accent) in specs.items():
        p = out_dir / f"{key}.png"
        _make_sign(label, accent, p)
        paths[key] = str(p.resolve())
    for key, fn in (
        ("screen_dashboard", _make_dashboard),
        ("screen_campus_map", _make_campus_map),
        ("screen_scope", _make_scope),
        ("vending_front", _make_vending_front),
        ("safety_poster", _make_poster),
        ("freight_label", _make_barcode_label),
    ):
        p = out_dir / f"{key}.png"
        fn(p)
        paths[key] = str(p.resolve())
    return paths

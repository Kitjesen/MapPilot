"""Fast real thumbnail generator for LingTu Asset Hub.

Generates crisp JPEG thumbnails into `sim/library/asset_hub/thumbnails/<id>.jpg`:
- PBR materials (`pbr_material`): 384x288 studio composite (Albedo + Normal/Rough/Disp).
- HDRIs (`hdri`): 384x216 auto-exposed, ACES-filmic tone-mapped sRGB panorama from .exr/.hdr.
- 3D models (`model_3d`): resized bundled preview/thumbnail when present; leaves `None`
  otherwise so the WebGL Studio can render true 3D previews instead of flat UV textures.
- Archives (`archive`): extracts bundled `thumbnails/*.jpg|png` directly from `.zip` archives.
"""
from __future__ import annotations

import argparse
import io
import json
import os
import zipfile
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
from typing import Any

# Enable OpenEXR decoding in OpenCV before importing cv2.
os.environ.setdefault("OPENCV_IO_ENABLE_OPENEXR", "1")

import numpy as np
from PIL import Image, ImageOps

from sim.tools.asset_hub import (
    ASSET_HUB_DIR,
    CATALOG_PATH,
    REPO_ROOT,
    THUMBNAILS_DIR,
    ensure_hub_dirs,
)

THUMB_SIZE = (384, 288)
HDRI_SIZE = (384, 216)
JPEG_QUALITY = 84
STUDIO_BG = (24, 28, 36)
DIVIDER_BG = (16, 19, 25)


def _load_rgb_image(path: Path) -> Image.Image:
    """Open any 8-bit or 16-bit image file and normalize cleanly to 8-bit RGB."""
    with Image.open(path) as raw:
        raw.load()
        if raw.mode in ("I;16", "I;16L", "I;16B", "I", "F"):
            arr = np.asarray(raw, dtype=np.float32)
            lo, hi = float(np.percentile(arr, 1)), float(np.percentile(arr, 99))
            if hi <= lo:
                hi = lo + 1.0
            norm = np.clip((arr - lo) / (hi - lo), 0.0, 1.0)
            u8 = (norm * 255.0).astype(np.uint8)
            return Image.fromarray(u8, mode="L").convert("RGB")
        if raw.mode in ("RGBA", "LA", "PA"):
            rgba = raw.convert("RGBA")
            bg = Image.new("RGBA", rgba.size, (*STUDIO_BG, 255))
            return Image.alpha_composite(bg, rgba).convert("RGB")
        return raw.convert("RGB")


def _render_pbr_thumbnail(asset: dict[str, Any], repo_root: Path, out_path: Path) -> str | None:
    maps: dict[str, str] = asset.get("maps") or {}
    albedo_rel = maps.get("albedo") or asset.get("primary_path")
    albedo_path = (repo_root / albedo_rel) if albedo_rel else None
    if not albedo_path or not albedo_path.is_file():
        return None

    aux_paths: list[Path] = []
    for key in ("normal", "roughness", "orm", "displacement"):
        rel = maps.get(key)
        if rel:
            p = repo_root / rel
            if p.is_file() and p != albedo_path:
                aux_paths.append(p)
    aux_paths = aux_paths[:3]

    w, h = THUMB_SIZE
    albedo_img = _load_rgb_image(albedo_path)

    if not aux_paths:
        canvas = ImageOps.fit(albedo_img, (w, h), method=Image.Resampling.LANCZOS)
    else:
        gap = 2
        left_w = 240
        right_w = w - left_w - gap
        canvas = Image.new("RGB", (w, h), DIVIDER_BG)
        left_tile = ImageOps.fit(albedo_img, (left_w, h), method=Image.Resampling.LANCZOS)
        canvas.paste(left_tile, (0, 0))

        n_aux = len(aux_paths)
        total_gap = gap * (n_aux - 1)
        base_h = (h - total_gap) // n_aux
        y = 0
        for idx, ap in enumerate(aux_paths):
            tile_h = (h - y) if idx == n_aux - 1 else base_h
            tile_img = ImageOps.fit(_load_rgb_image(ap), (right_w, tile_h), method=Image.Resampling.LANCZOS)
            canvas.paste(tile_img, (left_w + gap, y))
            y += tile_h + gap

    canvas.save(out_path, format="JPEG", quality=JPEG_QUALITY, optimize=True)
    return "pbr_composite"


def _decode_hdr_array(path: Path) -> np.ndarray | None:
    """Decode .exr / .hdr to float32 RGB array using OpenCV (preferred) or imageio fallback."""
    try:
        import cv2

        arr = cv2.imread(str(path), cv2.IMREAD_ANYCOLOR | cv2.IMREAD_ANYDEPTH)
        if arr is not None and arr.size > 0:
            if arr.ndim == 2:
                arr = np.stack([arr, arr, arr], axis=-1)
            elif arr.shape[2] >= 3:
                arr = arr[:, :, :3][:, :, ::-1]  # BGR -> RGB
            return arr.astype(np.float32, copy=False)
    except Exception:
        pass
    try:
        import imageio.v3 as iio

        arr = np.asarray(iio.imread(path), dtype=np.float32)
        if arr.ndim == 2:
            arr = np.stack([arr, arr, arr], axis=-1)
        elif arr.shape[2] >= 3:
            arr = arr[:, :, :3]
        return arr
    except Exception:
        return None


def _render_hdri_thumbnail(asset: dict[str, Any], repo_root: Path, out_path: Path) -> str | None:
    src_path = repo_root / asset["primary_path"]
    if not src_path.is_file():
        return None
    hdr = _decode_hdr_array(src_path)
    if hdr is None:
        return None

    # Sanitize non-finite / negative HDR radiance values
    hdr = np.nan_to_num(hdr, nan=0.0, posinf=65504.0, neginf=0.0)
    hdr = np.maximum(hdr, 0.0)

    # Robust exposure estimation based on 60th-percentile scene luminance
    lum = 0.2126 * hdr[..., 0] + 0.7152 * hdr[..., 1] + 0.0722 * hdr[..., 2]
    pos = lum[lum > 1e-4]
    key = float(np.percentile(pos, 60)) if pos.size > 0 else 0.5
    exposure = float(np.clip(0.36 / max(key, 1e-4), 0.04, 8.0))
    x = hdr * exposure

    # Narkowicz ACES filmic tone curve for vibrant, natural skies without white clipping
    mapped = (x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14)
    srgb = np.power(np.clip(mapped, 0.0, 1.0), 1.0 / 2.2)
    u8 = (srgb * 255.0 + 0.5).astype(np.uint8)

    img = Image.fromarray(u8, mode="RGB").resize(HDRI_SIZE, Image.Resampling.LANCZOS)
    img.save(out_path, format="JPEG", quality=JPEG_QUALITY, optimize=True)
    return "hdri_tonemap"


def _pad_preview_image(im: Image.Image, target_size: tuple[int, int] = THUMB_SIZE) -> Image.Image:
    """Fit a 3D preview without cropping off geometry, using seamless studio background padding."""
    if im.mode in ("RGBA", "LA", "PA"):
        rgba = im.convert("RGBA")
        bg = Image.new("RGBA", rgba.size, (*STUDIO_BG, 255))
        rgb = Image.alpha_composite(bg, rgba).convert("RGB")
        pad_color = STUDIO_BG
    else:
        rgb = im.convert("RGB")
        # Sample top-left corner pixel so solid studio backdrops extend seamlessly
        px = rgb.getpixel((0, 0))
        pad_color = px if isinstance(px, tuple) and len(px) == 3 else STUDIO_BG

    src_ratio = rgb.width / max(rgb.height, 1)
    dst_ratio = target_size[0] / target_size[1]
    if 0.85 * dst_ratio <= src_ratio <= 1.18 * dst_ratio:
        return ImageOps.fit(rgb, target_size, method=Image.Resampling.LANCZOS)
    return ImageOps.pad(rgb, target_size, method=Image.Resampling.LANCZOS, color=pad_color)


def _render_bundled_preview(asset: dict[str, Any], repo_root: Path, out_path: Path) -> str | None:
    preview_rel = asset.get("preview_source")
    if not preview_rel:
        return None
    src_path = repo_root / preview_rel
    if not src_path.is_file():
        return None
    with Image.open(src_path) as im:
        im.load()
        out_img = _pad_preview_image(im, THUMB_SIZE)
    out_img.save(out_path, format="JPEG", quality=JPEG_QUALITY, optimize=True)
    return "bundled_preview"


def _render_archive_preview(asset: dict[str, Any], repo_root: Path, out_path: Path) -> str | None:
    bundled = _render_bundled_preview(asset, repo_root, out_path)
    if bundled:
        return bundled
    zpath = repo_root / asset["primary_path"]
    if not zpath.is_file() or zpath.suffix.lower() != ".zip":
        return None
    try:
        with zipfile.ZipFile(zpath) as zf:
            candidates = [
                n
                for n in sorted(zf.namelist())
                if not n.endswith("/")
                and n.lower().endswith((".jpg", ".jpeg", ".png", ".webp"))
                and ("thumb" in n.lower() or "preview" in n.lower())
            ]
            if not candidates:
                return None
            data = zf.read(candidates[0])
        with Image.open(io.BytesIO(data)) as im:
            im.load()
            out_img = _pad_preview_image(im, THUMB_SIZE)
        out_img.save(out_path, format="JPEG", quality=JPEG_QUALITY, optimize=True)
        return "archive_preview"
    except Exception:
        return None


def _process_one(
    asset: dict[str, Any],
    repo_root: Path,
    thumbs_dir: Path,
    force: bool,
) -> tuple[str, str | None, str]:
    aid = asset["id"]
    kind = asset["kind"]
    out_name = f"{aid}.jpg"
    out_path = thumbs_dir / out_name

    if out_path.is_file() and not force:
        return aid, out_name, "cached"

    source_kind: str | None = None
    try:
        if kind == "pbr_material":
            source_kind = _render_pbr_thumbnail(asset, repo_root, out_path)
        elif kind == "hdri":
            source_kind = _render_hdri_thumbnail(asset, repo_root, out_path)
        elif kind == "archive":
            source_kind = _render_archive_preview(asset, repo_root, out_path)
        elif kind in ("model_3d", "vdb_volume"):
            source_kind = _render_bundled_preview(asset, repo_root, out_path)
    except Exception:
        source_kind = None

    if source_kind and out_path.is_file():
        return aid, out_name, source_kind
    if kind == "model_3d":
        return aid, None, "pending_3d"
    return aid, None, "none"


def generate_thumbnails(
    repo_root: Path = REPO_ROOT,
    hub_dir: Path = ASSET_HUB_DIR,
    force: bool = False,
    only_kinds: set[str] | None = None,
    workers: int = 6,
) -> dict[str, Any]:
    """Generate thumbnails for catalog entries and update catalog.json thumbnail references."""
    ensure_hub_dirs(hub_dir)
    catalog_path = hub_dir / "catalog.json"
    if not catalog_path.is_file():
        from sim.tools.asset_hub.indexer import build_catalog

        catalog = build_catalog(repo_root=repo_root, hub_dir=hub_dir)
    else:
        catalog = json.loads(catalog_path.read_text(encoding="utf-8"))

    thumbs_dir = hub_dir / "thumbnails"
    assets: list[dict[str, Any]] = catalog.get("assets") or []
    targets = [a for a in assets if not only_kinds or a.get("kind") in only_kinds]

    results: dict[str, tuple[str | None, str]] = {}
    max_workers = max(1, min(workers, len(targets) or 1))
    with ThreadPoolExecutor(max_workers=max_workers) as pool:
        futs = [pool.submit(_process_one, a, repo_root, thumbs_dir, force) for a in targets]
        for fut in as_completed(futs):
            aid, thumb_name, status = fut.result()
            results[aid] = (thumb_name, status)

    counts: dict[str, int] = {}
    for a in assets:
        aid = a["id"]
        if aid in results:
            thumb_name, status = results[aid]
            a["thumbnail"] = thumb_name
            a["thumb_source"] = status
            counts[status] = counts.get(status, 0) + 1
        else:
            existing = thumbs_dir / f"{aid}.jpg"
            a["thumbnail"] = existing.name if existing.is_file() else None

    ready = sum(1 for a in assets if a.get("thumbnail"))
    if isinstance(catalog.get("summary"), dict):
        catalog["summary"]["thumbnails_ready"] = ready

    catalog_path.write_text(json.dumps(catalog, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return {
        "total_assets": len(assets),
        "processed": len(targets),
        "thumbnails_ready": ready,
        "by_status": counts,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Generate thumbnails for LingTu Asset Hub.")
    ap.add_argument("--force", action="store_true", help="Regenerate thumbnails even if already present.")
    ap.add_argument(
        "--only-kind",
        action="append",
        choices=("model_3d", "pbr_material", "hdri", "vdb_volume", "archive"),
        help="Restrict thumbnail generation to one or more asset kinds.",
    )
    ap.add_argument("--workers", type=int, default=6, help="Parallel worker threads.")
    args = ap.parse_args(argv)

    stats = generate_thumbnails(
        force=args.force,
        only_kinds=set(args.only_kind) if args.only_kind else None,
        workers=args.workers,
    )
    print(
        f"[asset_hub.thumbnails] Ready: {stats['thumbnails_ready']}/{stats['total_assets']} "
        f"| Breakdown: {json.dumps(stats['by_status'], ensure_ascii=False)}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

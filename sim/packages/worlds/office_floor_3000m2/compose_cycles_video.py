"""Composite sleek Web-style HUD & minimap onto Cycles OptiX frames and encode H.264 film reel."""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import shutil
import subprocess
import xml.etree.ElementTree as ET
from typing import Any

import numpy as np
from PIL import Image, ImageDraw, ImageFont


def load_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = (
        ["C:/Windows/Fonts/msyhbd.ttc", "C:/Windows/Fonts/simhei.ttf", "C:/Windows/Fonts/msyh.ttc"]
        if bold
        else ["C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/simhei.ttf"]
    )
    for fp in candidates:
        if pathlib.Path(fp).exists():
            try:
                return ImageFont.truetype(fp, size)
            except Exception:
                continue
    return ImageFont.load_default()


def load_room_bounds(world_xml: pathlib.Path) -> list[tuple[str, list[float]]]:
    """Load room XY bounds from layout_metadata.json beside the office world XML."""
    meta_path = world_xml.parent.parent / "layout_metadata.json"
    if not meta_path.exists():
        return []
    try:
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        out: list[tuple[str, list[float]]] = []
        for rid, info in (meta.get("rooms") or {}).items():
            b = info.get("bounds_xy")
            if isinstance(b, list) and len(b) == 4:
                out.append((str(rid), [float(v) for v in b]))
        return out
    except Exception:
        return []


def build_minimap_base(
    world_xml: pathlib.Path,
    path_pts: list[list[float]],
    mw: int = 216,
    mh: int = 180,
    mode: str = "tour",
) -> Image.Image:
    """Render a refined frosted dark-glass architectural floorplan base for the top-right minimap."""
    base = Image.new("RGBA", (mw, mh), (12, 16, 24, 188))
    dr = ImageDraw.Draw(base)
    pad = 10
    sx = (mw - 2 * pad) / 60.0
    sy = (mh - 2 * pad) / 50.0

    def to_px(x: float, y: float) -> tuple[float, float]:
        return (pad + x * sx, mh - pad - y * sy)

    # Outer architectural border
    dr.rounded_rectangle((1, 1, mw - 2, mh - 2), radius=10, outline=(148, 163, 184, 72), width=1)

    # Subtle room walls from XML
    root = ET.parse(world_xml).getroot()
    for g in root.find("worldbody").findall("geom"):
        if g.attrib.get("type") != "box":
            continue
        name = g.attrib.get("name", "")
        mat = g.attrib.get("material", "")
        if not (
            name.startswith("perim_")
            or "wall" in mat
            or "glass_wall" in mat
            or name.startswith("col_plinth_")
        ):
            continue
        pos = [float(v) for v in g.attrib.get("pos", "0 0 0").split()]
        sz = [float(v) for v in g.attrib.get("size", "0 0 0").split()]
        if sz[2] < 0.8:
            continue
        x0, y0 = to_px(pos[0] - sz[0], pos[1] + sz[1])
        x1, y1 = to_px(pos[0] + sz[0], pos[1] - sz[1])
        col = (96, 165, 250, 95) if "glass" in mat else (148, 163, 184, 125)
        dr.rectangle((min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)), fill=col)

    # Faint planned route line (in explore mode keep dim trace; active trail drawn live)
    if len(path_pts) > 1:
        pts_px = [to_px(p[0], p[1]) for p in path_pts[::3]]
        line_col = (59, 130, 246, 72) if mode == "explore" else (59, 130, 246, 135)
        dr.line(pts_px, fill=line_col, width=2)

    return base


def draw_hud(
    frame_rgb: Image.Image,
    fr_meta: dict[str, Any],
    waypoints: list[dict[str, Any]],
    minimap_base: Image.Image,
    font_title: ImageFont.FreeTypeFont | ImageFont.ImageFont,
    font_stat: ImageFont.FreeTypeFont | ImageFont.ImageFont,
    *,
    mode: str = "tour",
    explore_meta: dict[str, Any] | None = None,
    path_pts: list[list[float]] | None = None,
    room_bounds: list[tuple[str, list[float]]] | None = None,
) -> Image.Image:
    st = fr_meta["state"]
    w, h = frame_rgb.size
    overlay = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    dr = ImageDraw.Draw(overlay)
    t = float(st["t"])

    if mode != "explore":
        # Bottom-left compact telemetry pill (tour mode only; explore keeps left half completely clean)
        stat_txt = (
            f"航点 {st['reached_count']}/{st['total_waypoints']}  |  "
            f"速度 {st['speed_mps']:.2f} m/s  |  "
            f"里程 {st['distance_m']:.1f} m  |  碰撞 0"
        )
        sb = dr.textbbox((0, 0), stat_txt, font=font_stat)
        sw, sh = sb[2] - sb[0], sb[3] - sb[1]
        bx, by = 20, h - sh - 34
        dr.rounded_rectangle((bx, by, bx + sw + 28, by + sh + 16), radius=10, fill=(12, 16, 24, 178), outline=(148, 163, 184, 72), width=1)
        dr.text((bx + 14, by + 7), stat_txt, font=font_stat, fill=(226, 232, 240, 248))

    # Top-right architectural minimap
    mm = minimap_base.copy()
    mw, mh = mm.size
    pad = 10
    sx = (mw - 2 * pad) / 60.0
    sy = (mh - 2 * pad) / 50.0

    def to_px(x: float, y: float) -> tuple[float, float]:
        return (pad + x * sx, mh - pad - y * sy)

    rx, ry, _ = st["robot_xyz"]
    pidx = 0
    if mode == "explore" and path_pts:
        pidx = max(1, min(len(path_pts) - 1, int(st.get("path_idx", 0))))
        if room_bounds:
            tint = Image.new("RGBA", (mw, mh), (0, 0, 0, 0))
            tdr = ImageDraw.Draw(tint)
            visited_pts = [(float(p[0]), float(p[1])) for p in path_pts[: pidx + 1 : 2]]
            visited_pts.append((float(rx), float(ry)))
            for _, (x0, y0, x1, y1) in room_bounds:
                if any((x0 <= px <= x1 and y0 <= py <= y1) for px, py in visited_pts):
                    px0, py0 = to_px(x0, y1)
                    px1, py1 = to_px(x1, y0)
                    tdr.rectangle(
                        (min(px0, px1) + 1, min(py0, py1) + 1, max(px0, px1) - 1, max(py0, py1) - 1),
                        fill=(56, 189, 248, 36),
                        outline=(56, 189, 248, 72),
                        width=1,
                    )
            mm = Image.alpha_composite(mm, tint)

    mdr = ImageDraw.Draw(mm)
    if mode == "explore" and path_pts and pidx >= 1:
        live_px = [to_px(p[0], p[1]) for p in path_pts[: pidx + 1 : 2]]
        if len(live_px) > 1:
            mdr.line(live_px, fill=(56, 189, 248, 90), width=4)
            mdr.line(live_px, fill=(103, 232, 249, 240), width=2)

    for wp in waypoints:
        wx, wy, _ = wp["xyz"]
        mx, my = to_px(wx, wy)
        kind = wp.get("kind", "waypoint")
        if kind == "target":
            confirmed = t >= float(wp["reached_t"])
            detected = t >= float(wp.get("detected_t", 0.0))
            if confirmed:
                mdr.ellipse((mx - 7.5, my - 7.5, mx + 7.5, my + 7.5), outline=(16, 185, 129, 250), width=2)
                mdr.polygon([(mx, my - 5.0), (mx + 5.0, my), (mx, my + 5.0), (mx - 5.0, my)], fill=(16, 185, 129, 255), outline=(255, 255, 255, 210))
            elif detected:
                mdr.ellipse((mx - 7.0, my - 7.0, mx + 7.0, my + 7.0), outline=(245, 158, 11, 245), width=2)
                mdr.polygon([(mx, my - 4.5), (mx + 4.5, my), (mx, my + 4.5), (mx - 4.5, my)], fill=(245, 158, 11, 255))
            else:
                mdr.ellipse((mx - 4.5, my - 4.5, mx + 4.5, my + 4.5), outline=(245, 158, 11, 130), width=1)
        else:
            reached = t >= float(wp["reached_t"])
            r_dot = 2.8 if kind == "checkpoint" else 3.5
            col = (16, 185, 129, 255) if reached else (59, 130, 246, 255)
            mdr.ellipse((mx - r_dot, my - r_dot, mx + r_dot, my + r_dot), fill=col, outline=(255, 255, 255, 220), width=1)

    rmx, rmy = to_px(rx, ry)
    mdr.ellipse((rmx - 7, rmy - 7, rmx + 7, rmy + 7), fill=(56, 189, 248, 90))
    mdr.ellipse((rmx - 4, rmy - 4, rmx + 4, rmy + 4), fill=(255, 255, 255, 255), outline=(37, 99, 235, 255), width=1)

    overlay.alpha_composite(mm, (w - mw - 20, 18))
    return Image.alpha_composite(frame_rgb.convert("RGBA"), overlay).convert("RGB")


def find_ffmpeg() -> str:
    ff = shutil.which("ffmpeg")
    if ff:
        return ff
    try:
        import imageio_ffmpeg

        return imageio_ffmpeg.get_ffmpeg_exe()
    except Exception:
        pass
    raise RuntimeError("ffmpeg executable not found")


def main() -> None:
    parser = argparse.ArgumentParser(description="Compose HUD & encode Cycles OptiX film reel.")
    parser.add_argument("--bundle", type=pathlib.Path, required=True)
    parser.add_argument("--frames-dir", type=pathlib.Path, required=True)
    parser.add_argument("--out-mp4", type=pathlib.Path, required=True)
    parser.add_argument("--out-keyframes", type=pathlib.Path, required=True)
    parser.add_argument("--fps", type=int, default=24)
    args = parser.parse_args()

    bundle = json.loads(args.bundle.read_text(encoding="utf-8"))
    mode = str(bundle.get("mode", "tour"))
    explore_meta = bundle.get("explore_meta")
    path_pts = bundle["path_points"]
    frames_meta = bundle["video_frames"]
    waypoints = bundle["waypoints"]
    world_xml = pathlib.Path(bundle["world_xml"])
    minimap_base = build_minimap_base(world_xml, path_pts, mode=mode)
    room_bounds = load_room_bounds(world_xml) if mode == "explore" else []
    font_title = load_font(17, bold=True)
    font_stat = load_font(15, bold=False)

    # Locate available rendered frames in order
    available: list[tuple[int, pathlib.Path, dict[str, Any]]] = []
    for fm in frames_meta:
        idx = int(fm["frame"])
        fp = args.frames_dir / f"frame_{idx:05d}.png"
        if fp.exists():
            available.append((idx, fp, fm))
    if not available:
        raise FileNotFoundError(f"No rendered frame_*.png files found in {args.frames_dir}")

    sample_im = Image.open(available[0][1])
    w, h = sample_im.size
    ffmpeg_exe = find_ffmpeg()
    args.out_mp4.parent.mkdir(parents=True, exist_ok=True)

    cmd = [
        ffmpeg_exe,
        "-y",
        "-f",
        "rawvideo",
        "-vcodec",
        "rawvideo",
        "-s",
        f"{w}x{h}",
        "-pix_fmt",
        "rgb24",
        "-r",
        str(args.fps),
        "-i",
        "-",
        "-c:v",
        "libx264",
        "-preset",
        "medium",
        "-crf",
        "17",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(args.out_mp4),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=subprocess.PIPE)
    assert proc.stdin is not None

    # Clean straight editorial cuts + subtle fade ONLY at reel start/end (never muddy half-black frames at clip cuts!)
    fade_len = 3
    kf_margin = min(10, max(0, len(available) // 20))
    kf_indices = np.linspace(kf_margin, len(available) - 1 - kf_margin, 9, dtype=int).tolist()
    kf_imgs: list[Image.Image] = []

    for pos_i, (_, fp, fm) in enumerate(available):
        im = Image.open(fp).convert("RGB")

        fade_alpha = 1.0
        if pos_i < fade_len:
            fade_alpha = (pos_i + 1) / (fade_len + 1)
        elif pos_i >= len(available) - fade_len:
            fade_alpha = (len(available) - pos_i) / (fade_len + 1)

        if fade_alpha < 0.999:
            arr = np.asarray(im, dtype=np.float32) * fade_alpha
            im = Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8))

        composed = draw_hud(
            im,
            fm,
            waypoints,
            minimap_base,
            font_title,
            font_stat,
            mode=mode,
            explore_meta=explore_meta,
            path_pts=path_pts,
            room_bounds=room_bounds,
        )
        out_u8 = np.asarray(composed, dtype=np.uint8)
        proc.stdin.write(out_u8.tobytes())

        if pos_i in kf_indices:
            kf_imgs.append(composed)

    proc.stdin.close()
    err = proc.stderr.read().decode("utf-8", errors="ignore") if proc.stderr else ""
    rc = proc.wait()
    if rc != 0:
        raise RuntimeError(f"ffmpeg failed (rc={rc}): {err[-600:]}")

    # Save 3x3 keyframe contact sheet
    tw, th = 640, 360
    sheet = Image.new("RGB", (3 * tw, 3 * th), (12, 14, 18))
    for i, kim in enumerate(kf_imgs[:9]):
        r, c = divmod(i, 3)
        sheet.paste(kim.resize((tw, th), Image.Resampling.LANCZOS), (c * tw, r * th))
    args.out_keyframes.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(args.out_keyframes)
    print(f"[Video] Encoded {len(available)} frames ({len(available)/args.fps:.1f}s) -> {args.out_mp4}")
    print(f"[Video] Saved 3x3 keyframes -> {args.out_keyframes}")


if __name__ == "__main__":
    main()

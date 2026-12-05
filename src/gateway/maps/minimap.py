"""Lightweight 2D top-down minimap rasterizer for mobile/App clients.

Projects saved 3D map point clouds into a compact top-down RGBA PNG with exact
world-to-pixel transform metadata so handheld and mobile apps can render a map
and support tap-to-navigate without downloading or decoding multi-MB 3D PCDs.

Pure Python stdlib (no PIL/OpenCV/NumPy runtime requirement).
"""

from __future__ import annotations

import base64
import math
import struct
import threading
import zlib
from collections import OrderedDict
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from typing import Any

DEFAULT_MINIMAP_RESOLUTION_M = 0.10
MIN_MINIMAP_RESOLUTION_M = 0.05
MAX_MINIMAP_RESOLUTION_M = 0.50

DEFAULT_MINIMAP_MAX_DIM = 512
MIN_MINIMAP_MAX_DIM = 64
MAX_MINIMAP_MAX_DIM = 1024

DEFAULT_OBSTACLE_MIN_HEIGHT_ABOVE_FLOOR_M = 0.22
DEFAULT_OBSTACLE_MAX_HEIGHT_ABOVE_FLOOR_M = 1.80
DEFAULT_GROUND_MAX_HEIGHT_ABOVE_FLOOR_M = 0.18
DEFAULT_GROUND_MIN_HEIGHT_BELOW_FLOOR_M = 0.20

MINIMAP_COORDINATE_CONVENTION = "x_right_y_up_top_left_pixel"

# Dark HUD palette (RGBA) tuned for mobile/handheld legibility.
_COLOR_BG = (15, 23, 42, 255)  # #0F172A unobserved background
_COLOR_GROUND = (35, 49, 71, 255)  # #233147 walkable floor
_COLOR_GROUND_DENSE = (47, 65, 92, 255)  # #2F415C denser floor hits
_COLOR_WALL_HALO = (94, 114, 140, 255)  # #5E728C 1px edge halo on empty bg
_COLOR_OBSTACLE = (214, 226, 240, 255)  # #D6E2F0 wall / obstacle
_COLOR_OBSTACLE_DENSE = (248, 250, 252, 255)  # #F8FAFC high-density wall

_PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"
_CACHE_MAX_ENTRIES = 16
_CACHE_LOCK = threading.RLock()
_MINIMAP_CACHE: OrderedDict[tuple[Any, ...], RenderedMinimap] = OrderedDict()


@dataclass(frozen=True)
class RenderedMinimap:
    """Rendered 2D minimap PNG and exact world/pixel coordinate transform."""

    png_bytes: bytes
    width: int
    height: int
    resolution_m: float
    origin_x: float
    origin_y: float
    bounds: dict[str, list[float]]
    floor_z: float
    obstacle_z_min: float
    obstacle_z_max: float
    rendered_points: int

    def metadata(
        self,
        *,
        map_id: str,
        content_epoch: int,
        frame_id: str,
        point_count: int,
    ) -> dict[str, Any]:
        """Return JSON-serializable transform and map identity metadata."""
        return {
            "schema_version": 1,
            "map_id": map_id,
            "content_epoch": int(content_epoch),
            "frame_id": frame_id,
            "width": self.width,
            "height": self.height,
            "resolution_m": round(self.resolution_m, 6),
            "origin_x": round(self.origin_x, 6),
            "origin_y": round(self.origin_y, 6),
            "bounds": self.bounds,
            "floor_z": round(self.floor_z, 4),
            "obstacle_z_min": round(self.obstacle_z_min, 4),
            "obstacle_z_max": round(self.obstacle_z_max, 4),
            "point_count": int(point_count),
            "rendered_points": self.rendered_points,
            "coordinate_convention": MINIMAP_COORDINATE_CONVENTION,
            "mime_type": "image/png",
        }

    def json_payload(
        self,
        *,
        map_id: str,
        content_epoch: int,
        frame_id: str,
        point_count: int,
        ts: float,
    ) -> dict[str, Any]:
        """Return full JSON response including base64-encoded PNG image."""
        meta = self.metadata(
            map_id=map_id,
            content_epoch=content_epoch,
            frame_id=frame_id,
            point_count=point_count,
        )
        return {
            "ok": True,
            **meta,
            "image_png_b64": base64.b64encode(self.png_bytes).decode("ascii"),
            "ts": ts,
        }


def clear_minimap_cache() -> None:
    """Clear the rendered minimap LRU cache (primarily for tests)."""
    with _CACHE_LOCK:
        _MINIMAP_CACHE.clear()


def _png_chunk(chunk_type: bytes, data: bytes) -> bytes:
    crc = zlib.crc32(chunk_type)
    crc = zlib.crc32(data, crc) & 0xFFFFFFFF
    return struct.pack(">I", len(data)) + chunk_type + data + struct.pack(">I", crc)


def encode_rgba_png(width: int, height: int, rgba_pixels: bytearray | bytes) -> bytes:
    """Encode raw top-down RGBA bytes (length = width * height * 4) as a PNG."""
    if width <= 0 or height <= 0:
        raise ValueError("PNG dimensions must be positive")
    row_bytes = width * 4
    expected = row_bytes * height
    if len(rgba_pixels) != expected:
        raise ValueError(f"Expected {expected} RGBA bytes, got {len(rgba_pixels)}")

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0)

    # Prepend filter type 0 (None) to each scanline.
    raw = bytearray((row_bytes + 1) * height)
    src_offset = 0
    dst_offset = 0
    for _ in range(height):
        raw[dst_offset] = 0
        dst_offset += 1
        raw[dst_offset : dst_offset + row_bytes] = rgba_pixels[src_offset : src_offset + row_bytes]
        src_offset += row_bytes
        dst_offset += row_bytes

    compressed = zlib.compress(bytes(raw), level=6)
    return (
        _PNG_SIGNATURE
        + _png_chunk(b"IHDR", ihdr)
        + _png_chunk(b"IDAT", compressed)
        + _png_chunk(b"IEND", b"")
    )


def world_to_pixel(
    x: float,
    y: float,
    *,
    origin_x: float,
    origin_y: float,
    resolution_m: float,
    width: int,
    height: int,
) -> tuple[int, int]:
    """Project map-frame (x, y) meters into top-left image pixel (px, py)."""
    px = int(math.floor((x - origin_x) / resolution_m))
    row_from_bottom = int(math.floor((y - origin_y) / resolution_m))
    py = height - 1 - row_from_bottom
    px = max(0, min(width - 1, px))
    py = max(0, min(height - 1, py))
    return px, py


def pixel_to_world(
    px: float,
    py: float,
    *,
    origin_x: float,
    origin_y: float,
    resolution_m: float,
    height: int,
) -> tuple[float, float]:
    """Map a top-left image pixel center (px, py) back to map-frame (x, y) meters."""
    world_x = origin_x + (px + 0.5) * resolution_m
    world_y = origin_y + (height - 1 - py + 0.5) * resolution_m
    return world_x, world_y


def _estimate_floor_z(zs: Sequence[float]) -> float:
    if not zs:
        return 0.0
    ordered = sorted(zs)
    idx = min(len(ordered) - 1, max(0, int(len(ordered) * 0.10)))
    return float(ordered[idx])


def _extract_finite_points(points: Iterable[Any]) -> list[tuple[float, float, float]]:
    valid: list[tuple[float, float, float]] = []
    for item in points:
        if not isinstance(item, (list, tuple)) or len(item) < 3:
            continue
        try:
            x = float(item[0])
            y = float(item[1])
            z = float(item[2])
        except (TypeError, ValueError):
            continue
        if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
            valid.append((x, y, z))
    return valid


def render_minimap(
    points: Iterable[Any],
    *,
    resolution_m: float = DEFAULT_MINIMAP_RESOLUTION_M,
    max_dim: int = DEFAULT_MINIMAP_MAX_DIM,
    z_min: float | None = None,
    z_max: float | None = None,
) -> RenderedMinimap:
    """Rasterize 3D map points into a 2D top-down RGBA PNG + coordinate transform."""
    req_res = max(MIN_MINIMAP_RESOLUTION_M, min(MAX_MINIMAP_RESOLUTION_M, float(resolution_m)))
    req_max_dim = max(MIN_MINIMAP_MAX_DIM, min(MAX_MINIMAP_MAX_DIM, int(max_dim)))

    valid = _extract_finite_points(points)
    if not valid:
        # Return a valid empty canvas with a 10m x 10m centered coordinate frame.
        width = min(req_max_dim, 64)
        height = min(req_max_dim, 64)
        eff_res = 10.0 / float(width)
        origin_x = -5.0
        origin_y = -5.0
        buf = bytearray(_COLOR_BG) * (width * height)
        return RenderedMinimap(
            png_bytes=encode_rgba_png(width, height, buf),
            width=width,
            height=height,
            resolution_m=eff_res,
            origin_x=origin_x,
            origin_y=origin_y,
            bounds={"min": [origin_x, origin_y, 0.0], "max": [origin_x + width * eff_res, origin_y + height * eff_res, 0.0]},
            floor_z=0.0,
            obstacle_z_min=z_min if z_min is not None else DEFAULT_OBSTACLE_MIN_HEIGHT_ABOVE_FLOOR_M,
            obstacle_z_max=z_max if z_max is not None else DEFAULT_OBSTACLE_MAX_HEIGHT_ABOVE_FLOOR_M,
            rendered_points=0,
        )

    xs = [p[0] for p in valid]
    ys = [p[1] for p in valid]
    zs = [p[2] for p in valid]

    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    min_z, max_z = min(zs), max(zs)
    floor_z = _estimate_floor_z(zs)

    obs_z_min = float(z_min) if z_min is not None else (floor_z + DEFAULT_OBSTACLE_MIN_HEIGHT_ABOVE_FLOOR_M)
    obs_z_max = float(z_max) if z_max is not None else (floor_z + DEFAULT_OBSTACLE_MAX_HEIGHT_ABOVE_FLOOR_M)
    ground_z_min = floor_z - DEFAULT_GROUND_MIN_HEIGHT_BELOW_FLOOR_M
    ground_z_max = min(obs_z_min, floor_z + DEFAULT_GROUND_MAX_HEIGHT_ABOVE_FLOOR_M)

    pad_m = max(0.5, req_res * 4.0)
    span_x = max(req_res * 4.0, (max_x - min_x) + 2.0 * pad_m)
    span_y = max(req_res * 4.0, (max_y - min_y) + 2.0 * pad_m)

    eff_res = max(req_res, span_x / float(req_max_dim), span_y / float(req_max_dim))
    width = max(1, min(req_max_dim, int(math.ceil(span_x / eff_res))))
    height = max(1, min(req_max_dim, int(math.ceil(span_y / eff_res))))

    origin_x = min_x - pad_m
    origin_y = min_y - pad_m

    cell_count = width * height
    ground_hits = bytearray(cell_count)
    obstacle_hits = bytearray(cell_count)
    inv_res = 1.0 / eff_res
    max_px = width - 1
    max_py = height - 1

    rendered_points = 0
    for x, y, z in valid:
        px = int(math.floor((x - origin_x) * inv_res))
        py = max_py - int(math.floor((y - origin_y) * inv_res))
        if px < 0:
            px = 0
        elif px > max_px:
            px = max_px
        if py < 0:
            py = 0
        elif py > max_py:
            py = max_py
        idx = py * width + px

        if obs_z_min <= z <= obs_z_max:
            if obstacle_hits[idx] < 255:
                obstacle_hits[idx] += 1
            rendered_points += 1
        elif ground_z_min <= z <= ground_z_max:
            if ground_hits[idx] < 255:
                ground_hits[idx] += 1
            rendered_points += 1

    # Fallback: if a sparse synthetic map had all points on a single flat plane
    # outside the obstacle band (e.g. z=0 only), keep ground pixels visible; if
    # points existed exclusively above obs_z_max, project them as obstacles so the
    # minimap is never misleadingly blank.
    if rendered_points == 0:
        for x, y, _z in valid:
            px, py = world_to_pixel(
                x, y,
                origin_x=origin_x,
                origin_y=origin_y,
                resolution_m=eff_res,
                width=width,
                height=height,
            )
            idx = py * width + px
            if obstacle_hits[idx] < 255:
                obstacle_hits[idx] += 1
            rendered_points += 1

    # Paint RGBA buffer.
    buf = bytearray(_COLOR_BG) * cell_count
    for idx in range(cell_count):
        obs = obstacle_hits[idx]
        if obs > 0:
            color = _COLOR_OBSTACLE_DENSE if obs >= 3 else _COLOR_OBSTACLE
            off = idx * 4
            buf[off : off + 4] = bytes(color)
        else:
            gnd = ground_hits[idx]
            if gnd > 0:
                color = _COLOR_GROUND_DENSE if gnd >= 3 else _COLOR_GROUND
                off = idx * 4
                buf[off : off + 4] = bytes(color)

    # Subtle 1px halo around obstacle pixels on unobserved background for readability
    # when downscaled on small mobile screens.
    halo_bytes = bytes(_COLOR_WALL_HALO)
    for py in range(height):
        row_off = py * width
        for px in range(width):
            idx = row_off + px
            if obstacle_hits[idx] == 0:
                continue
            for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                ny = py + dy
                nx = px + dx
                if 0 <= ny < height and 0 <= nx < width:
                    nidx = ny * width + nx
                    if obstacle_hits[nidx] == 0 and ground_hits[nidx] == 0:
                        noff = nidx * 4
                        buf[noff : noff + 4] = halo_bytes

    png_bytes = encode_rgba_png(width, height, buf)
    return RenderedMinimap(
        png_bytes=png_bytes,
        width=width,
        height=height,
        resolution_m=eff_res,
        origin_x=origin_x,
        origin_y=origin_y,
        bounds={
            "min": [round(min_x, 4), round(min_y, 4), round(min_z, 4)],
            "max": [round(max_x, 4), round(max_y, 4), round(max_z, 4)],
        },
        floor_z=floor_z,
        obstacle_z_min=obs_z_min,
        obstacle_z_max=obs_z_max,
        rendered_points=rendered_points,
    )


def render_minimap_cached(
    *,
    map_id: str,
    content_epoch: int,
    points: Iterable[Any],
    resolution_m: float = DEFAULT_MINIMAP_RESOLUTION_M,
    max_dim: int = DEFAULT_MINIMAP_MAX_DIM,
    z_min: float | None = None,
    z_max: float | None = None,
) -> RenderedMinimap:
    """Return cached rendered minimap for an immutable (map_id, content_epoch, params) key."""
    key = (
        str(map_id),
        int(content_epoch),
        round(float(resolution_m), 4),
        int(max_dim),
        None if z_min is None else round(float(z_min), 4),
        None if z_max is None else round(float(z_max), 4),
    )
    with _CACHE_LOCK:
        cached = _MINIMAP_CACHE.get(key)
        if cached is not None:
            _MINIMAP_CACHE.move_to_end(key)
            return cached

    rendered = render_minimap(
        points,
        resolution_m=resolution_m,
        max_dim=max_dim,
        z_min=z_min,
        z_max=z_max,
    )
    with _CACHE_LOCK:
        _MINIMAP_CACHE[key] = rendered
        _MINIMAP_CACHE.move_to_end(key)
        while len(_MINIMAP_CACHE) > _CACHE_MAX_ENTRIES:
            _MINIMAP_CACHE.popitem(last=False)
    return rendered

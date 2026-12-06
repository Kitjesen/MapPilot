"""Spatial chunk reading, scene asset streaming, and preview artifact helpers."""

from __future__ import annotations

import asyncio
import json
import logging
import math
import os
import re
import stat
import struct
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Literal
from urllib.parse import quote

from fastapi import HTTPException, Query
from fastapi.responses import JSONResponse, Response, StreamingResponse

from gateway.maps.minimap import (
    DEFAULT_MINIMAP_MAX_DIM,
    DEFAULT_MINIMAP_RESOLUTION_M,
    MAX_MINIMAP_MAX_DIM,
    MAX_MINIMAP_RESOLUTION_M,
    MIN_MINIMAP_MAX_DIM,
    MIN_MINIMAP_RESOLUTION_M,
    render_minimap_cached,
)
from gateway.maps.status import EnvironmentMapFeedback
from gateway.maps.transport import (
    active_map,
    mapd_request,
    open_artifact,
    open_save_source,
    safe_map_name,
    voxel_edit_center,
)
from gateway.navigation.commands import navigation_commands
from gateway.schemas import (
    GatewayErrorResponse,
    MapLifecycleResponse,
    MapListResponse,
    MapPointsResponse,
    MapPreviewResponse,
    MapRenameRequest,
    MapReoptimizeRequest,
    MapSaveOperationResponse,
    MapSaveRequest,
    NoGoRequest,
    PlanPreviewRequest,
)
from gateway.services.control.control_commands import ControlCommandService
from gateway.services.exploration.exploration import (
    ExplorationRunError,
    exploration_map_save_readiness,
    product_control_owns_explore,
)
from gateway.services.exploration.global_mapping import global_mapping_frame, global_mapping_points
from gateway.services.runtime.native_status import read_navigation_status, read_traversability_status
from runtime.endpoints.map_paths import map_import_root, nav_map_root, resolve_exchange_path
from runtime.endpoints.mapd import ArtifactHandle, MapClientError
from runtime.runtime_policy import backend_capability_defaults
from runtime.tf.frames import normalize_frame_id
from runtime.utils.sanitize import sanitize_dict

logger = logging.getLogger("gateway.maps.routes")


def _pkg() -> Any:
    return sys.modules[__package__]

from .operations import public_map_name_error

_CHUNK_MANIFEST_MAGIC = b"LTCHNK01"
_CHUNK_MANIFEST_HEADER = struct.Struct("<8sIIQqQ7fI")
_CHUNK_MANIFEST_TILE = struct.Struct("<iiII")
_CHUNK_POINT = struct.Struct("<4f")


def _read_spatial_map_chunks(
    name: str,
    *,
    center_x: float,
    center_y: float,
    radius_m: float,
    max_points: int,
    binary: bool,
) -> tuple[bytes | list[list[float]], dict[str, Any]]:
    """Read local point-cloud tiles from `<map_dir>/.chunks/` without loading map.pcd."""

    import numpy as np

    chunks_dir = _pkg().nav_map_root() / name / ".chunks"
    manifest_path = chunks_dir / "manifest.bin"
    if not manifest_path.is_file():
        raise FileNotFoundError("chunks_not_available")

    raw_manifest = manifest_path.read_bytes()
    if len(raw_manifest) < _CHUNK_MANIFEST_HEADER.size:
        raise ValueError("invalid_chunk_manifest")
    (
        magic,
        version,
        tile_count,
        _pcd_size,
        _pcd_mtime,
        total_points,
        chunk_size_m,
        min_x,
        min_y,
        min_z,
        max_x,
        max_y,
        max_z,
        _reserved,
    ) = _CHUNK_MANIFEST_HEADER.unpack_from(raw_manifest, 0)
    if magic != _CHUNK_MANIFEST_MAGIC or version != 1 or chunk_size_m <= 0.0:
        raise ValueError("invalid_chunk_manifest")

    min_cx = math.floor((center_x - radius_m) / chunk_size_m)
    max_cx = math.floor((center_x + radius_m) / chunk_size_m)
    min_cy = math.floor((center_y - radius_m) / chunk_size_m)
    max_cy = math.floor((center_y + radius_m) / chunk_size_m)

    matching_tiles: list[tuple[int, int]] = []
    offset = _CHUNK_MANIFEST_HEADER.size
    for _ in range(tile_count):
        if offset + _CHUNK_MANIFEST_TILE.size > len(raw_manifest):
            break
        cx, cy, point_count, _ = _CHUNK_MANIFEST_TILE.unpack_from(raw_manifest, offset)
        offset += _CHUNK_MANIFEST_TILE.size
        if point_count > 0 and min_cx <= cx <= max_cx and min_cy <= cy <= max_cy:
            matching_tiles.append((cx, cy))

    radius_sq = np.float32(radius_m * radius_m)
    cx_f = np.float32(center_x)
    cy_f = np.float32(center_y)
    tile_arrays: list[np.ndarray] = []
    for cx, cy in matching_tiles:
        tile_path = chunks_dir / f"c_{cx}_{cy}.bin"
        if not tile_path.is_file():
            continue
        raw_tile = tile_path.read_bytes()
        n_pts = len(raw_tile) // _CHUNK_POINT.size
        if n_pts == 0:
            continue
        pts = np.frombuffer(raw_tile, dtype="<f4", count=n_pts * 4).reshape(n_pts, 4)
        dx = pts[:, 0] - cx_f
        dy = pts[:, 1] - cy_f
        inside = pts[(dx * dx + dy * dy) <= radius_sq]
        if inside.size:
            tile_arrays.append(inside)

    merged = np.concatenate(tile_arrays, axis=0) if tile_arrays else np.empty((0, 4), dtype="<f4")
    total_in_radius = int(merged.shape[0])
    stride = max(1, math.ceil(total_in_radius / max_points)) if max_points > 0 and total_in_radius > max_points else 1
    if stride > 1:
        merged = merged[::stride]
    if max_points > 0 and merged.shape[0] > max_points:
        merged = merged[:max_points]
    emitted = int(merged.shape[0])
    payload_out: bytes | list[list[float]] = (
        np.ascontiguousarray(merged, dtype="<f4").tobytes()
        if binary
        else np.round(merged[:, :3], 3).tolist()
    )

    meta = {
        "name": name,
        "chunked": True,
        "center": {"x": center_x, "y": center_y},
        "radius_m": radius_m,
        "chunk_size_m": float(chunk_size_m),
        "total_map_points": int(total_points),
        "bounds": {
            "min": [float(min_x), float(min_y), float(min_z)],
            "max": [float(max_x), float(max_y), float(max_z)],
        },
        "tiles_loaded": len(matching_tiles),
        "count": emitted,
        "stride": stride,
    }
    return payload_out, meta


def _open_preview_pcd(name: str, source_artifact: ArtifactHandle) -> ArtifactHandle | None:
    """Open ``<map_dir>/preview.pcd`` while retaining mapd-validated artifact metadata."""
    preview_path = _pkg().nav_map_root() / name / "preview.pcd"
    if preview_path.is_symlink():
        return None
    flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0) | getattr(os, "O_BINARY", 0)
    try:
        descriptor = os.open(preview_path, flags)
    except OSError:
        return None
    try:
        file_stat = os.fstat(descriptor)
        if not stat.S_ISREG(file_stat.st_mode) or file_stat.st_size <= 0:
            os.close(descriptor)
            return None
    except OSError:
        os.close(descriptor)
        return None
    return ArtifactHandle(
        metadata=dict(source_artifact.metadata),
        size_bytes=int(file_stat.st_size),
        media_type=source_artifact.media_type,
        filename="preview.pcd",
        _descriptor=descriptor,
    )


_SCENE_ASSET_FILES = frozenset({"scene.glb", "scene.splat"})


def _resolve_map_dir(name: str) -> Path:
    error = public_map_name_error(name)
    if error is not None:
        raise HTTPException(
            status_code=400,
            detail={"reason_code": "invalid_map_id", "message": "Invalid map ID."},
        )
    root = _pkg().nav_map_root().resolve()
    candidate = root / name
    if candidate.is_symlink():
        raise HTTPException(
            status_code=404,
            detail={"reason_code": "map_not_found", "message": "Map was not found."},
        )
    resolved = candidate.resolve()
    if resolved.parent != root or not resolved.is_dir():
        raise HTTPException(
            status_code=404,
            detail={"reason_code": "map_not_found", "message": "Map was not found."},
        )
    return resolved


def _regular_file_stat(path: Path) -> os.stat_result | None:
    if path.is_symlink():
        return None
    try:
        st = path.stat()
    except OSError:
        return None
    if not stat.S_ISREG(st.st_mode) or st.st_size <= 0:
        return None
    return st


def _read_scene_manifest(map_dir: Path) -> dict[str, Any] | None:
    manifest_path = map_dir / "scene_manifest.json"
    st = _regular_file_stat(manifest_path)
    if st is None or st.st_size > 512 * 1024:
        return None
    try:
        parsed = json.loads(manifest_path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not isinstance(parsed, dict):
        return None
    # Strip any local paths before exposing manifest metadata over HTTP.
    clean: dict[str, Any] = {}
    for key in ("schema_version", "coordinate_frame", "updated_at", "mesh", "splat", "alignment", "bounds"):
        if key in parsed:
            clean[key] = parsed[key]
    return clean


def _describe_map_scene_assets(name: str) -> dict[str, Any]:
    map_dir = _resolve_map_dir(name)
    mesh_stat = _regular_file_stat(map_dir / "scene.glb")
    splat_stat = _regular_file_stat(map_dir / "scene.splat")
    pcd_stat = _regular_file_stat(map_dir / "map.pcd")
    manifest = _read_scene_manifest(map_dir)

    encoded = quote(name, safe="")
    coord_frame = "gltf_yup"
    if isinstance(manifest, dict) and manifest.get("coordinate_frame") in ("gltf_yup", "lingtu_zup"):
        coord_frame = str(manifest["coordinate_frame"])

    return {
        "schema_version": 1,
        "ok": True,
        "name": name,
        "has_mesh": mesh_stat is not None,
        "has_splat": splat_stat is not None,
        "has_pcd": pcd_stat is not None,
        "mesh_url": f"/api/v1/maps/{encoded}/scene.glb?v={mesh_stat.st_mtime_ns}" if mesh_stat is not None else None,
        "splat_url": f"/api/v1/maps/{encoded}/scene.splat?v={splat_stat.st_mtime_ns}" if splat_stat is not None else None,
        "mesh_size_bytes": int(mesh_stat.st_size) if mesh_stat is not None else 0,
        "splat_size_bytes": int(splat_stat.st_size) if splat_stat is not None else 0,
        "coordinate_frame": coord_frame,
        "manifest": manifest,
        "ts": time.time(),
    }


def _stream_map_scene_file(
    name: str,
    filename: str,
    media_type: str,
    *,
    requested_version: str | None = None,
) -> StreamingResponse:
    if filename not in _SCENE_ASSET_FILES:
        raise HTTPException(status_code=404, detail={"reason_code": "asset_not_found"})
    map_dir = _resolve_map_dir(name)
    asset_path = map_dir / filename
    if asset_path.is_symlink():
        raise HTTPException(status_code=404, detail={"reason_code": "asset_not_found"})
    flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0) | getattr(os, "O_BINARY", 0)
    try:
        fd = os.open(asset_path, flags)
    except OSError as exc:
        raise HTTPException(
            status_code=404,
            detail={"reason_code": "asset_not_found", "message": "Scene asset was not found."},
        ) from exc
    try:
        st = os.fstat(fd)
        if not stat.S_ISREG(st.st_mode) or st.st_size <= 0:
            os.close(fd)
            raise HTTPException(
                status_code=404,
                detail={"reason_code": "asset_not_found", "message": "Scene asset was not found."},
            )
    except HTTPException:
        raise
    except OSError as exc:
        os.close(fd)
        raise HTTPException(status_code=500, detail={"reason_code": "asset_unreadable"}) from exc

    version = str(st.st_mtime_ns)
    cache_control = (
        "private, max-age=31536000, immutable"
        if requested_version is not None and requested_version.strip() == version
        else "no-cache"
    )
    headers = {
        "Cache-Control": cache_control,
        "Content-Length": str(int(st.st_size)),
        "X-Lingtu-Scene-Version": version,
    }

    def _iter_fd():
        try:
            with os.fdopen(fd, "rb", closefd=True) as stream:
                while chunk := stream.read(128 * 1024):
                    yield chunk
        except Exception:
            try:
                os.close(fd)
            except OSError:
                pass
            raise

    return StreamingResponse(_iter_fd(), media_type=media_type, headers=headers)


def _build_map_scene_structure(name: str) -> dict[str, Any]:
    map_dir = _resolve_map_dir(name)
    pcd_path = map_dir / "map.pcd"
    if _regular_file_stat(pcd_path) is None:
        raise HTTPException(
            status_code=404,
            detail={"reason_code": "map_pcd_not_found", "message": "Map point cloud was not found."},
        )
    # Lazy import keeps gateway startup free of perception/numpy initialization.
    from perception.reconstruction.structural_mesh import build_structural_glb_from_pcd

    try:
        build_structural_glb_from_pcd(pcd_path, map_dir)
    except ValueError as exc:
        raise HTTPException(
            status_code=422,
            detail={"reason_code": "structure_build_invalid_cloud", "message": str(exc)},
        ) from exc
    except Exception as exc:
        logger.warning("structural scene build failed for map %r: %s", name, exc)
        raise HTTPException(
            status_code=500,
            detail={"reason_code": "structure_build_failed", "message": "Structural model build failed."},
        ) from exc
    return _describe_map_scene_assets(name)


def _artifact_response(
    artifact: ArtifactHandle,
    filename: str,
    *,
    operation_id: str | None = None,
    cache_control: str = "no-store",
) -> StreamingResponse:
    headers = {
        "Cache-Control": cache_control,
        "Content-Length": str(artifact.size_bytes),
        "Content-Disposition": f'attachment; filename="{filename}"',
    }
    if operation_id is not None:
        headers["X-Lingtu-Operation-Id"] = operation_id
    artifact_map_id = artifact.metadata.get("map_id")
    if isinstance(artifact_map_id, str) and artifact_map_id:
        headers["X-Lingtu-Map-Id"] = artifact_map_id
    content_epoch = artifact.metadata.get("content_epoch")
    if isinstance(content_epoch, int) and not isinstance(content_epoch, bool) and content_epoch > 0:
        headers["X-Lingtu-Content-Epoch"] = str(content_epoch)
    frame_id = artifact.metadata.get("frame_id")
    if isinstance(frame_id, str) and frame_id:
        headers["X-Lingtu-Frame-Id"] = frame_id
    try:
        body = artifact.iter_bytes()
    except Exception:
        artifact.close()
        raise
    return StreamingResponse(body, media_type=artifact.media_type, headers=headers)

"""FastAPI route registration for map lifecycle, editing, artifacts, and viewer points."""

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


def _mapd_http_request(gw: Any, cmd: dict[str, Any]) -> dict[str, Any]:
    return _pkg()._mapd_http_request(gw, cmd)

from .artifacts import (
    _SCENE_ASSET_FILES,
    _artifact_response,
    _build_map_scene_structure,
    _describe_map_scene_assets,
    _open_preview_pcd,
    _read_scene_manifest,
    _read_spatial_map_chunks,
    _regular_file_stat,
    _resolve_map_dir,
    _stream_map_scene_file,
)
from .operations import (
    MAP_OPERATION_ID_PATTERN,
    _customer_map_lifecycle_response,
    _external_operation_json_response,
    _external_operation_lifecycle_response,
    _external_operation_service_response,
    _map_lifecycle_response,
    _map_mutation_status_code,
    _sanitize_external_operation_payload,
    _source_edit_error,
    get_operation,
    list_maps,
    map_lifecycle_payload,
    preview_map_edits_request,
    public_map_name_error,
    save_edited_map_as_request,
    save_map,
    set_no_go_request,
)
from .prewarm import _maybe_trigger_save_map_prewarm, _notify_map_save_voice

def _register_save_operation_routes(app, gw, *, profile: str = "full") -> None:
    """Register the public map-save operation API."""

    @app.get(
        "/api/v1/maps/operations",
        summary="List durable map-save operations",
        response_model=MapSaveOperationResponse,
    )
    async def list_map_operations(limit: int = 100):
        resp = await asyncio.to_thread(
            _mapd_http_request,
            gw,
            {"action": "list_save_map_jobs", "limit": max(1, min(limit, 1000))},
        )
        return _external_operation_service_response(
            resp,
            status_code=200 if resp.get("success") is True else 500,
        )
    @app.get(
        "/api/v1/maps/operations/{operation_id}",
        summary="Get a durable map-save operation",
        response_model=MapSaveOperationResponse,
    )
    async def get_map_operation(operation_id: str):
        return await get_operation(gw, operation_id)

    @app.post(
        "/api/v1/maps/operations/{operation_id}/cancel",
        summary="Cancel a durable map-save operation",
        response_model=MapSaveOperationResponse,
    )
    async def cancel_map_operation(operation_id: str):
        if MAP_OPERATION_ID_PATTERN.fullmatch(operation_id) is None:
            return _external_operation_lifecycle_response(
                False,
                status_code=400,
                reason_code="invalid_operation_id",
                message="invalid map operation id",
            )
        resp = await asyncio.to_thread(
            _mapd_http_request,
            gw,
            {"action": "cancel_save_map", "job_id": operation_id},
        )
        accepted = resp.get("accepted") is True
        return _external_operation_service_response(
            {**resp, "success": accepted},
            status_code=200 if accepted else 409,
        )

    @app.post(
        "/api/v1/maps/operations/{operation_id}/retry",
        summary="Retry a failed durable map-save operation",
        response_model=MapSaveOperationResponse,
    )
    async def retry_map_operation(operation_id: str):
        if MAP_OPERATION_ID_PATTERN.fullmatch(operation_id) is None:
            return _external_operation_lifecycle_response(
                False,
                status_code=400,
                reason_code="invalid_operation_id",
                message="invalid map operation id",
            )
        resp = await asyncio.to_thread(
            _mapd_http_request,
            gw,
            {"action": "retry_save_map", "job_id": operation_id},
        )
        accepted = resp.get("accepted") is True
        return _external_operation_service_response(
            {**resp, "success": accepted},
            status_code=202 if accepted else 409,
        )

    if profile != "compact":
        @app.post(
            "/api/v1/maps/operations/{operation_id}/process",
            summary="Process an already saved point cloud",
            response_model=MapSaveOperationResponse,
        )
        async def process_map_operation(operation_id: str):
            if MAP_OPERATION_ID_PATTERN.fullmatch(operation_id) is None:
                return _external_operation_lifecycle_response(
                    False, status_code=400, reason_code="invalid_operation_id",
                    message="invalid map operation id",
                )
            resp = await asyncio.to_thread(
                _mapd_http_request, gw, {"action": "process_save_map", "job_id": operation_id},
            )
            accepted = resp.get("accepted") is True
            return _external_operation_service_response(
                {**resp, "success": accepted}, status_code=202 if accepted else 409,
            )

        @app.post(
            "/api/v1/maps/operations/{operation_id}/reoptimize",
            summary="Realign archived scans and rebuild the navigation map",
            response_model=MapSaveOperationResponse,
        )
        async def reoptimize_map_operation(operation_id: str, body: MapReoptimizeRequest):
            if MAP_OPERATION_ID_PATTERN.fullmatch(operation_id) is None:
                return _external_operation_lifecycle_response(
                    False, status_code=400, reason_code="invalid_operation_id",
                    message="invalid map operation id",
                )
            resp = await asyncio.to_thread(
                _mapd_http_request, gw, {
                    "action": "reoptimize_save_map", "job_id": operation_id,
                    "request_id": body.request_id,
                },
            )
            accepted = resp.get("accepted") is True
            return _external_operation_json_response(
                {**resp, "schema_version": 1, "ok": accepted,
                 "success": None if accepted else False, "ts": time.time()},
                status_code=202 if accepted else 409,
            )

        @app.get(
            "/api/v1/maps/operations/{operation_id}/source/pcd",
            summary="Download the point cloud archived by this save operation",
        )
        async def get_operation_source(operation_id: str):
            if MAP_OPERATION_ID_PATTERN.fullmatch(operation_id) is None:
                raise HTTPException(400, detail={"reason_code": "invalid_operation_id"})
            try:
                artifact = await asyncio.to_thread(open_save_source, gw, operation_id)
            except MapClientError as exc:
                if exc.reason_code in {"job_not_found", "saved_source_missing"}:
                    raise HTTPException(404, detail={
                        "reason_code": "saved_source_missing", "message": "Saved point cloud is unavailable.",
                    }) from exc
                logger.warning("saved point cloud open failed for operation %r: %s", operation_id, exc)
                raise HTTPException(503, detail={
                    "reason_code": "mapd_unavailable", "message": "Saved point cloud service is unavailable.",
                }) from exc
            except (OSError, RuntimeError) as exc:
                logger.warning("saved point cloud endpoint unavailable for operation %r: %s", operation_id, exc)
                raise HTTPException(503, detail={
                    "reason_code": "mapd_unavailable", "message": "Saved point cloud service is unavailable.",
                }) from exc
            return _artifact_response(artifact, "map.source.pcd", operation_id=operation_id)

def register_map_routes(app, gw, *, profile: str = "full") -> None:
    """Register saved-map query and lifecycle routes on the Gateway app."""

    command_service = ControlCommandService(gw)
    _register_save_operation_routes(app, gw, profile=profile)

    if profile != "compact":
        @app.get("/api/v1/maps/{name}/surface", summary="Preview native observed and inferred support surfaces")
        async def get_surface_map(name: str, headroom_m: float | None = None, radius_m: float | None = None,
                                  max_hole_area_m2: float | None = None, max_slope: float | None = None):
            error = public_map_name_error(name)
            if error:
                raise HTTPException(400, detail=error)
            command = {"action": "get_surface_map", "map_id": name}
            command.update({key: value for key, value in {
                "headroom_m": headroom_m, "radius_m": radius_m,
                "max_hole_area_m2": max_hole_area_m2, "max_slope": max_slope,
            }.items() if value is not None})
            result = await asyncio.to_thread(_mapd_http_request, gw, command)
            return JSONResponse(result, status_code=200 if result.get("success") else _map_mutation_status_code(result))

    @app.get("/api/v1/maps/{name}/no_go", summary="Read independent 3D no-go regions")
    async def get_no_go(name: str):
        error = public_map_name_error(name)
        if error:
            raise HTTPException(400, detail=error)
        result = await asyncio.to_thread(_mapd_http_request, gw,
                                         {"action": "get_no_go_regions", "map_id": name})
        return JSONResponse(result, status_code=200 if result.get("success") else _map_mutation_status_code(result))

    @app.put("/api/v1/maps/{name}/no_go", summary="Add or replace an independent 3D no-go region")
    async def set_no_go(name: str, body: NoGoRequest):
        return await set_no_go_request(gw, name, body)

    @app.delete("/api/v1/maps/{name}/no_go/{region_id}", summary="Remove a no-go region without changing sensor occupancy")
    async def delete_no_go(name: str, region_id: str, expected_content_epoch: int = Query(gt=0)):
        error = public_map_name_error(name)
        if error:
            raise HTTPException(400, detail=error)
        result = await asyncio.to_thread(_mapd_http_request, gw, {
            "action": "delete_no_go_region", "map_id": name,
            "expected_content_epoch": expected_content_epoch, "region_id": region_id,
        })
        return JSONResponse(result, status_code=200 if result.get("success") else _map_mutation_status_code(result))

    @app.get(
        "/api/v1/slam/maps",
        summary="List maps through native mapd",
        response_model=MapListResponse,
        responses={503: {"model": GatewayErrorResponse}},
    )
    async def slam_maps():
        return await list_maps(gw)

    @app.delete(
        "/api/v1/maps/{name}",
        summary="Delete a saved map",
        response_model=MapLifecycleResponse,
        responses={
            400: {"model": MapLifecycleResponse},
            404: {"model": MapLifecycleResponse},
            409: {"model": MapLifecycleResponse},
            503: {"model": MapLifecycleResponse},
        },
    )
    async def delete_saved_map(name: str):
        error = public_map_name_error(name)
        if error is not None:
            return _map_lifecycle_response(
                False,
                status_code=400,
                name=name,
                reason_code="invalid_map_name",
                message=error,
            )
        try:
            resp = await asyncio.to_thread(
                _mapd_http_request,
                gw,
                {"action": "delete_map", "map_id": name},
            )
        except HTTPException as exc:
            return _map_lifecycle_response(
                False,
                status_code=int(exc.status_code),
                name=name,
                reason_code="map_service_unavailable",
                message="Native mapd is unavailable.",
            )
        ok = resp.get("success") is True
        missing = not ok and (
            str(resp.get("reason_code") or "") == "map_not_found"
            or "not found" in str(resp.get("message") or "").lower()
        )
        return _customer_map_lifecycle_response(
            resp,
            name=name,
            status_code=200 if ok else 404 if missing else 409,
            success_message="Map deleted.",
            failure_message="Map was not found." if missing else "Map could not be deleted.",
            reason_code="map_not_found" if missing else None,
        )

    if profile != "compact":
        @app.post(
            "/api/v1/maps/import_pcd",
            summary="Import a PCD file into a LingTu map package",
            response_model=MapLifecycleResponse,
        )
        async def import_pcd_map(body: dict[str, Any]):
            payload = body
            name = str(payload.get("name") or "")
            err = public_map_name_error(name)
            if err is not None:
                return _map_lifecycle_response(False, message=err, status_code=400)
            try:
                source_path = resolve_exchange_path(
                    payload.get("source_path") or payload.get("path") or "",
                    root=map_import_root(),
                    must_exist=True,
                    require_file=True,
                    suffixes=(".pcd",),
                )
            except ValueError as exc:
                return _map_lifecycle_response(False, message=str(exc), status_code=400)
            command: dict[str, Any] = {
                "action": "import_pcd",
                "map_id": name,
                "source_path": str(source_path),
                "voxel_size": payload.get("voxel_size", 0.0),
                "bounds": payload.get("bounds"),
            }
            if payload.get("operations") is not None:
                command["operations"] = payload.get("operations")
            resp = await asyncio.to_thread(_mapd_http_request, gw, command)
            return _customer_map_lifecycle_response(
                resp,
                name=name,
                status_code=_map_mutation_status_code(resp),
                success_message="Map imported.",
                failure_message="Map could not be imported.",
            )

        @app.post("/api/v1/maps/{name}/edit_preview", summary="Preview edits on the complete saved point cloud")
        async def preview_map_edits(name: str, body: dict[str, Any]):
            return await preview_map_edits_request(gw, name, body)

        @app.post(
            "/api/v1/maps/{name}/save_as",
            summary="Copy a saved source, optionally applying point-cloud subset edits",
        )
        async def save_edited_map_as(name: str, body: dict[str, Any]):
            return await save_edited_map_as_request(gw, name, body)

        @app.post(
            "/api/v1/maps/{name}/crop",
            summary="Crop a saved map point cloud and invalidate derived artifacts",
            response_model=MapLifecycleResponse,
        )
        async def crop_saved_map(name: str, body: dict[str, Any]):
            err = public_map_name_error(name)
            if err is not None:
                return _map_lifecycle_response(False, message=err, status_code=400)
            payload = body
            resp = await asyncio.to_thread(
                _mapd_http_request,
                gw,
                {
                    "action": "crop_pcd",
                    "map_id": name,
                    "bounds": payload.get("bounds") or payload,
                    "invert": payload.get("invert", False),
                    "voxel_size": payload.get("voxel_size", 0.0),
                },
            )
            ok = resp.get("success") is True
            if ok:
                gw.clear_map_cloud_cache(reason="saved_map_crop")
            return _customer_map_lifecycle_response(
                resp,
                name=name,
                status_code=_map_mutation_status_code(resp),
                success_message="Map cropped.",
                failure_message="Map could not be cropped.",
                live_cloud_reset=ok,
            )

        @app.post(
            "/api/v1/maps/{name}/mark_zone",
            summary="Mark occupied/free/preblocked/traversable zones in the saved OctoMap",
            response_model=MapLifecycleResponse,
        )
        async def mark_saved_map_zone(name: str, body: dict[str, Any]):
            err = public_map_name_error(name)
            if err is not None:
                return _map_lifecycle_response(False, message=err, status_code=400)
            cmd = dict(body or {})
            if voxel_edit_center(cmd) is None:
                return _map_lifecycle_response(
                    False, message="voxel edit center is required", status_code=400
                )
            cmd["action"] = "edit_octomap_voxels"
            cmd["map_id"] = name
            resp = await asyncio.to_thread(_mapd_http_request, gw, cmd)
            return _customer_map_lifecycle_response(
                resp,
                name=name,
                status_code=_map_mutation_status_code(resp),
                success_message="Map zone updated.",
                failure_message="Map zone could not be updated.",
            )

    @app.post(
        "/api/v1/maps/{name}/build_occupancy",
        summary="Build a 2D occupancy artifact from a saved map",
        response_model=MapLifecycleResponse,
        responses={
            400: {"model": MapLifecycleResponse},
            404: {"model": MapLifecycleResponse},
            409: {"model": MapLifecycleResponse},
            503: {"model": MapLifecycleResponse},
        },
    )
    async def build_saved_map_occupancy(name: str):
        error = public_map_name_error(name)
        if error is not None:
            return _map_lifecycle_response(
                False,
                status_code=400,
                name=name,
                reason_code="invalid_map_name",
                message=error,
            )
        try:
            resp = await asyncio.to_thread(
                _mapd_http_request,
                gw,
                {"action": "build_occupancy_snapshot", "map_id": name},
            )
        except HTTPException as exc:
            return _map_lifecycle_response(
                False,
                status_code=int(exc.status_code),
                name=name,
                reason_code="map_service_unavailable",
                message="Native mapd is unavailable.",
                occupancy_ok=False,
            )
        ok = resp.get("success") is True
        missing = not ok and (
            str(resp.get("reason_code") or "") == "map_not_found"
            or "not found" in str(resp.get("message") or "").lower()
        )
        return _customer_map_lifecycle_response(
            resp,
            name=name,
            status_code=200 if ok else 404 if missing else 409,
            success_message="Occupancy map built.",
            failure_message=(
                "Map was not found." if missing else "Occupancy map could not be built."
            ),
            reason_code=(
                "map_not_found"
                if missing
                else None
            ),
            occupancy_ok=ok,
        )

    if profile != "compact":
        @app.post(
            "/api/v1/maps/{name}/build_octomap",
            summary="Build OctoPlanner3D octomap.ot from saved map.pcd",
            response_model=MapLifecycleResponse,
        )
        async def build_saved_map_octomap(name: str, body: dict[str, Any] | None = None):
            err = public_map_name_error(name)
            if err is not None:
                return _map_lifecycle_response(False, message=err, status_code=400)
            command = {"action": "build_octomap_artifact", "map_id": name}
            if body is not None:
                command.update({key: body[key] for key in (
                    "resolution", "frame_id", "source_profile", "data_source", "slam_source",
                    "localization_source", "mapping_source",
                ) if key in body})
            resp = await asyncio.to_thread(_mapd_http_request, gw, command)
            ok = resp.get("success") is True
            artifact = resp.get("octomap_result") or {}
            report = artifact.get("report", artifact)
            return _customer_map_lifecycle_response(
                resp,
                name=name,
                status_code=_map_mutation_status_code(resp),
                success_message="OctoMap built.",
                failure_message="OctoMap could not be built.",
                octomap_ok=ok,
                **{key: report[key] for key in ("resolution", "frame_id") if key in report},
            )

    @app.post(
        "/api/v1/maps/{name}/validate_plan",
        summary="Preview a route on the active saved map without publishing a goal",
    )
    async def validate_saved_map_plan(name: str, body: PlanPreviewRequest):
        err = public_map_name_error(name)
        if err is not None:
            return _map_lifecycle_response(False, message=err, status_code=400)
        active_resp = await asyncio.to_thread(
            _mapd_http_request,
            gw,
            {"action": "get_active_map"},
        )
        active = str(active_resp.get("active") or "")
        if active != name:
            return _map_lifecycle_response(
                False,
                message=f"map must be active before validate_plan: {name}",
                active=active,
                motion_published=False,
                status_code=409,
            )
        payload = await asyncio.to_thread(command_service.preview_plan, body)
        payload.update({"map_id": name, "active": active, "motion_published": False})
        return sanitize_dict(payload)

    if profile != "compact":
        @app.get(
            "/api/v1/maps/{name}/chunks",
            summary="Stream robot-centered spatial point-cloud chunks for large saved maps",
        )
        async def get_map_chunks(
            name: str,
            x: float = 0.0,
            y: float = 0.0,
            radius: float = 30.0,
            max_points: int = 60000,
            format: Literal["binary", "json"] = "binary",
        ):
            error = public_map_name_error(name)
            if error is not None:
                raise HTTPException(
                    status_code=400,
                    detail={"reason_code": "invalid_map_id", "message": "Invalid map ID."},
                )
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(radius)):
                raise HTTPException(
                    status_code=400,
                    detail={"reason_code": "invalid_chunk_query", "message": "Chunk query coordinates must be finite."},
                )
            clamped_radius = max(1.0, min(float(radius), 200.0))
            clamped_points = max(1, min(int(max_points), 200000))
            try:
                payload, meta = await asyncio.to_thread(
                    _read_spatial_map_chunks,
                    name,
                    center_x=float(x),
                    center_y=float(y),
                    radius_m=clamped_radius,
                    max_points=clamped_points,
                    binary=(format == "binary"),
                )
            except FileNotFoundError as exc:
                raise HTTPException(
                    status_code=404,
                    detail={
                        "reason_code": "chunks_not_available",
                        "message": "Spatial chunks are not built for this map yet.",
                    },
                ) from exc
            except (OSError, ValueError) as exc:
                raise HTTPException(
                    status_code=500,
                    detail={"reason_code": "chunks_unreadable", "message": str(exc)},
                ) from exc
            if format == "binary":
                assert isinstance(payload, bytes)
                return Response(
                    payload,
                    media_type="application/octet-stream",
                    headers={
                        "Cache-Control": "no-store",
                        "X-Lingtu-Map-Chunks": json.dumps(meta, separators=(",", ":")),
                    },
                )
            return JSONResponse({"schema_version": 1, "ok": True, **meta, "points": payload, "ts": time.time()})

    @app.get(
        "/api/v1/maps/{name}/pcd",
        summary="Serve raw PCD file for inline preview",
        responses={200: {"content": {"application/octet-stream": {"schema": {"type": "string", "format": "binary"}}}}},
    )
    async def get_map_pcd(
        name: str,
        lod: Literal["full", "preview"] = "full",
        epoch: str | None = None,
    ):
        return await stream_map_artifact(
            name,
            "source_pointcloud",
            "map.pcd",
            lod=lod,
            requested_epoch=epoch,
        )

    if profile != "compact":
        @app.get(
            "/api/v1/maps/{name}/octomap",
            summary="Serve the native navigation OctoMap for inline preview",
        )
        async def get_map_octomap(name: str):
            return await stream_map_artifact(name, "global_planning_3d", "octomap.ot")

        @app.get(
            "/api/v1/maps/{name}/scene-assets",
            summary="Describe optional 3D visual scene assets (structural GLB / 3DGS splat) for a saved map",
        )
        async def get_map_scene_assets(name: str):
            return await asyncio.to_thread(_describe_map_scene_assets, name)

        @app.get(
            "/api/v1/maps/{name}/scene.glb",
            summary="Stream saved structural or textured glTF 2.0 scene mesh",
            responses={200: {"content": {"model/gltf-binary": {"schema": {"type": "string", "format": "binary"}}}}},
        )
        async def get_map_scene_glb(name: str, v: str | None = None):
            return await asyncio.to_thread(
                _stream_map_scene_file,
                name,
                "scene.glb",
                "model/gltf-binary",
                requested_version=v,
            )

        @app.get(
            "/api/v1/maps/{name}/scene.splat",
            summary="Stream saved 3D Gaussian Splatting scene",
            responses={200: {"content": {"application/octet-stream": {"schema": {"type": "string", "format": "binary"}}}}},
        )
        async def get_map_scene_splat(name: str, v: str | None = None):
            return await asyncio.to_thread(
                _stream_map_scene_file,
                name,
                "scene.splat",
                "application/octet-stream",
                requested_version=v,
            )

        @app.post(
            "/api/v1/maps/{name}/scene/build-structure",
            summary="Build CPU structural scene.glb directly from saved map.pcd",
        )
        async def build_map_scene_structure(name: str):
            return await asyncio.to_thread(_build_map_scene_structure, name)

    async def stream_map_artifact(
        name: str,
        capability: str,
        filename: str,
        *,
        lod: Literal["full", "preview"] = "full",
        requested_epoch: str | None = None,
    ):
        error = public_map_name_error(name)
        if error is not None:
            raise HTTPException(
                status_code=400,
                detail={
                    "reason_code": "invalid_map_id",
                    "message": "Invalid map ID.",
                },
            )
        try:
            artifact = await asyncio.to_thread(
                open_artifact,
                gw,
                name,
                capability,
            )
        except MapClientError as exc:
            not_found = {
                "artifact_not_found",
                "map_not_found",
                "missing_artifact",
                "missing_capability",
            }
            unavailable = {
                "connection_closed",
                "fd_passing_unsupported",
                "mapd_unavailable",
            }
            if exc.reason_code in not_found:
                status = 404
                reason_code = exc.reason_code
                message = "Map artifact was not found."
            elif exc.reason_code == "map_write_in_progress":
                status = 409
                reason_code = "map_write_in_progress"
                message = "Map artifact is being updated."
            elif exc.reason_code in unavailable:
                status = 503
                reason_code = "mapd_unavailable"
                message = "Map artifact service is unavailable."
            else:
                status = 502
                reason_code = "map_artifact_unavailable"
                message = "Map artifact is unavailable."
            logger.warning(
                "mapd artifact open failed for map %r (%s): %s",
                name,
                exc.reason_code,
                exc,
            )
            raise HTTPException(
                status_code=status,
                detail={"reason_code": reason_code, "message": message},
            ) from exc
        except (OSError, RuntimeError) as exc:
            logger.warning("mapd artifact endpoint unavailable for map %r: %s", name, exc)
            raise HTTPException(
                status_code=503,
                detail={
                    "reason_code": "mapd_unavailable",
                    "message": "Map artifact service is unavailable.",
                },
            ) from exc

        if lod == "preview" and capability == "source_pointcloud":
            preview_artifact = await asyncio.to_thread(_open_preview_pcd, name, artifact)
            if preview_artifact is not None:
                artifact.close()
                artifact = preview_artifact
                filename = "preview.pcd"

        cache_control = "no-store"
        if requested_epoch is not None:
            content_epoch = artifact.metadata.get("content_epoch")
            if (
                isinstance(content_epoch, int)
                and not isinstance(content_epoch, bool)
                and content_epoch > 0
                and requested_epoch.strip() == str(content_epoch)
            ):
                cache_control = "private, max-age=31536000, immutable"

        return _artifact_response(artifact, filename, cache_control=cache_control)

    @app.get(
        "/api/v1/maps/{name}/preview",
        summary="Saved map thumbnail point sample",
        response_model=MapPreviewResponse,
    )
    async def get_saved_map_preview(name: str, content_epoch: int | None = Query(default=None, gt=0)):
        if public_map_name_error(name) is not None:
            raise HTTPException(status_code=400, detail={
                "reason_code": "invalid_map_id", "message": "Invalid map ID.",
            })
        resp = await asyncio.to_thread(
            _mapd_http_request, gw,
            {"action": "get_map_points", "map_id": name, "max_points": 24000},
        )
        if resp.get("success") is not True:
            reason = str(resp.get("reason_code") or "map_preview_unavailable")
            status = 400
            if reason in {"map_not_found", "map_pcd_not_found"}:
                status = 404
            elif reason in {"map_write_in_progress", "map_build_in_progress"}:
                status = 409
            raise HTTPException(status_code=status, detail={
                "reason_code": reason, "message": "Saved map preview is unavailable.",
            })
        if resp.get("map_id") != name:
            raise HTTPException(status_code=409, detail="Saved map preview identity changed; retry")
        cleanup_state = resp.get("cleanup_state")
        if cleanup_state not in ("unknown", "cleaned", "not_cleaned"):
            cleanup_state = "unknown"
        try:
            preview = MapPreviewResponse(
                name=name,
                content_epoch=resp.get("content_epoch"),
                frame_id=normalize_frame_id(resp.get("frame_id")),
                count=resp.get("returned"),
                total_points=resp.get("point_count"),
                points=resp.get("points"),
                built_at_ms=resp.get("built_at_ms"),
                cleanup_state=cleanup_state,
            )
        except ValueError as exc:
            raise HTTPException(status_code=502, detail="Saved map preview response is invalid.") from exc
        if content_epoch is not None and preview.content_epoch != content_epoch:
            raise HTTPException(status_code=409, detail="Saved map preview content changed; refresh the map list")
        return preview

    @app.get(
        "/api/v1/maps/{name}/minimap",
        summary="2D top-down raster minimap PNG or JSON for mobile/App tap-to-navigate",
        responses={
            200: {
                "content": {
                    "image/png": {"schema": {"type": "string", "format": "binary"}},
                    "application/json": {},
                }
            }
        },
    )
    async def get_saved_map_minimap(
        name: str,
        format: Literal["png", "json"] = "png",
        resolution_m: float = Query(
            default=DEFAULT_MINIMAP_RESOLUTION_M,
            ge=MIN_MINIMAP_RESOLUTION_M,
            le=MAX_MINIMAP_RESOLUTION_M,
        ),
        max_dim: int = Query(
            default=DEFAULT_MINIMAP_MAX_DIM,
            ge=MIN_MINIMAP_MAX_DIM,
            le=MAX_MINIMAP_MAX_DIM,
        ),
        z_min: float | None = None,
        z_max: float | None = None,
        content_epoch: int | None = Query(default=None, gt=0),
        max_points: int = Query(default=60000, ge=100, le=200000),
    ):
        if public_map_name_error(name) is not None:
            raise HTTPException(
                status_code=400,
                detail={"reason_code": "invalid_map_id", "message": "Invalid map ID."},
            )
        if z_min is not None and not math.isfinite(z_min):
            raise HTTPException(
                status_code=400,
                detail={"reason_code": "invalid_z_bounds", "message": "z_min must be finite."},
            )
        if z_max is not None and not math.isfinite(z_max):
            raise HTTPException(
                status_code=400,
                detail={"reason_code": "invalid_z_bounds", "message": "z_max must be finite."},
            )
        if z_min is not None and z_max is not None and z_min >= z_max:
            raise HTTPException(
                status_code=400,
                detail={"reason_code": "invalid_z_bounds", "message": "z_min must be less than z_max."},
            )

        resp = await asyncio.to_thread(
            _mapd_http_request,
            gw,
            {"action": "get_map_points", "map_id": name, "max_points": int(max_points)},
        )
        if resp.get("success") is not True:
            reason = str(resp.get("reason_code") or "map_minimap_unavailable")
            status = 400
            if reason in {"map_not_found", "map_pcd_not_found"}:
                status = 404
            elif reason in {"map_write_in_progress", "map_build_in_progress"}:
                status = 409
            raise HTTPException(
                status_code=status,
                detail={"reason_code": reason, "message": "Saved map minimap is unavailable."},
            )
        if resp.get("map_id") != name:
            raise HTTPException(status_code=409, detail="Saved map minimap identity changed; retry")
        actual_epoch = resp.get("content_epoch")
        if isinstance(actual_epoch, bool) or not isinstance(actual_epoch, int) or actual_epoch <= 0:
            raise HTTPException(status_code=502, detail="Saved map content_epoch is invalid.")
        if content_epoch is not None and actual_epoch != content_epoch:
            raise HTTPException(
                status_code=409,
                detail="Saved map minimap content changed; refresh the map list",
            )

        frame_id = normalize_frame_id(resp.get("frame_id")) or "map"
        points = resp.get("points") if isinstance(resp.get("points"), list) else []
        point_count = int(resp.get("point_count") or len(points))

        rendered = await asyncio.to_thread(
            _pkg().render_minimap_cached,
            map_id=name,
            content_epoch=actual_epoch,
            points=points,
            resolution_m=resolution_m,
            max_dim=max_dim,
            z_min=z_min,
            z_max=z_max,
        )
        cache_control = (
            "private, max-age=31536000, immutable"
            if content_epoch is not None and actual_epoch == content_epoch
            else "no-store"
        )
        meta = rendered.metadata(
            map_id=name,
            content_epoch=actual_epoch,
            frame_id=frame_id,
            point_count=point_count,
        )
        if format == "json":
            return JSONResponse(
                rendered.json_payload(
                    map_id=name,
                    content_epoch=actual_epoch,
                    frame_id=frame_id,
                    point_count=point_count,
                    ts=time.time(),
                ),
                headers={"Cache-Control": cache_control},
            )
        return Response(
            content=rendered.png_bytes,
            media_type="image/png",
            headers={
                "Cache-Control": cache_control,
                "X-Lingtu-Map-Id": name,
                "X-Lingtu-Content-Epoch": str(actual_epoch),
                "X-Lingtu-Frame-Id": frame_id,
                "X-Lingtu-Minimap-Meta": json.dumps(meta, separators=(",", ":")),
            },
        )

    @app.get(
        "/api/v1/maps/{name}/points",
        summary="Saved map point cloud as JSON",
        response_model=MapPointsResponse,
    )
    async def get_saved_map_points(name: str, max_points: int = 30000):
        error = public_map_name_error(name)
        if error is not None:
            raise HTTPException(
                status_code=400,
                detail={
                    "reason_code": "invalid_map_id",
                    "message": "Invalid map ID.",
                },
            )
        active_map_before = await asyncio.to_thread(active_map, gw)
        if active_map_before != name:
            raise HTTPException(
                status_code=409,
                detail=(
                    "Saved map is not the authoritative active map: "
                    f"requested {name}, active {active_map_before or 'none'}"
                ),
            )
        scene_identity_before = gw._cloud_viewer.scene_identity()
        if scene_identity_before.get("map_id") != name:
            raise HTTPException(
                status_code=409,
                detail="Live map scene is not bound to the requested saved map; retry",
            )
        resp = await asyncio.to_thread(
            _mapd_http_request,
            gw,
            {
                "action": "get_map_points",
                "map_id": name,
                "max_points": max(0, int(max_points or 0)),
            },
        )
        if resp.get("success") is not True:
            reason = str(resp.get("reason_code") or "")
            status = 404 if reason in {"map_not_found", "map_pcd_not_found"} else 400
            raise HTTPException(
                status_code=status,
                detail=str(resp.get("message") or f"Map not found: {name}"),
            )
        response_map_id = str(resp.get("map_id") or "").strip()
        if response_map_id != name:
            raise HTTPException(
                status_code=409,
                detail=(f"Saved map identity mismatch: expected {name}, got {response_map_id or 'unknown'}"),
            )
        frame_id = normalize_frame_id(str(resp.get("frame_id") or ""))
        if frame_id is None:
            raise HTTPException(
                status_code=409,
                detail=f"Saved map frame_id unavailable: {name}",
            )
        content_epoch = resp.get("content_epoch")
        if isinstance(content_epoch, bool) or not isinstance(content_epoch, int) or content_epoch <= 0:
            raise HTTPException(
                status_code=409,
                detail=f"Saved map content_epoch unavailable: {name}",
            )
        scene_identity = gw._cloud_viewer.scene_identity()
        active_map_after = await asyncio.to_thread(active_map, gw)
        if (
            active_map_after != name
            or scene_identity.get("map_id") != name
            or int(scene_identity_before["protocol_version"]) != int(scene_identity["protocol_version"])
            or int(scene_identity_before["epoch"]) != int(scene_identity["epoch"])
        ):
            raise HTTPException(
                status_code=409,
                detail="Map scene changed while saved map points were loading; retry",
            )
        return {
            "schema_version": 1,
            "protocol_version": int(scene_identity["protocol_version"]),
            "count": int(resp.get("returned") or 0),
            "layout": "xyz_rows",
            "frame_id": frame_id,
            "epoch": int(scene_identity["epoch"]),
            "sequence": int(scene_identity["sequence"]),
            "stamp_s": float(scene_identity["stamp_s"]),
            "stream_kind": "map",
            "source": "mapd",
            "name": response_map_id,
            "content_epoch": content_epoch,
            "points": resp.get("points") if isinstance(resp.get("points"), list) else [],
            "ts": time.time(),
        }

    if profile != "compact":
        @app.post(
            "/api/v1/maps/{name}/voxels/edit",
            summary="Edit saved OctoMap voxels for OctoPlanner3D",
            response_model=MapLifecycleResponse,
            responses={
                400: {"model": MapLifecycleResponse},
                404: {"model": MapLifecycleResponse},
                503: {"model": MapLifecycleResponse},
            },
        )
        async def edit_saved_map_voxels(name: str, body: dict[str, Any]):
            err = public_map_name_error(name)
            if err is not None:
                return _map_lifecycle_response(False, message=err, status_code=400)
            cmd = dict(body or {})
            if voxel_edit_center(cmd) is None:
                return _map_lifecycle_response(
                    False, message="voxel edit center is required", status_code=400
                )
            cmd["action"] = "edit_octomap_voxels"
            cmd["map_id"] = name
            resp = await asyncio.to_thread(_mapd_http_request, gw, cmd)
            if resp.get("success") is not True:
                message = str(resp.get("message") or "voxel edit failed")
                return _customer_map_lifecycle_response(
                    resp,
                    name=name,
                    status_code=_map_mutation_status_code(resp),
                    success_message="Map voxels updated.",
                    failure_message=message,
                )
            legacy = dict(resp)
            legacy.pop("success", None)
            return map_lifecycle_payload(True, **legacy)

        @app.get(
            "/api/v1/maps/{name}/voxels/edits",
            summary="Saved OctoMap voxel edit overlay",
        )
        async def get_saved_map_voxel_edits(name: str):
            err = public_map_name_error(name)
            if err is not None:
                return _map_lifecycle_response(False, message=err, status_code=400)
            resp = await asyncio.to_thread(
                _mapd_http_request,
                gw,
                {"action": "get_voxel_edits", "map_id": name},
            )
            if resp.get("success") is not True:
                message = str(resp.get("message") or "voxel edit overlay unavailable")
                code = 404 if resp.get("reason_code") == "map_not_found" else 400
                return _map_lifecycle_response(
                    False,
                    message=message,
                    status_code=code,
                )
            return {
                "schema_version": 1,
                "ok": True,
                "success": True,
                "map_id": name,
                "edits": resp.get("edits") if isinstance(resp.get("edits"), list) else [],
            }

    @app.get(
        "/api/v1/map/points",
        summary="Map point cloud as JSON (from ikd-tree snapshot)",
        response_model=MapPointsResponse,
    )
    def get_map_points(max_points: int = 80000):
        return JSONResponse(gw._cloud_viewer.map_points_snapshot(max_points=max_points))

    @app.get("/api/v1/map/global/points", summary="Native online whole-map preview")
    def get_global_map_points(max_points: int = 80000, format: Literal["json", "binary"] = "json"):
        if format == "binary":
            frame, metadata = global_mapping_frame(max_points)
            return Response(frame, media_type="application/octet-stream", headers={
                "Cache-Control": "no-store",
                "X-Lingtu-Global-Mapping": json.dumps(metadata, separators=(",", ":")),
            })
        # Encode the large preview in the worker as well as reading it. Returning
        # a dict would make FastAPI walk every coordinate on the teleop event loop.
        return JSONResponse(global_mapping_points(max_points))

    @app.post(
        "/api/v1/map_cloud/reset",
        summary="Clear accumulated map cloud (viz only, SLAM ikd-tree untouched)",
        response_model=MapLifecycleResponse,
    )
    async def reset_map_cloud():
        gw.clear_map_cloud_cache(reason="manual_map_cloud_reset")
        return map_lifecycle_payload(
            True,
            message="Accumulated map cloud cleared",
        )

    @app.post(
        "/api/v1/map/rename",
        summary="Rename a saved map",
        response_model=MapLifecycleResponse,
        responses={
            400: {"model": MapLifecycleResponse},
            404: {"model": MapLifecycleResponse},
            409: {"model": MapLifecycleResponse},
            500: {"model": MapLifecycleResponse},
        },
    )
    async def rename_map(body: MapRenameRequest):
        old = body.old_name
        new = body.new_name
        err_old = public_map_name_error(old)
        err_new = public_map_name_error(new)
        if err_old or err_new:
            return _map_lifecycle_response(
                False,
                message=err_old or err_new,
                status_code=400,
            )
        try:
            resp = await asyncio.to_thread(
                _mapd_http_request,
                gw,
                {"action": "rename_map", "map_id": old, "new_map_id": new},
            )
        except HTTPException as exc:
            return _map_lifecycle_response(
                False,
                message=str(exc.detail),
                status_code=int(exc.status_code),
            )
        reason_code = str(resp.get("reason_code") or "")
        message = str(resp.get("message") or "").lower()
        status_code = (
            200
            if resp.get("success") is True
            else (
                404
                if reason_code == "map_not_found" or "not found" in message
                else 409
                if reason_code in {"active_map_conflict", "target_exists"} or "exists" in message
                else 500
            )
        )
        return _customer_map_lifecycle_response(
            resp,
            name=new,
            status_code=status_code,
            success_message="Map renamed.",
            failure_message="Map could not be renamed.",
            old_name=old,
            new_name=new,
        )

    @app.post(
        "/api/v1/map/save",
        summary="Request a map save",
        response_model=MapSaveOperationResponse,
        responses={
            202: {"model": MapSaveOperationResponse},
            400: {"model": MapSaveOperationResponse},
            503: {"model": MapSaveOperationResponse},
            409: {"model": MapSaveOperationResponse},
            500: {"model": MapSaveOperationResponse},
        },
    )
    async def save_map_now(body: MapSaveRequest = MapSaveRequest()):
        return await save_map(gw, body)

    if profile != "compact":
        @app.get(
            "/api/v1/maps/environment/layers",
            summary="Operator-facing environment map layer state",
        )
        async def get_environment_map_layers():
            feedback = getattr(gw, "_environment_map_feedback", None)
            if not isinstance(feedback, EnvironmentMapFeedback):
                raise HTTPException(status_code=503, detail="environment_map_feedback_unavailable")
            return feedback.snapshot(
                traversability_status=read_traversability_status(),
                nav_endpoint_status=read_navigation_status(),
            )

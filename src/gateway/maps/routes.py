"""Map lifecycle and viewer routes for GatewayModule."""

from __future__ import annotations

import asyncio
import json
import logging
import math
import os
import re
import stat
import struct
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
from gateway.services.control_commands import ControlCommandService
from gateway.services.exploration import (
    ExplorationRunError,
    exploration_map_save_readiness,
    product_control_owns_explore,
)
from gateway.services.global_mapping import global_mapping_frame, global_mapping_points
from gateway.services.native_status import read_navigation_status, read_traversability_status
from runtime.endpoints.map_paths import map_import_root, nav_map_root, resolve_exchange_path
from runtime.endpoints.mapd import ArtifactHandle, MapClientError
from runtime.runtime_policy import backend_capability_defaults
from runtime.tf.frames import normalize_frame_id
from runtime.utils.sanitize import sanitize_dict

logger = logging.getLogger(__name__)
_PREWARM_DEDUP_LOCK = threading.Lock()
_PREWARM_DEDUP_FALLBACK: dict[tuple[int, str, int], None] = {}
_PREWARM_DEDUP_MAX = 256
_PUBLIC_MAP_STATES = frozenset(
    {
        "CREATED",
        "STALE",
        "READY",
        "ACTIVE",
        "RETIRED",
        "FAILED",
    }
)
_RESERVED_PUBLIC_MAP_NAMES = frozenset({"operations"})

MAP_OPERATION_ID_PATTERN = re.compile(r"^[A-Za-z0-9_][A-Za-z0-9_-]{0,127}$")
_INTERNAL_PATH_PATTERN = re.compile(
    r"(?<![A-Za-z0-9:])/(?:[^/\s\"'<>]+/)*[^/\s\"'<>]+"
    r"|(?<![A-Za-z0-9])[A-Za-z]:[\\/][^\s\"'<>]+",
    re.IGNORECASE,
)
_EXTERNAL_OPERATION_STATUS_FIELDS = frozenset(
    {
        "operation_id",
        "request_id",
        "map_id",
        "name",
        "state",
        "phase",
        "progress",
        "source_saved",
        "reason",
        "reason_code",
        "message",
        "created_at",
        "updated_at",
        "completed_at",
        "started_at",
        "finished_at",
        "created_at_ns",
        "updated_at_ns",
        "completed_at_ns",
        "started_at_ns",
        "finished_at_ns",
        "ts",
        "cancel_requested",
        "recovered",
        "replayed",
        "attempt",
    }
)
_EXTERNAL_OPERATION_RESPONSE_FIELDS = _EXTERNAL_OPERATION_STATUS_FIELDS | frozenset(
    {
        "schema_version",
        "ok",
        "success",
        "accepted",
        "status",
        "operation",
        "operations",
        "result",
        "count",
        "can_activate",
        "occupancy_ok",
        "octomap_ok",
        "metadata_ok",
        "semantic_ok",
        "point_count",
        "slam_profile",
        "map_save_source",
    }
)
_EXTERNAL_OPERATION_MESSAGES = {
    "artifact_failed": "Map artifact generation failed.",
    "cancelled": "Map save was cancelled.",
    "canceled": "Map save was cancelled.",
    "invalid_job_id": "Invalid map-save operation ID.",
    "invalid_map_name": "Invalid map name.",
    "job_not_found": "Map-save operation was not found.",
    "map_save_failed": "Map save failed.",
    "map_save_unsupported": "Map save is not supported by the active SLAM backend.",
    "map_service_unavailable": "Native mapd is unavailable.",
    "save_job_in_progress": "Map save is in progress.",
    "save_job_timeout": "Map save is still in progress.",
    "saved_source_missing": "The saved point cloud is unavailable; save the map again.",
}
_PUBLIC_OPERATION_REASON_CODES = {
    "invalid_job_id": "invalid_operation_id",
    "job_not_found": "operation_not_found",
    "save_job_in_progress": "map_save_in_progress",
    "save_job_timeout": "map_save_in_progress",
}


def public_map_name_error(name: str) -> str | None:
    """Validate a map name at the HTTP boundary, including reserved routes."""

    error = safe_map_name(name)
    if error is not None:
        return error
    if name in _RESERVED_PUBLIC_MAP_NAMES:
        return f"map name is reserved by the public API: {name}"
    return None


def map_lifecycle_payload(success: bool, **fields: Any) -> dict[str, Any]:
    """Build the stable response envelope used by map lifecycle routes."""

    payload = {
        "schema_version": 1,
        "ok": bool(success),
        "success": bool(success),
        "ts": time.time(),
    }
    payload.update({key: value for key, value in fields.items() if value is not None})
    return payload


def _external_operation_scalar(value: Any) -> Any:
    """Return one JSON scalar after removing local filesystem details."""

    if value is None or isinstance(value, (bool, int, float)):
        return value
    if isinstance(value, str):
        return _INTERNAL_PATH_PATTERN.sub("[internal path]", value)
    return None


def _external_operation_message(payload: dict[str, Any]) -> str:
    """Derive a stable customer message without echoing native text."""

    reason_code = str(payload.get("reason_code") or "").strip().lower()
    if reason_code in _EXTERNAL_OPERATION_MESSAGES:
        return _EXTERNAL_OPERATION_MESSAGES[reason_code]
    state = str(payload.get("state") or payload.get("status") or "").strip().upper()
    if state == "CAPTURED":
        return "Point cloud saved; waiting for processing."
    if state in {"QUEUED", "RUNNING"} or payload.get("accepted") is True:
        return "Map save is in progress."
    if state == "SUCCEEDED" or payload.get("success") is True:
        return "Map save completed."
    if state in {"CANCELLED", "CANCELED"}:
        return "Map save was cancelled."
    if state in {"FAILED", "ERROR", "REJECTED"} or payload.get("success") is False:
        return "Map save failed."
    return "Map save status updated."


def _external_operation_reason_code(value: Any) -> str | None:
    reason_code = str(value or "").strip().lower()
    if not reason_code:
        return None
    return _PUBLIC_OPERATION_REASON_CODES.get(reason_code, reason_code)


def _external_map_processing(value: Any) -> dict[str, Any] | None:
    """Expose processing outcomes without publishing native reports or paths."""
    if not isinstance(value, dict):
        return None
    processing: dict[str, Any] = {}
    for public_key, native_key in (("optimization", "optimization"), ("cleanup", "dynamic_filter")):
        report = value.get(native_key)
        if not isinstance(report, dict):
            continue
        step: dict[str, Any] = {
            key: report[key] for key in ("performed", "success") if isinstance(report.get(key), bool)
        }
        reason = report.get("reason_code") or report.get("code")
        if isinstance(reason, str) and re.fullmatch(r"[a-z][a-z0-9_]{0,63}", reason):
            step["reason_code"] = reason
        if step:
            processing[public_key] = step
    return processing or None


def _sanitize_external_operation_status(value: Any) -> dict[str, Any] | None:
    """Project one native SaveMap status onto the customer-safe contract."""

    if not isinstance(value, dict):
        return None
    sanitized: dict[str, Any] = {}
    operation_id = _external_operation_scalar(value.get("operation_id") or value.get("job_id"))
    if isinstance(operation_id, str) and operation_id:
        sanitized["operation_id"] = operation_id
    source_operation_id = _external_operation_scalar(value.get("source_job_id"))
    if isinstance(source_operation_id, str) and source_operation_id:
        sanitized["source_operation_id"] = source_operation_id
    for key in _EXTERNAL_OPERATION_STATUS_FIELDS:
        if key not in value:
            continue
        if key == "reason_code":
            reason_code = _external_operation_reason_code(value[key])
            if reason_code is not None:
                sanitized[key] = reason_code
            continue
        if key == "message":
            sanitized[key] = _external_operation_message(value)
            continue
        scalar = _external_operation_scalar(value[key])
        if scalar is not None:
            sanitized[key] = scalar
    if "message" not in sanitized and "reason_code" in sanitized:
        sanitized["message"] = _external_operation_message(value)
    processing = _external_map_processing(value.get("source_report"))
    if processing is not None:
        sanitized["processing"] = processing
    return sanitized


def _sanitize_external_operation_payload(payload: dict[str, Any]) -> dict[str, Any]:
    """Recursively whitelist the public SaveMap response.

    Native SaveMap status deliberately contains local working directories and
    artifact reports used for recovery.  Those fields are implementation
    details and must never cross the customer HTTP seam.
    """

    sanitized: dict[str, Any] = {}
    operation_id = _external_operation_scalar(payload.get("operation_id") or payload.get("job_id"))
    if isinstance(operation_id, str) and operation_id:
        sanitized["operation_id"] = operation_id
    operation_source = (
        payload.get("operation")
        if "operation" in payload
        else payload.get("job")
        if "job" in payload
        else payload.get("status")
        if isinstance(payload.get("status"), dict)
        else None
    )
    operation = _sanitize_external_operation_status(operation_source)
    if operation is not None:
        sanitized["operation"] = operation
    operations = payload.get("operations") if "operations" in payload else payload.get("jobs")
    if isinstance(operations, list):
        sanitized["operations"] = [
            status for item in operations if (status := _sanitize_external_operation_status(item)) is not None
        ]
    for key in _EXTERNAL_OPERATION_RESPONSE_FIELDS:
        if key not in payload:
            continue
        value = payload[key]
        if value is None:
            sanitized[key] = None
            continue
        if key == "status" and isinstance(value, dict):
            # Native mapd names the operation record `status`. Public callers
            # receive one stable `operation` object instead.
            continue
        if key == "operation" and isinstance(value, dict):
            status = _sanitize_external_operation_status(value)
            if status is not None:
                sanitized[key] = status
            continue
        if key == "reason_code":
            reason_code = _external_operation_reason_code(value)
            if reason_code is not None:
                sanitized[key] = reason_code
            continue
        if key == "message":
            sanitized[key] = _external_operation_message(payload)
            continue
        scalar = _external_operation_scalar(value)
        if scalar is not None:
            sanitized[key] = scalar
    if "message" not in sanitized and "reason_code" in sanitized:
        sanitized["message"] = _external_operation_message(payload)
    return sanitized


def _external_operation_json_response(
    payload: dict[str, Any],
    *,
    status_code: int,
) -> JSONResponse:
    return JSONResponse(
        _sanitize_external_operation_payload(payload),
        status_code=status_code,
    )


def _external_operation_lifecycle_response(
    success: bool,
    *,
    status_code: int,
    **fields: Any,
) -> JSONResponse:
    return _external_operation_json_response(
        map_lifecycle_payload(success, **fields),
        status_code=status_code,
    )


def _map_lifecycle_response(
    success: bool,
    *,
    status_code: int,
    **fields: Any,
) -> JSONResponse:
    return JSONResponse(
        map_lifecycle_payload(success, **fields),
        status_code=status_code,
    )


def _map_mutation_status_code(resp: dict[str, Any], *, default: int = 400) -> int:
    if resp.get("success") is True:
        return 200
    reason_code = str(resp.get("reason_code") or "")
    if reason_code == "map_not_found":
        return 404
    if reason_code in {"active_map_conflict", "active_map_state_invalid", "target_exists",
                       "source_epoch_mismatch", "build_in_progress"}:
        return 409
    return default


def _source_edit_error(body: dict[str, Any]) -> str | None:
    epoch = body.get("expected_source_content_epoch")
    if isinstance(epoch, bool) or not isinstance(epoch, int) or epoch <= 0:
        return "A positive source content epoch is required."
    if not isinstance(body.get("operations"), list):
        return "Edit operations must be a list; an empty list copies the source."
    return None


def _customer_map_lifecycle_response(
    resp: dict[str, Any],
    *,
    name: str,
    status_code: int,
    success_message: str,
    failure_message: str,
    reason_code: str | None = None,
    **fields: Any,
) -> JSONResponse:
    """Project a native map mutation onto the public lifecycle envelope."""

    ok = resp.get("success") is True
    public_reason = str(reason_code or resp.get("reason_code") or "").strip()
    if re.fullmatch(r"[a-z][a-z0-9_]{0,63}", public_reason) is None:
        public_reason = ""
    return _map_lifecycle_response(
        ok,
        status_code=status_code,
        name=name,
        reason_code=public_reason or None,
        message=success_message if ok else failure_message,
        **fields,
    )


def _external_operation_service_response(
    resp: dict[str, Any],
    *,
    status_code: int,
    **defaults: Any,
) -> JSONResponse:
    payload = dict(resp)
    ok = payload.get("success") is True
    payload.pop("success", None)
    payload.pop("ok", None)
    payload.pop("schema_version", None)
    for key, value in defaults.items():
        payload.setdefault(key, value)
    return _external_operation_lifecycle_response(
        ok,
        status_code=status_code,
        **payload,
    )


def _mapd_http_request(gw: Any, cmd: dict[str, Any]) -> dict[str, Any]:
    """Map transport failures to the existing HTTP 503 response."""
    try:
        return mapd_request(gw, cmd)
    except RuntimeError as exc:
        raise HTTPException(status_code=503, detail=str(exc)) from exc


async def list_maps(gw: Any):
    resp = await asyncio.to_thread(
        _mapd_http_request, gw, {"action": "list_maps"}
    )
    if resp.get("success") is not True:
        return JSONResponse(
            status_code=503,
            content=GatewayErrorResponse(
                error="map_service_unavailable",
                message="Native mapd is unavailable.",
            ).model_dump(mode="json"),
        )
    active_candidate = str(resp.get("active") or "")
    active_target = (
        active_candidate if public_map_name_error(active_candidate) is None else ""
    )
    maps = []
    for item in resp.get("maps") if isinstance(resp.get("maps"), list) else []:
        if not isinstance(item, dict):
            continue
        name = str(item.get("name") or "")
        if public_map_name_error(name) is not None:
            continue
        if type(item.get("can_activate")) is not bool:
            return JSONResponse(
                status_code=503,
                content=GatewayErrorResponse(
                    error="map_service_contract_invalid",
                    message="Native mapd returned invalid can_activate.",
                ).model_dump(mode="json"),
            )
        record = item.get("record")
        content_epoch = record.get("content_epoch") if isinstance(record, dict) else None
        maps.append(
            {
                "name": name,
                "content_epoch": content_epoch,
                "has_pcd": bool(item.get("has_pcd")),
                "has_occupancy": bool(item.get("has_occupancy")),
                "has_octomap": bool(item.get("has_octomap")),
                "can_activate": item["can_activate"],
                "activation_blockers": [
                    str(blocker)
                    for blocker in (
                        item.get("activation_blockers")
                        if isinstance(item.get("activation_blockers"), list)
                        else []
                    )
                ],
                "map_evidence": str(item.get("map_evidence") or "none"),
                "state": (
                    state
                    if (state := str(item.get("state") or "").strip().upper())
                    in _PUBLIC_MAP_STATES
                    else None
                ),
                "is_active": bool(item.get("is_active")) or name == active_target,
                "size_mb": item.get("size_mb"),
                "patch_count": int(item.get("patch_count") or 0),
            }
        )
    return {
        "schema_version": 1,
        "maps": maps,
        "count": len(maps),
        "active": active_target,
        "ts": time.time(),
    }


def _positive_int(value: Any) -> int | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, int) and value > 0:
        return value
    return None


def _extract_save_map_prewarm_target(
    resp: Any,
    *,
    fallback_map_id: str = "",
    allow_implicit_succeeded: bool = False,
) -> tuple[str, str, int, str] | None:
    """Extract (map_id, map_path, content_epoch, map_frame) from a SUCCEEDED SaveMap response."""
    if not isinstance(resp, dict):
        return None
    status = next(
        (
            candidate
            for key in ("status", "operation", "job")
            if isinstance((candidate := resp.get(key)), dict)
        ),
        resp,
    )
    state = str(status.get("state") or resp.get("state") or "").strip().upper()
    if state != "SUCCEEDED" and not (allow_implicit_succeeded and state == ""):
        return None

    map_id = str(status.get("map_id") or resp.get("map_id") or fallback_map_id or "").strip()
    if not map_id or public_map_name_error(map_id) is not None:
        return None

    raw_map_dir = str(status.get("map_dir") or resp.get("map_dir") or "").strip()
    map_dir = Path(raw_map_dir) if raw_map_dir else nav_map_root() / map_id

    artifact_report = status.get("artifact_report") if isinstance(status.get("artifact_report"), dict) else {}
    source_report = status.get("source_report") if isinstance(status.get("source_report"), dict) else {}
    source_record = source_report.get("record") if isinstance(source_report.get("record"), dict) else {}

    raw_pcd = str(artifact_report.get("pcd") or "").strip()
    map_path = raw_pcd if raw_pcd.lower().endswith(".pcd") else str(map_dir / "map.pcd")

    content_epoch = next(
        (
            epoch
            for candidate in (
                status.get("content_epoch"),
                resp.get("content_epoch"),
                artifact_report.get("content_epoch"),
                source_report.get("content_epoch"),
                source_record.get("content_epoch"),
            )
            if (epoch := _positive_int(candidate)) is not None
        ),
        None,
    )
    if content_epoch is None:
        try:
            raw_epoch = (map_dir / ".content_epoch").read_text(encoding="utf-8").strip()
            parsed = int(raw_epoch)
            if parsed > 0:
                content_epoch = parsed
        except (OSError, ValueError):
            return None
    if content_epoch is None:
        return None

    raw_frame = (
        status.get("frame_id")
        or artifact_report.get("frame_id")
        or source_record.get("frame_id")
        or "map"
    )
    map_frame = normalize_frame_id(str(raw_frame)) or "map"
    return map_id, map_path, content_epoch, map_frame


def _claim_prewarm_slot(gw: Any, map_id: str, content_epoch: int) -> bool:
    """Return True once per (gw, map_id, content_epoch) to deduplicate SaveMap prewarm triggers."""
    with _PREWARM_DEDUP_LOCK:
        seen = getattr(gw, "_prewarmed_map_epochs", None)
        if not isinstance(seen, dict):
            seen = {}
            try:
                gw._prewarmed_map_epochs = seen
            except (AttributeError, TypeError):
                key = (id(gw), map_id, content_epoch)
                if key in _PREWARM_DEDUP_FALLBACK:
                    return False
                if len(_PREWARM_DEDUP_FALLBACK) >= _PREWARM_DEDUP_MAX:
                    _PREWARM_DEDUP_FALLBACK.pop(next(iter(_PREWARM_DEDUP_FALLBACK)))
                _PREWARM_DEDUP_FALLBACK[key] = None
                return True
        pair = (map_id, content_epoch)
        if pair in seen:
            return False
        if len(seen) >= _PREWARM_DEDUP_MAX:
            seen.pop(next(iter(seen)))
        seen[pair] = None
        return True


def _notify_map_save_voice(
    gw: Any,
    resp: Any,
    *,
    operation_id: str = "",
    fallback_map_id: str = "",
    allow_implicit_succeeded: bool = False,
    force_failed: bool = False,
) -> None:
    """Notify VoiceCueBridge once per terminal SaveMap outcome, independent of nav prewarm."""
    voice_bridge = getattr(gw, "_voice_cue_bridge", None)
    notify = getattr(voice_bridge, "notify_map_saved", None)
    if not callable(notify):
        return
    status = resp if isinstance(resp, dict) else {}
    if isinstance(resp, dict):
        status = next(
            (
                candidate
                for key in ("status", "operation", "job")
                if isinstance((candidate := resp.get(key)), dict)
            ),
            resp,
        )
    state = str(status.get("state") or (resp.get("state") if isinstance(resp, dict) else "") or "").strip().upper()
    if force_failed or state in {"FAILED", "ERROR"}:
        ok = False
    elif state == "SUCCEEDED" or (
        allow_implicit_succeeded and state == "" and isinstance(resp, dict) and resp.get("success") is True
    ):
        ok = True
    else:
        return

    job_id = str(
        operation_id
        or status.get("job_id")
        or status.get("operation_id")
        or (resp.get("operation_id") if isinstance(resp, dict) else "")
        or (resp.get("job_id") if isinstance(resp, dict) else "")
        or ""
    ).strip()
    dedup_key: tuple[str, bool] | None = None
    if job_id:
        dedup_key = (f"job:{job_id}", ok)
    else:
        map_id = str(
            status.get("map_id")
            or (resp.get("map_id") if isinstance(resp, dict) else "")
            or fallback_map_id
            or ""
        ).strip()
        epoch = _positive_int(status.get("content_epoch")) or (
            _positive_int(resp.get("content_epoch")) if isinstance(resp, dict) else None
        )
        if map_id and epoch is not None:
            dedup_key = (f"map:{map_id}:{epoch}", ok)

    if dedup_key is not None:
        with _PREWARM_DEDUP_LOCK:
            seen = getattr(gw, "_voice_map_save_notified", None)
            if not isinstance(seen, dict):
                seen = {}
                try:
                    gw._voice_map_save_notified = seen
                except (AttributeError, TypeError):
                    seen = None
            if seen is not None:
                if dedup_key in seen:
                    return
                if len(seen) >= _PREWARM_DEDUP_MAX:
                    seen.pop(next(iter(seen)))
                seen[dedup_key] = None
    try:
        notify(ok)
    except Exception:
        logger.debug("VoiceCueBridge notify_map_saved failed", exc_info=True)


def _maybe_trigger_save_map_prewarm(
    gw: Any,
    resp: Any,
    *,
    fallback_map_id: str = "",
    allow_implicit_succeeded: bool = False,
) -> None:
    """Best-effort async trigger to warm navd's .nav cache after SaveMap succeeds."""
    commands = navigation_commands(gw)
    prewarm = getattr(commands, "prewarm_map", None)
    if not callable(prewarm):
        return
    target = _extract_save_map_prewarm_target(
        resp,
        fallback_map_id=fallback_map_id,
        allow_implicit_succeeded=allow_implicit_succeeded,
    )
    if target is None:
        return
    map_id, map_path, content_epoch, map_frame = target
    if not _claim_prewarm_slot(gw, map_id, content_epoch):
        return

    def _dispatch() -> None:
        try:
            prewarm(
                map_path=map_path,
                map_id=map_id,
                map_content_epoch=content_epoch,
                map_frame=map_frame,
                reason="save_map_prewarm",
            )
        except Exception as exc:
            logger.debug(
                "best-effort nav prewarm skipped for map %r epoch %s: %s",
                map_id,
                content_epoch,
                exc,
            )

    threading.Thread(
        target=_dispatch,
        name=f"nav-prewarm-{map_id}",
        daemon=True,
    ).start()


async def get_operation(gw: Any, operation_id: str):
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
        {"action": "get_save_map_status", "job_id": operation_id},
    )
    if resp.get("success") is True:
        _notify_map_save_voice(gw, resp, operation_id=operation_id)
        _maybe_trigger_save_map_prewarm(gw, resp)
    return _external_operation_service_response(
        resp,
        status_code=200 if resp.get("success") is True else 404,
    )


async def save_map(gw: Any, body: MapSaveRequest):
    payload = body.model_dump()
    name = payload.get("name", "")
    if not name:
        name = "map_" + datetime.now().strftime("%Y%m%d_%H%M%S")
    err = public_map_name_error(name)
    if err is not None:
        return _external_operation_lifecycle_response(
            False,
            message=err,
            reason_code="invalid_map_name",
            status_code=400,
        )
    mode_controller = getattr(gw, "_mode_controller", None)
    if mode_controller is None and hasattr(gw, "_mode_controller") and navigation_commands(gw) is not None:
        from gateway.routes.mode import ensure_mode_controller

        mode_controller = ensure_mode_controller(gw)
    if mode_controller is not None:
        mode_state = mode_controller.current_mode()
        if not mode_state.map_save_allowed:
            return _external_operation_lifecycle_response(
                False,
                status_code=409,
                name=name,
                reason_code="map_save_not_allowed_in_mode",
                message=f"Map save requires mapping or live exploration mode (current mode: {mode_state.mode}).",
            )
    if product_control_owns_explore(gw):
        try:
            save_readiness = exploration_map_save_readiness(gw)
        except ExplorationRunError as exc:
            return _external_operation_lifecycle_response(
                False,
                status_code=exc.status_code,
                name=name,
                reason_code=exc.code,
                message=str(exc),
            )
        if not save_readiness["can_save"]:
            return _external_operation_lifecycle_response(
                False,
                status_code=409,
                name=name,
                reason_code=str(save_readiness["reason"]),
                message=str(save_readiness["message"]),
                exploration_run_id=save_readiness.get("exploration_run_id"),
                exploration_state=save_readiness.get("exploration_state"),
            )
    try:
        slam_profile = gw._get_slam_profile()
    except Exception:
        return _external_operation_lifecycle_response(
            False,
            status_code=503,
            name=name,
            reason_code="slam_profile_unavailable",
            message="Current SLAM profile is unavailable.",
        )
    capability = backend_capability_defaults(slam_profile)
    if capability.get("map_save_supported") is not True:
        return _external_operation_lifecycle_response(
            False,
            status_code=409,
            name=name,
            reason_code="map_save_unsupported",
            message=f"map save is not supported by SLAM backend: {slam_profile}",
            slam_profile=slam_profile,
            map_save_source=capability.get("map_save_source", "unknown"),
        )

    try:
        resp = await asyncio.to_thread(
            _mapd_http_request,
            gw,
            {
                "action": "save_map",
                "map_id": name,
                "slam_profile": slam_profile,
                "request_id": payload.get("request_id"),
                "auto_process": body.auto_process,
            },
        )
    except HTTPException as exc:
        _notify_map_save_voice(gw, {}, fallback_map_id=name, force_failed=True)
        return _external_operation_lifecycle_response(
            False,
            status_code=int(exc.status_code),
            name=name,
            reason_code="map_service_unavailable",
            message=str(exc.detail),
        )
    ok = resp.get("success") is True
    native_status = resp.get("status") if isinstance(resp.get("status"), dict) else {}
    operation_id = str(
        resp.get("operation_id")
        or resp.get("job_id")
        or native_status.get("job_id")
        or ""
    ).strip()
    accepted = bool(operation_id) and (
        resp.get("accepted") is True
        or str(resp.get("status") or "").strip().lower() == "running"
    )
    if accepted:
        accepted_payload = dict(resp)
        accepted_payload.pop("success", None)
        accepted_payload.pop("ok", None)
        accepted_payload["accepted"] = True
        accepted_payload["operation_id"] = operation_id
        if accepted_payload.get("reason_code") == "save_job_timeout":
            accepted_payload["reason_code"] = "save_job_in_progress"
        payload = map_lifecycle_payload(
            True,
            name=name,
            **accepted_payload,
        )
        # Accepted is neither terminal success nor terminal failure.
        payload["success"] = None
        return _external_operation_json_response(payload, status_code=202)
    if ok:
        _notify_map_save_voice(
            gw,
            resp,
            operation_id=operation_id,
            fallback_map_id=name,
            allow_implicit_succeeded=True,
        )
        _maybe_trigger_save_map_prewarm(
            gw,
            resp,
            fallback_map_id=name,
            allow_implicit_succeeded=True,
        )
    else:
        _notify_map_save_voice(
            gw,
            resp,
            operation_id=operation_id,
            fallback_map_id=name,
            force_failed=True,
        )
    message_lower = str(resp.get("message", "")).lower()
    status_code = 200 if ok else 409 if "unsupported" in message_lower or "not supported" in message_lower else 500
    return _external_operation_service_response(
        resp,
        status_code=status_code,
        name=name,
    )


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

    chunks_dir = nav_map_root() / name / ".chunks"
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
    preview_path = nav_map_root() / name / "preview.pcd"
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
    root = nav_map_root().resolve()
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


async def preview_map_edits_request(gw: Any, name: str, body: dict[str, Any]):
    error = public_map_name_error(name) or _source_edit_error(body)
    if error is not None:
        return _map_lifecycle_response(False, status_code=400, message=error)
    resp = await asyncio.to_thread(
        _mapd_http_request, gw,
        {"action": "preview_source_edits", "map_id": name,
         "expected_source_content_epoch": body["expected_source_content_epoch"],
         "operations": body["operations"]},
    )
    return _customer_map_lifecycle_response(
        resp, name=name, status_code=_map_mutation_status_code(resp),
        success_message="Point-cloud preview ready.",
        failure_message={
            "response_too_large": "清洗预览数据超过地图服务的响应上限。",
            "source_epoch_mismatch": "地图已更新，请重新打开后预览。",
            "invalid_operations": "清洗参数无效，请检查参数。",
            "build_in_progress": "地图正在处理，请稍后再预览。",
            "map_pcd_unreadable": "保存的点云无法读取。",
        }.get(str(resp.get("reason_code")), "点云清洗预览失败，请检查参数后重试。"),
        **{key: resp[key] for key in (
            "map_id", "source_content_epoch", "frame_id", "point_count", "removed_points", "added_points",
            "preview_points", "preview_removed", "preview_sample",
        ) if key in resp},
    )


async def save_edited_map_as_request(gw: Any, name: str, body: dict[str, Any]):
    target = body.get("name")
    for candidate in (name, target):
        error = public_map_name_error(candidate)
        if error is not None:
            return _map_lifecycle_response(False, status_code=400, message=error)
    error = _source_edit_error(body)
    if error is not None:
        return _map_lifecycle_response(False, status_code=400, message=error)
    resp = await asyncio.to_thread(
        _mapd_http_request, gw,
        {"action": "save_edited_source", "map_id": name, "new_map_id": target,
         "expected_source_content_epoch": body["expected_source_content_epoch"],
         "operations": body["operations"]},
    )
    return _customer_map_lifecycle_response(
        resp, name=target, status_code=_map_mutation_status_code(resp),
        success_message="Edited map saved. Navigation data must be rebuilt.",
        failure_message="Edited map could not be saved.",
        **{key: resp[key] for key in (
            "map_id", "source_map_id", "content_epoch", "source_content_epoch", "frame_id",
            "point_count", "removed_points", "saved_rays_preserved", "build_options", "replayed",
        ) if key in resp},
        activation_ready=False,
    )


async def set_no_go_request(gw: Any, name: str, body: NoGoRequest):
    error = public_map_name_error(name)
    if error:
        raise HTTPException(400, detail=error)
    result = await asyncio.to_thread(_mapd_http_request, gw, {
        "action": "set_no_go_region", "map_id": name,
        "expected_content_epoch": body.expected_content_epoch,
        "region": body.region.model_dump(exclude_defaults=True),
    })
    return JSONResponse(result, status_code=200 if result.get("success") else _map_mutation_status_code(result))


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
            render_minimap_cached,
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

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



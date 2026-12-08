"""Inspection route product APIs backed by native C++ adapters."""

from __future__ import annotations

import asyncio
import errno
import json
import logging
import math
import os
import re
import stat
import time
import uuid
from collections.abc import Mapping
from pathlib import Path
from typing import Any

from fastapi.responses import JSONResponse, Response

from gateway.maps.transport import active_map, mapd_request
from gateway.schemas import (
    GatewayErrorResponse,
    InspectionCommandResponse,
    InspectionEvidenceReviewRequest,
    InspectionGuidanceResponse,
    InspectionRouteListResponse,
    InspectionRouteRequest,
    InspectionRouteResponse,
    InspectionStatusResponse,
    InspectionTaskCommandResponse,
    InspectionTaskControlRequest,
    InspectionTaskListResponse,
    InspectionTaskReportResponse,
    InspectionTaskStartRequest,
    InspectionTaskStatusResponse,
)
from gateway.services.inspection.inspection_boundary import (
    InspectionBoundaryError,
    InspectionCommandRejected,
    invoke_inspection,
)
from gateway.services.inspection.inspection_guidance import build_inspection_guidance
from gateway.services.inspection.inspection_report import build_inspection_task_report
from gateway.services.inspection.inspection_task_lifecycle import (
    InspectionTaskJournalUnavailable,
    ensure_inspection_task_timeline,
)
from gateway.services.recording.recording import NativeRecordingError
from gateway.services.runtime.runtime_status import build_localization_status, runtime_identity
from runtime.contracts.inspection_evidence import (
    EvidenceIntegrityError,
    EvidenceValidationError,
    InspectionEvidenceResult,
    InspectionEvidenceStore,
)

_DEFAULT_EVIDENCE_STATUS_FILE = "/dev/shm/lingtu/inspection_evidence_status.json"
_DEFAULT_EVIDENCE_HEARTBEAT_MAX_AGE_S = 3.0
_ARTIFACT_INTEGRITY_ERRNOS = {errno.ENOENT, errno.ENOTDIR, errno.EISDIR, errno.ELOOP}
_DEFAULT_EVIDENCE_ROOT = "~/data/lingtu/inspection_evidence"
_EVIDENCE_ARTIFACT_KINDS = {"rgb", "pose", "detections"}
_LOGGER = logging.getLogger(__name__)



import sys


def _pkg():
    return sys.modules[__package__]

from .evidence import (
    _is_safe_artifact_name,
    _error,
    _native_error,
    _task_command_rejected,
    _resolve_map_id,
    _evidence_root,
    _evidence_store,
    _run_store_operation,
    _evidence_not_found,
    _evidence_integrity_error,
    _evidence_unavailable,
    _evidence_result,
    _artifact_records,
    _public_artifacts,
    _evidence_summary,
    _report_evidence_by_id,
    _read_evidence_artifact,
    _read_regular_file_bytes,
    _list_verified_evidence,
)
from .runtime_helpers import (
    _route_payload,
    _map_content_epoch,
    _normalize_route,
    _routes_from_native,
    _new_task_request_id,
    _start_runtime_binding,
    _control_runtime_conflict,
    _task_id_for_request,
    _run_native_task_command,
    _evidence_status_file,
    _evidence_heartbeat_max_age_s,
    _unready_evidence_worker,
    _read_evidence_worker_status,
    _public_evidence_worker_status,
    _route_evidence_actions,
    _validate_route_evidence_worker,
    list_routes,
    put_route,
    get_route,
    delete_route,
    list_tasks,
    start_task,
    control_task,
    task_report,
    get_task,
)

def register_inspection_routes(app, gw, *, profile: str = "full") -> None:
    if gw is None:
        return

    @app.get(
        "/api/v1/inspection/evidence",
        summary="List recent verified inspection evidence",
        responses={409: {"model": GatewayErrorResponse}},
    )
    async def list_inspection_evidence(limit: int = 20):
        return await asyncio.to_thread(_pkg()._list_verified_evidence, limit)

    @app.get(
        "/api/v1/inspection/evidence/{evidence_id}",
        summary="Read one verified inspection evidence manifest",
        responses={404: {"model": GatewayErrorResponse}, 409: {"model": GatewayErrorResponse}},
    )
    async def get_inspection_evidence(evidence_id: str):
        result = await asyncio.to_thread(_pkg()._evidence_result, evidence_id)
        if isinstance(result, JSONResponse):
            return result
        return {
            "schema_version": "lingtu.inspection.evidence.detail.v1",
            "ok": True,
            "evidence": _pkg()._evidence_summary(result),
            "ts": time.time(),
        }

    @app.post(
        "/api/v1/inspection/evidence/{evidence_id}/review",
        summary="Record a human inspection finding without changing task execution",
        responses={404: {"model": GatewayErrorResponse}, 409: {"model": GatewayErrorResponse}},
    )
    async def review_inspection_evidence(evidence_id: str, body: InspectionEvidenceReviewRequest):
        try:
            result = await asyncio.to_thread(
                _pkg().InspectionEvidenceStore(_pkg()._evidence_root()).review,
                evidence_id, verdict=body.verdict, note=body.note,
            )
        except FileNotFoundError:
            return _evidence_not_found()
        except EvidenceValidationError:
            return _evidence_not_found()
        except EvidenceIntegrityError as exc:
            return _evidence_integrity_error(exc)
        except OSError as exc:
            return _evidence_unavailable(exc)
        return {
            "schema_version": "lingtu.inspection.evidence.detail.v1",
            "ok": True,
            "evidence": _pkg()._evidence_summary(result),
            "ts": time.time(),
        }

    @app.get(
        "/api/v1/inspection/evidence/{evidence_id}/artifacts/{kind}",
        summary="Read one verified inspection evidence artifact",
        responses={
            400: {"model": GatewayErrorResponse},
            404: {"model": GatewayErrorResponse},
            409: {"model": GatewayErrorResponse},
            503: {"model": GatewayErrorResponse},
        },
    )
    async def get_inspection_evidence_artifact(evidence_id: str, kind: str):
        result = await asyncio.to_thread(_pkg()._evidence_result, evidence_id)
        if isinstance(result, JSONResponse):
            return result
        artifact = await asyncio.to_thread(_pkg()._read_evidence_artifact, result, kind)
        if isinstance(artifact, JSONResponse):
            return artifact
        payload, media_type = artifact
        return Response(content=payload, media_type=media_type)

    @app.get(
        "/api/v1/inspection/evidence/{evidence_id}/measurements/{sensor_id}",
        summary="Download one verified inspection measurement by sensor identity",
        responses={
            404: {"model": GatewayErrorResponse},
            409: {"model": GatewayErrorResponse},
            503: {"model": GatewayErrorResponse},
        },
    )
    async def get_inspection_evidence_measurement(evidence_id: str, sensor_id: str):
        result = await asyncio.to_thread(_pkg()._evidence_result, evidence_id)
        if isinstance(result, JSONResponse):
            return result
        artifact = await asyncio.to_thread(
            _pkg()._read_evidence_artifact, result, "measurement", sensor_id=sensor_id,
        )
        if isinstance(artifact, JSONResponse):
            return artifact
        payload, media_type = artifact
        return Response(content=payload, media_type=media_type)

    @app.get(
        "/api/v1/inspection/routes",
        summary="List native inspection routes for a map",
        response_model=InspectionRouteListResponse,
        responses={400: {"model": GatewayErrorResponse}, 503: {"model": GatewayErrorResponse}},
    )
    async def list_inspection_routes(map_id: str | None = None):
        return await list_routes(gw, map_id)

    @app.post(
        "/api/v1/inspection/routes",
        summary="Create or update a native inspection route",
        response_model=InspectionRouteResponse,
        responses={400: {"model": GatewayErrorResponse}, 503: {"model": GatewayErrorResponse}},
    )
    async def put_inspection_route(body: InspectionRouteRequest):
        return await put_route(gw, body)

    @app.get(
        "/api/v1/inspection/routes/{route_id}",
        summary="Read one native inspection route",
        response_model=InspectionRouteResponse,
        responses={
            400: {"model": GatewayErrorResponse},
            404: {"model": GatewayErrorResponse},
            503: {"model": GatewayErrorResponse},
        },
    )
    async def get_inspection_route(route_id: str, map_id: str | None = None):
        return await get_route(gw, route_id, map_id)

    @app.delete(
        "/api/v1/inspection/routes/{route_id}",
        summary="Delete one native inspection route",
        response_model=InspectionCommandResponse,
        responses={
            400: {"model": GatewayErrorResponse},
            404: {"model": GatewayErrorResponse},
            503: {"model": GatewayErrorResponse},
        },
    )
    async def delete_inspection_route(route_id: str, map_id: str | None = None):
        return await delete_route(gw, route_id, map_id)

    @app.get(
        "/api/v1/inspection/tasks",
        summary="List retained inspection task projections",
        response_model=InspectionTaskListResponse,
    )
    async def list_inspection_tasks(
        map_id: str | None = None,
        route_id: str | None = None,
        include_terminal: bool = False,
        limit: int = 20,
    ):
        return await list_tasks(gw, map_id, route_id, include_terminal, limit)

    @app.post(
        "/api/v1/inspection/tasks",
        status_code=202,
        summary="Submit a task-addressed native inspection route",
        response_model=InspectionTaskCommandResponse,
        responses={
            400: {"model": GatewayErrorResponse},
            409: {"model": GatewayErrorResponse},
            503: {"model": GatewayErrorResponse},
        },
    )
    async def start_inspection_task(body: InspectionTaskStartRequest):
        return await start_task(gw, body)

    async def _control_inspection_task(
        task_id: str,
        body: InspectionTaskControlRequest | None,
        *,
        action: str,
    ) -> InspectionTaskCommandResponse | JSONResponse:
        return await control_task(gw, task_id, body, action=action)

    @app.post(
        "/api/v1/inspection/tasks/{task_id}/pause",
        status_code=202,
        summary="Request pause for one native inspection task",
        response_model=InspectionTaskCommandResponse,
        responses={
            400: {"model": GatewayErrorResponse},
            409: {"model": GatewayErrorResponse},
            503: {"model": GatewayErrorResponse},
        },
    )
    async def pause_inspection_task(
        task_id: str,
        body: InspectionTaskControlRequest | None = None,
    ):
        return await _control_inspection_task(task_id, body, action="pause")

    @app.post(
        "/api/v1/inspection/tasks/{task_id}/resume",
        status_code=202,
        summary="Request resume for one native inspection task",
        response_model=InspectionTaskCommandResponse,
        responses={
            400: {"model": GatewayErrorResponse},
            409: {"model": GatewayErrorResponse},
            503: {"model": GatewayErrorResponse},
        },
    )
    async def resume_inspection_task(
        task_id: str,
        body: InspectionTaskControlRequest | None = None,
    ):
        return await _control_inspection_task(task_id, body, action="resume")

    @app.post(
        "/api/v1/inspection/tasks/{task_id}/cancel",
        status_code=202,
        summary="Request cancellation for one native inspection task",
        response_model=InspectionTaskCommandResponse,
        responses={
            400: {"model": GatewayErrorResponse},
            409: {"model": GatewayErrorResponse},
            503: {"model": GatewayErrorResponse},
        },
    )
    async def cancel_inspection_task(
        task_id: str,
        body: InspectionTaskControlRequest | None = None,
    ):
        return await _control_inspection_task(task_id, body, action="cancel")

    @app.get(
        "/api/v1/inspection/tasks/{task_id}/guidance",
        summary="Read presentation guidance for one inspection task",
        response_model=InspectionGuidanceResponse,
    )
    async def get_inspection_task_guidance(task_id: str):
        task = _pkg().ensure_inspection_task_timeline(gw).query(task_id)
        if task.get("found") is False:
            localization: dict[str, Any] = {}
            active_map_id = None
            active_map_content_epoch = None
        else:
            localization, active_map_id = await asyncio.gather(
                asyncio.to_thread(_pkg().build_localization_status, gw),
                asyncio.to_thread(_pkg().active_map, gw),
            )
            active_map_content_epoch = None
            if active_map_id:
                epoch = await asyncio.to_thread(_pkg()._map_content_epoch, gw, active_map_id)
                if isinstance(epoch, int) and not isinstance(epoch, bool):
                    active_map_content_epoch = epoch
        guidance = build_inspection_guidance(
            task,
            localization,
            active_map_id=active_map_id,
            active_map_content_epoch=active_map_content_epoch,
        )
        return {
            **guidance,
            "product_session_id": task.get("product_session_id"),
            "runtime": _pkg().runtime_identity(gw),
        }

    @app.get(
        "/api/v1/inspection/tasks/{task_id}/report",
        summary="Read the business result of one inspection task",
        response_model=InspectionTaskReportResponse,
        responses={
            404: {"model": GatewayErrorResponse},
            409: {"model": GatewayErrorResponse},
            503: {"model": GatewayErrorResponse},
        },
    )
    async def get_inspection_task_report(task_id: str):
        return await task_report(gw, task_id)

    @app.get(
        "/api/v1/inspection/tasks/{task_id}",
        summary="Read the fact-backed state of one inspection task",
        response_model=InspectionTaskStatusResponse,
    )
    async def get_inspection_task(task_id: str):
        return await get_task(gw, task_id)

    @app.get(
        "/api/v1/inspection/status",
        summary="Read native inspection store/status snapshot",
        response_model=InspectionStatusResponse,
        responses={503: {"model": GatewayErrorResponse}},
    )
    async def inspection_status():
        try:
            status = await asyncio.to_thread(_pkg()._run_store_operation, gw, "status")
        except InspectionBoundaryError as exc:
            return _native_error(exc)
        if not isinstance(status, dict):
            status = {"native_status": status}
        status = {
            **status,
            "evidence_worker": _public_evidence_worker_status(
                _read_evidence_worker_status()
            ),
        }
        return {
            "schema_version": "lingtu.inspection.v1",
            "ok": True,
            "status": status,
            "ts": time.time(),
        }

    from gateway.routes.inspection_schedules import register_inspection_schedule_routes
    from gateway.services.control.control_commands import ControlCommandService

    async def validate_scheduled_route(body):
        try:
            route = await asyncio.to_thread(_pkg()._run_store_operation, gw, "get", body.map_id, body.route_id)
        except InspectionBoundaryError as exc:
            return _native_error(exc)
        if route.get("revision") != body.revision:
            return _error(409, "inspection_route_revision_mismatch", "schedule requires the saved route revision")
        return None

    async def dispatch_scheduled_task(body):
        rejection = ControlCommandService(gw).motion_safety_rejection("start_inspection_task", body)
        if rejection is not None:
            return rejection
        return await start_inspection_task(body)

    if profile != "compact":
        register_inspection_schedule_routes(app, gw, dispatch_scheduled_task, validate_scheduled_route)

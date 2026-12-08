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

def _is_safe_artifact_name(value: str) -> bool:
    return (
        bool(value)
        and value not in {".", ".."}
        and "/" not in value
        and "\\" not in value
    )


def _error(
    status_code: int,
    code: str,
    message: str,
    *,
    detail: dict[str, Any] | None = None,
) -> JSONResponse:
    return JSONResponse(
        status_code=status_code,
        content=GatewayErrorResponse(
            error=code,
            message=message,
            detail=detail,
        ).model_dump(mode="json"),
    )


def _native_error(exc: Exception) -> JSONResponse:
    message = str(exc) or "native inspection adapter failed"
    lowered = message.lower()
    if "not found" in lowered and "library" not in lowered:
        return _error(404, "inspection_route_not_found", message)
    if "invalid" in lowered or "must" in lowered or "route point" in lowered:
        return _error(400, "inspection_route_invalid", message)
    return _error(503, "inspection_native_unavailable", message)


def _task_command_rejected(
    exc: Exception,
    *,
    action: str,
    task_id: str,
    request_id: str,
    recording_cleanup: dict[str, Any] | None = None,
) -> JSONResponse:
    """Return a retry-safe conflict when the live endpoint declines a task command."""

    return _error(
        409,
        "inspection_task_rejected",
        "native inspection endpoint rejected the task command",
        detail={
            "action": action,
            "task_id": task_id,
            "request_id": request_id,
            "native_reason": str(exc) or "inspection_task_rejected",
            **(
                {"recording_cleanup": recording_cleanup}
                if recording_cleanup is not None
                else {}
            ),
        },
    )


def _resolve_map_id(gw: Any, value: str | None) -> str | JSONResponse:
    requested = str(value or "").strip()
    if requested:
        return requested
    resolved = _pkg().active_map(gw)
    if resolved:
        return resolved
    return _error(
        400,
        "inspection_map_required",
        "map_id is required when no active map is selected",
    )


def _evidence_root() -> Path:
    return Path(os.environ.get("LINGTU_INSPECTION_EVIDENCE_DIR", _DEFAULT_EVIDENCE_ROOT))


def _evidence_store() -> _pkg().InspectionEvidenceStore:
    return _pkg().InspectionEvidenceStore(_pkg()._evidence_root())


def _run_store_operation(gw: Any, method: str, *args) -> Any:
    """Run one route-store operation through the assembled domain service."""

    try:
        if method == "list":
            operation, kwargs = "list_routes", {"map_id": args[0]}
        elif method == "put":
            operation, kwargs = "put_route", {"route": args[0]}
        elif method == "get":
            operation, kwargs = "get_route", {"map_id": args[0], "route_id": args[1]}
        elif method == "delete":
            operation, kwargs = "delete_route", {"map_id": args[0], "route_id": args[1]}
        elif method == "status":
            operation, kwargs = "status", {}
        else:
            raise KeyError(method)
    except (KeyError, IndexError) as exc:
        raise InspectionBoundaryError(f"unsupported inspection store operation: {method}") from exc
    return invoke_inspection(gw, operation, **kwargs)


def _evidence_not_found() -> JSONResponse:
    return _error(
        404,
        "inspection_evidence_not_found",
        "inspection evidence was not found",
    )


def _evidence_integrity_error(exc: Exception) -> JSONResponse:
    return _error(
        409,
        "inspection_evidence_integrity_failed",
        str(exc) or "inspection evidence integrity check failed",
    )


def _evidence_unavailable(exc: Exception) -> JSONResponse:
    return _error(
        503,
        "inspection_evidence_unavailable",
        "inspection evidence store is unavailable",
        detail={"reason": str(exc)},
    )


def _evidence_result(evidence_id: str) -> InspectionEvidenceResult | JSONResponse:
    try:
        return _evidence_store().get(evidence_id)
    except FileNotFoundError:
        return _evidence_not_found()
    except EvidenceValidationError:
        return _evidence_not_found()
    except EvidenceIntegrityError as exc:
        return _evidence_integrity_error(exc)
    except OSError as exc:
        return _evidence_unavailable(exc)


def _artifact_records(result: InspectionEvidenceResult) -> list[dict[str, Any]]:
    persistence = result.manifest.get("persistence")
    if not isinstance(persistence, dict):
        raise EvidenceIntegrityError("manifest persistence section is invalid")
    artifacts = persistence.get("artifacts")
    if not isinstance(artifacts, list):
        raise EvidenceIntegrityError("manifest artifacts must be an array")
    records: list[dict[str, Any]] = []
    for record in artifacts:
        if not isinstance(record, dict):
            raise EvidenceIntegrityError("artifact record must be an object")
        kind = record.get("kind")
        if not isinstance(kind, str):
            raise EvidenceIntegrityError("artifact kind is invalid")
        records.append(record)
    return records


def _public_artifacts(result: InspectionEvidenceResult) -> list[dict[str, Any]]:
    public: list[dict[str, Any]] = []
    for record in _artifact_records(result):
        item = {
            "kind": record.get("kind"),
            "media_type": record.get("media_type"),
            "bytes": record.get("bytes"),
        }
        if record.get("kind") == "measurement":
            item.update(
                modality=record["modality"],
                sensor_id=record["sensor_id"],
                metadata=record["metadata"],
                download_url=(
                    f"/api/v1/inspection/evidence/{result.request.request_id}"
                    f"/measurements/{record['sensor_id']}"
                ),
            )
        public.append({key: value for key, value in item.items() if value is not None})
    return public


def _evidence_summary(result: InspectionEvidenceResult) -> dict[str, Any]:
    summary = {
        "evidence_id": result.request.request_id,
        "request": result.request.to_dict(),
        "analysis": result.manifest.get("analysis", {}),
        "persistence": {
            key: value
            for key, value in dict(result.manifest.get("persistence", {})).items()
            if key != "artifacts"
        },
        "artifacts": _public_artifacts(result),
    }
    if "review" in result.manifest:
        summary["review"] = result.manifest["review"]
    return summary


def _report_evidence_by_id(task: dict[str, Any]) -> dict[str, dict[str, Any]]:
    """Verify every evidence ID referenced by retained native task facts."""

    evidence: dict[str, dict[str, Any]] = {}
    timeline = task.get("timeline")
    if not isinstance(timeline, list):
        return evidence
    for event in timeline:
        if not isinstance(event, dict) or int(event.get("kind", 0) or 0) != 5:
            continue
        evidence_id = str(event.get("evidence_id") or "").strip()
        if not evidence_id or evidence_id in evidence:
            continue
        result = _pkg()._evidence_result(evidence_id)
        if isinstance(result, InspectionEvidenceResult):
            evidence[evidence_id] = {
                "status": "VERIFIED",
                "summary": _pkg()._evidence_summary(result),
            }
        elif result.status_code == 409:
            evidence[evidence_id] = {
                "status": "INVALID",
                "reason": "evidence_integrity_failed",
            }
        elif result.status_code == 503:
            evidence[evidence_id] = {
                "status": "UNAVAILABLE",
                "reason": "evidence_store_unavailable",
            }
        else:
            evidence[evidence_id] = {
                "status": "MISSING",
                "reason": "evidence_not_found",
            }
    return evidence


def _read_evidence_artifact(
    result: InspectionEvidenceResult,
    kind: str,
    *,
    sensor_id: str | None = None,
) -> tuple[bytes, str] | JSONResponse:
    measurement = kind == "measurement" and sensor_id is not None
    if sensor_id is not None and not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]{0,127}", sensor_id):
        return _evidence_not_found()
    if kind not in _EVIDENCE_ARTIFACT_KINDS and not measurement:
        return _error(
            400,
            "inspection_evidence_artifact_kind_invalid",
            "inspection evidence artifact kind is invalid",
            detail={"kind": kind, "allowed": sorted(_EVIDENCE_ARTIFACT_KINDS)},
        )
    try:
        matching = [
            record for record in _artifact_records(result)
            if record.get("kind") == kind
            and (not measurement or record.get("sensor_id") == sensor_id)
        ]
        if not matching:
            return _evidence_not_found()
        if len(matching) != 1:
            raise EvidenceIntegrityError(f"ambiguous artifact identity: {kind}")
        record = matching[0]
        relative_path = record.get("path")
        if not isinstance(relative_path, str) or not _is_safe_artifact_name(relative_path):
            raise EvidenceIntegrityError("artifact path is invalid")
        artifact_path = result.evidence_dir / relative_path
        evidence_root = result.evidence_dir.resolve()
        try:
            artifact_stat = artifact_path.lstat()
        except OSError as exc:
            raise EvidenceIntegrityError(f"cannot stat artifact {kind}: {exc}") from exc
        if stat.S_ISLNK(artifact_stat.st_mode) or not stat.S_ISREG(artifact_stat.st_mode):
            raise EvidenceIntegrityError(f"artifact is not a regular file: {kind}")
        if artifact_path.resolve().parent != evidence_root:
            raise EvidenceIntegrityError("artifact path escaped the evidence directory")
        expected_bytes = record.get("bytes")
        if isinstance(expected_bytes, bool) or not isinstance(expected_bytes, int) or expected_bytes < 0:
            raise EvidenceIntegrityError(f"artifact byte count is invalid: {kind}")
        payload = _pkg()._read_regular_file_bytes(artifact_path)
        if len(payload) != expected_bytes:
            raise EvidenceIntegrityError(f"artifact byte count mismatch: {kind}")
        media_type = record.get("media_type")
        if not isinstance(media_type, str) or not media_type:
            media_type = "application/octet-stream"
        return payload, media_type
    except EvidenceIntegrityError as exc:
        return _evidence_integrity_error(exc)
    except OSError as exc:
        if exc.errno in _ARTIFACT_INTEGRITY_ERRNOS:
            return _evidence_integrity_error(exc)
        return _evidence_unavailable(exc)

def _read_regular_file_bytes(path: Path) -> bytes:
    flags = os.O_RDONLY
    if hasattr(os, "O_BINARY"):
        flags |= os.O_BINARY
    if hasattr(os, "O_NOFOLLOW"):
        flags |= os.O_NOFOLLOW
    descriptor = os.open(path, flags)
    try:
        file_stat = os.fstat(descriptor)
        if not stat.S_ISREG(file_stat.st_mode):
            raise EvidenceIntegrityError(f"artifact is not a regular file: {path.name}")
        with os.fdopen(descriptor, "rb") as handle:
            descriptor = -1
            return handle.read()
    finally:
        if descriptor >= 0:
            os.close(descriptor)


def _list_verified_evidence(limit: int) -> dict[str, Any] | JSONResponse:
    bounded_limit = min(100, max(1, int(limit)))
    try:
        store = _evidence_store()
        requests_dir = store.requests_dir
    except OSError as exc:
        return _evidence_unavailable(exc)
    evidence: list[dict[str, Any]] = []
    integrity_failures = 0
    candidates: list[Path] = []
    try:
        if requests_dir.exists():
            candidates = sorted(
                [path for path in requests_dir.iterdir() if not path.name.startswith(".")],
                key=lambda path: path.lstat().st_mtime,
                reverse=True,
            )
    except OSError as exc:
        return _evidence_unavailable(exc)
    for candidate in candidates:
        if len(evidence) >= bounded_limit:
            break
        try:
            result = store.get(candidate.name)
        except (FileNotFoundError, EvidenceValidationError):
            continue
        except EvidenceIntegrityError:
            integrity_failures += 1
            continue
        except OSError as exc:
            return _evidence_unavailable(exc)
        evidence.append(_pkg()._evidence_summary(result))
    return {
        "schema_version": "lingtu.inspection.evidence.list.v1",
        "ok": True,
        "count": len(evidence),
        "limit": bounded_limit,
        "integrity_failures": integrity_failures,
        "evidence": evidence,
        "ts": time.time(),
    }



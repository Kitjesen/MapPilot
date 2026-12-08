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
from .handlers import register_inspection_routes

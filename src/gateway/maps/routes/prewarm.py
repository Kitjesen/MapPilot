"""Save-map voice cue and background navigation prewarm helpers."""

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

_PREWARM_DEDUP_LOCK = threading.Lock()
_PREWARM_DEDUP_FALLBACK: dict[tuple[int, str, int], None] = {}
_PREWARM_DEDUP_MAX = 256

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

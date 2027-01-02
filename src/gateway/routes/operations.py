"""Localization operation helpers retained for gRPC SDK parity.

Primary operational HTTP routes are owned by pure-Rust `lingtu_gateway`.
"""

from __future__ import annotations

import asyncio
import logging
import time
from collections.abc import Mapping
from typing import Any

from gateway.maps.transport import mapd_request, safe_map_name
from gateway.schemas import LocalizationRelocalizationRequest
from gateway.services.native_control import endpoint_only_enabled
from runtime.contracts.products import product_name

logger = logging.getLogger(__name__)


def _current_runtime_product(gw: Any) -> str | None:
    plan = getattr(gw, "_compiled_run_plan", None)
    raw_product = (
        getattr(plan, "product", None)
        if plan is not None
        else getattr(gw, "_compiled_product", None)
    )
    product = str(raw_product or "").strip()
    if not product:
        return None
    try:
        return product_name(product)
    except ValueError:
        return None


def _externally_owned_product(gw: Any) -> str | None:
    plan = getattr(gw, "_compiled_run_plan", None)
    if plan is not None:
        if str(getattr(plan, "process_control", "") or "").strip() != "systemd":
            return None
        return _current_runtime_product(gw) or ""
    try:
        return (_current_runtime_product(gw) or "") if endpoint_only_enabled(gw) else None
    except ValueError:
        return _current_runtime_product(gw) or ""


def _external_product_map_guard(
    gw: Any,
    *,
    current_product: str,
    requested_map: str,
) -> tuple[str, dict[str, Any] | None]:
    try:
        response = mapd_request(gw, {"action": "get_active_map"})
    except Exception as exc:
        logger.warning("mapd active-map query failed: %s", exc)
        response = {}
    active_map = str(response.get("active") or "").strip() if response.get("success") is True else ""
    resolved_map = active_map if requested_map == "active" else requested_map
    if resolved_map and active_map == resolved_map:
        return resolved_map, None
    return resolved_map, {
        "reason_code": "product_map_switch_required",
        "current_product": current_product,
        "current_map": active_map or None,
        "requested_map": resolved_map or requested_map or None,
    }


def _operation_payload(success: bool, **fields: Any) -> dict[str, Any]:
    payload = {
        "schema_version": 1,
        "ok": bool(success),
        "success": bool(success),
        "ts": time.time(),
    }
    payload.update({key: value for key, value in fields.items() if value is not None})
    return payload


def _localization_operation_response(
    success: bool,
    *,
    status_code: int,
    **fields: Any,
) -> Any:
    from fastapi.responses import JSONResponse

    return JSONResponse(
        _operation_payload(success, **fields),
        status_code=status_code,
    )


def _relocalization_service_unavailable_response(gw) -> Any | None:
    if gw.localization.available:
        return None
    return _localization_operation_response(
        False,
        message="relocalization service unavailable",
        status_code=503,
    )


def _field_product_map_guard_response(
    gw: Any,
    map_name: str,
) -> tuple[str, Any | None]:
    """Keep field SLAM control aligned with ProductControl's active map."""

    current_product = _externally_owned_product(gw)
    if current_product is None:
        return map_name, None
    resolved_map, blocker = _external_product_map_guard(
        gw,
        current_product=current_product,
        requested_map=map_name,
    )
    if blocker is None:
        return resolved_map, None
    return resolved_map, _localization_operation_response(
        False,
        message="ProductControl must switch the active map before field relocalization",
        details=blocker,
        status_code=409,
    )


def localization_map_id(gw: Any, map_name: str) -> tuple[str, Any | None]:
    name_error = safe_map_name(map_name)
    if name_error is not None:
        return map_name, _localization_operation_response(
            False,
            message=name_error,
            status_code=400,
        )
    resolved_map, map_guard_response = _field_product_map_guard_response(gw, map_name)
    if map_guard_response is not None:
        return resolved_map, map_guard_response
    try:
        record = mapd_request(
            gw,
            {"action": "get_record", "map_id": resolved_map},
        )
    except Exception as exc:
        return resolved_map, _localization_operation_response(
            False,
            message=str(exc),
            status_code=503,
        )
    if record.get("success") is not True:
        return resolved_map, _localization_operation_response(
            False,
            map_name=resolved_map,
            message=f"Map unavailable: {resolved_map}",
            status_code=404,
        )
    return resolved_map, None


async def relocalize(gw: Any, body: LocalizationRelocalizationRequest):
    request = (
        body
        if isinstance(body, LocalizationRelocalizationRequest)
        else LocalizationRelocalizationRequest.model_validate(body)
    )
    map_id, map_response = await asyncio.to_thread(localization_map_id, gw, request.map_name)
    if map_response is not None:
        return map_response
    unavailable_response = _relocalization_service_unavailable_response(gw)
    if unavailable_response is not None:
        return unavailable_response

    try:
        if request.mode == "global":
            # BBS alone can take 30 seconds, before refinement and DDS delivery.
            result = await asyncio.to_thread(
                gw.localization.trigger_global_relocalize, timeout_s=45.0,
            )
        else:
            if request.initial_pose is None:
                return _localization_operation_response(
                    False,
                    map_name=map_id,
                    mode=request.mode,
                    request_id=request.request_id,
                    message="seeded relocalization requires an initial pose",
                    status_code=400,
                )
            result = await asyncio.to_thread(
                gw.localization.relocalize_saved_map,
                map_id,
                request.initial_pose.x,
                request.initial_pose.y,
                request.initial_pose.yaw,
                z=request.initial_pose.z,
                timeout_s=30.0,
            )
        voice_bridge = getattr(gw, "_voice_cue_bridge", None)
        notify_reloc = getattr(voice_bridge, "notify_relocalized", None)
        if result.timed_out:
            if callable(notify_reloc):
                notify_reloc(False)
            return _localization_operation_response(
                False,
                map_name=map_id,
                mode=request.mode,
                request_id=request.request_id,
                message=result.message,
                status_code=504,
            )
        ok = result.success
        release_error = ""
        if ok:
            controller = getattr(gw, "_mode_controller", None)
            notify_ok = getattr(controller, "notify_relocalization_succeeded", None)
            if callable(notify_ok):
                try:
                    released = await asyncio.to_thread(
                        notify_ok, reason=f"manual_relocalize:{request.mode}"
                    )
                    if released is False or (
                        isinstance(released, Mapping) and released.get("accepted") is False
                    ):
                        ok = False
                        release_error = str(
                            released.get("reason")
                            if isinstance(released, Mapping)
                            else "navd_hold_release_failed"
                        )
                    elif getattr(released, "relocalization_pending", False):
                        ok = False
                        release_error = str(
                            getattr(released, "last_error", None)
                            or "navd_hold_release_failed"
                        )
                except Exception as exc:
                    ok = False
                    release_error = str(exc) or "navd_hold_release_failed"
        if callable(notify_reloc):
            notify_reloc(ok)
        quality = result.quality
        if quality is None and ok:
            quality = float(getattr(gw, "_icp_quality", 0.0))
        if release_error:
            return _localization_operation_response(
                False,
                map_name=map_id,
                mode=request.mode,
                request_id=request.request_id,
                message=f"Relocalized but failed to release navigation hold: {release_error}",
                status_code=503,
            )
        return _operation_payload(
            ok,
            map_name=map_id,
            mode=request.mode,
            request_id=request.request_id,
            message=result.message if not ok else f"Relocalized to {map_id}",
            quality=quality,
            details=dict(result.details),
        )
    except Exception as exc:
        voice_bridge = getattr(gw, "_voice_cue_bridge", None)
        notify_reloc = getattr(voice_bridge, "notify_relocalized", None)
        if callable(notify_reloc):
            notify_reloc(False)
        return _localization_operation_response(
            False,
            map_name=map_id,
            mode=request.mode,
            request_id=request.request_id,
            message=str(exc),
            status_code=500,
        )



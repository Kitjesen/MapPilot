"""Shared motion-stop operations for external transports."""

from __future__ import annotations

import logging
import time
from collections.abc import Callable, Mapping
from typing import Any

from gateway.navigation.commands import CommandBoundaryError
from gateway.schemas import StopRequest
from gateway.services.control.control_commands import ControlCommandService
from gateway.services.control.native_control import (
    clear_estop,
    estop,
)
from gateway.services.control.native_control import status_is_fresh as native_control_status_is_fresh
from gateway.services.control.native_control import stop as native_stop
from gateway.services.runtime.native_status import read_navigation_status
from gateway.services.runtime.safety_status import safety_stop_active

logger = logging.getLogger(__name__)


def cancel_active_tasks_for_estop(gw: Any, *, reason: str = "estop") -> None:
    """Cancel active Agent turns/approvals and VisualServo follow on E-stop."""

    modules = getattr(gw, "_all_modules", None)
    if not isinstance(modules, Mapping):
        return
    for module_name, method_name in (
        ("AgentPlannerModule", "cancel_all_for_estop"),
        ("VisualServoModule", "cancel_for_estop"),
    ):
        module = modules.get(module_name)
        cancel_fn = getattr(module, method_name, None) if module is not None else None
        if not callable(cancel_fn):
            continue
        try:
            cancel_fn(reason=reason)
        except TypeError:
            try:
                cancel_fn(reason)
            except Exception:
                logger.warning("E-stop cancel on %s failed", module_name, exc_info=True)
        except Exception:
            logger.warning("E-stop cancel on %s failed", module_name, exc_info=True)


def reconcile_gw_estop_mode(gw: Any, active: bool) -> None:
    """Sync Gateway's legacy _mode latch with authoritative native navd E-stop state."""

    lock = getattr(gw, "_state_lock", None)
    if lock is not None:
        with lock:
            current = str(getattr(gw, "_mode", "") or "").strip().lower()
            if active and current != "estop":
                gw._mode = "estop"
            elif not active and current == "estop":
                gw._mode = "manual"
    else:
        current = str(getattr(gw, "_mode", "") or "").strip().lower()
        if active and current != "estop":
            gw._mode = "estop"
        elif not active and current == "estop":
            gw._mode = "manual"


def reconcile_estop_state(
    gw: Any,
    *,
    native_status: Mapping[str, Any] | None = None,
) -> tuple[bool, Any]:
    """Derive E-stop truth from fresh native navd state and reconcile gw._mode."""

    snapshot = native_status if native_status is not None else read_navigation_status()
    if native_control_status_is_fresh(snapshot):
        assert isinstance(snapshot, Mapping)
        authority = snapshot.get("control_authority")
        active_source = str(snapshot.get("active_cmd_source") or "").strip().lower()
        active = (
            (isinstance(authority, Mapping) and authority.get("estop_latched") is True)
            or active_source == "estop"
        )
        reconcile_gw_estop_mode(gw, active)
        return active, snapshot.get("stamp_s")

    lock = getattr(gw, "_state_lock", None)
    if lock is not None:
        with lock:
            safety = getattr(gw, "_navigation_state", None)
            mode = str(getattr(gw, "_mode", "") or "").strip().lower()
    else:
        safety = getattr(gw, "_navigation_state", None)
        mode = str(getattr(gw, "_mode", "") or "").strip().lower()

    timestamp: Any = None
    if isinstance(safety, Mapping):
        timestamp = safety.get("timestamp", safety.get("_ts", safety.get("ts")))
        if native_control_status_is_fresh({"stamp_s": timestamp}):
            active = safety_stop_active(safety)
            reconcile_gw_estop_mode(gw, active)
            return active, timestamp

    active = safety_stop_active(safety) or mode == "estop"
    if timestamp is None:
        timestamp = getattr(gw, "_estop_timestamp", None)
    return active, timestamp


def is_estop_active(gw: Any) -> bool:
    """Return whether E-stop is currently latched (preferring fresh native navd state)."""

    active, _ = reconcile_estop_state(gw)
    return active


def _run(
    gw: Any,
    name: str,
    body: StopRequest | None,
    publish: Callable[[], dict[str, Any]],
    message: str,
):
    try:
        return gw._run_control_command(name, body, publish)
    except CommandBoundaryError as exc:
        reason = str(exc)
        commands = ControlCommandService(gw)
        return commands.rejected_response(
            name,
            body,
            error="native_command_rejected",
            message=message,
            detail=commands.command_error_detail(
                reason_code="native_command_rejected",
                reason=reason,
                source="native_navigation_command_ack",
                blockers=[reason],
            ),
        )


def stop(gw: Any, body: StopRequest | None = None):
    def publish() -> dict[str, Any]:
        request_id = body.request_id if body is not None else None
        wrote_dds = estop(gw, "rest_emergency_stop", request_id=request_id)
        cancel_active_tasks_for_estop(gw, reason="estop")
        if not wrote_dds:
            raise CommandBoundaryError("native stop command boundary is unavailable")
        timestamp = time.time()
        lock = getattr(gw, "_state_lock", None)
        if lock is not None:
            with lock:
                gw._mode = "estop"
                gw._estop_timestamp = timestamp
        else:
            gw._mode = "estop"
            gw._estop_timestamp = timestamp
        return {
            "accepted": True,
            "status": "stopped",
            "stage": "native_acknowledged",
            "dds": wrote_dds,
            "native_control": "estop",
        }

    return _run(gw, "stop", body, publish, "Native navigation endpoint did not acknowledge the stop command.")


def stop_motion(gw: Any, body: StopRequest):
    def publish() -> dict[str, Any]:
        wrote_dds = native_stop(gw, "operator_stop", request_id=body.request_id)
        if not wrote_dds:
            raise CommandBoundaryError("native motion stop boundary is unavailable")
        return {
            "accepted": True,
            "status": "stop_requested",
            "stage": "native_acknowledged",
            "dds": wrote_dds,
            "native_control": "stop_motion",
        }

    return _run(gw, "motion_stop", body, publish, "Native navigation endpoint did not acknowledge the motion stop.")


def clear_emergency_stop(gw: Any, body: StopRequest | None = None):
    def publish() -> dict[str, Any]:
        request_id = body.request_id if body is not None else None
        wrote_dds = clear_estop(gw, "operator_reset", request_id=request_id)
        if not wrote_dds:
            raise CommandBoundaryError("native estop reset boundary is unavailable")
        with gw._state_lock:
            if gw._mode == "estop":
                gw._mode = "manual"
        return {
            "accepted": True,
            "status": "estop_cleared",
            "stage": "native_acknowledged",
            "dds": wrote_dds,
            "mode": gw._mode,
        }

    return _run(gw, "estop_reset", body, publish, "Native navigation endpoint did not acknowledge emergency-stop reset.")

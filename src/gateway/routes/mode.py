"""Direct online mode-switching HTTP routes on GatewayModule (port 5050)."""

from __future__ import annotations

import asyncio
import logging
import os
from collections.abc import Mapping
from typing import TYPE_CHECKING, Any

from fastapi import FastAPI
from fastapi import Request as HttpRequest
from fastapi.responses import JSONResponse

from gateway.maps.transport import mapd_request
from gateway.navigation.commands import navigation_commands

if TYPE_CHECKING:
    from lingtu.mode_controller import ModeState, RuntimeModeController

logger = logging.getLogger(__name__)

_ACTIVE_MAP_SAVE_STATES = frozenset({"WAITING_SNAPSHOT", "QUEUED", "RUNNING"})


def _assert_gateway_map_save_idle(gw: Any) -> None:
    """Check mapd SaveMap operations in-process without loopback HTTP."""

    try:
        response = mapd_request(gw, {"action": "list_operations", "limit": 1000})
    except Exception:
        # When maps.service is absent in a unit test or minimal sim, do not block teleop switches.
        return
    if not isinstance(response, Mapping):
        return
    operations = response.get("operations")
    if not isinstance(operations, list):
        return
    active: list[str] = []
    for op in operations:
        if not isinstance(op, Mapping):
            continue
        state = str(op.get("state") or "").strip().upper()
        if state in _ACTIVE_MAP_SAVE_STATES:
            op_id = str(op.get("operation_id") or "unknown")
            active.append(f"{op_id}:{state}")
    if active:
        from lingtu.mode_controller import ModeSwitchError

        raise ModeSwitchError(
            "map_save_in_progress",
            f"Mode switch blocked by active SaveMap operations ({', '.join(active)})",
            status_code=409,
        )


def _stop_gateway_exploration(gw: Any, reason: str) -> None:
    if getattr(gw, "_exploring", False):
        end_fn = getattr(gw, "_end_exploration", None)
        if callable(end_fn):
            end_fn()


def _stop_gateway_visual_servo(gw: Any, reason: str) -> None:
    modules = getattr(gw, "_all_modules", None)
    servo = modules.get("VisualServoModule") if isinstance(modules, Mapping) else None
    cancel_fn = getattr(servo, "cancel_for_mode_switch", None)
    if callable(cancel_fn):
        cancel_fn(reason)


def _broadcast_mode_change(gw: Any, state: ModeState) -> None:
    try:
        gw.push_event({"type": "mode", "data": state.to_dict()})
        if state.switching:
            return
        from gateway.services.session_view import refresh_session_projection, session_snapshot

        refresh_session_projection(gw)
        gw.push_event({"type": "session", "data": session_snapshot(gw)})
    except Exception:
        logger.debug("Failed to broadcast mode change event", exc_info=True)


def ensure_mode_controller(gw: Any) -> RuntimeModeController:
    """Return or lazily construct the Gateway-owned RuntimeModeController."""

    existing = getattr(gw, "_mode_controller", None)
    if existing is not None and callable(getattr(existing, "switch_mode", None)):
        return existing

    from lingtu.mode_controller import (
        DEFAULT_MODE,
        DEFAULT_PROFILE,
        MODES,
        PROFILES,
        RuntimeModeController,
    )

    raw_env = str(getattr(gw, "_compiled_env", None) or os.environ.get("LINGTU_ENV") or "real").strip().lower()
    env = raw_env if raw_env in {"real", "sim"} else "real"

    raw_profile = str(os.environ.get("LINGTU_PROFILE") or DEFAULT_PROFILE).strip().lower()
    profile = raw_profile if raw_profile in PROFILES else DEFAULT_PROFILE

    compiled_product = str(getattr(gw, "_compiled_product", "") or "").strip().lower()
    initial_mode = compiled_product if compiled_product in MODES else DEFAULT_MODE
    session_id = str(getattr(gw, "_compiled_product_session_id", "") or "persistent").strip() or "persistent"

    controller = RuntimeModeController(
        env=env,
        profile=profile,
        session_id=session_id,
        initial_mode=initial_mode,
        nav_commands_provider=lambda: navigation_commands(gw),
        map_save_check=lambda: _assert_gateway_map_save_idle(gw),
        explore_stop=lambda reason: _stop_gateway_exploration(gw, reason),
        visual_servo_stop=lambda reason: _stop_gateway_visual_servo(gw, reason),
        on_mode_changed=lambda state: _broadcast_mode_change(gw, state),
    )
    gw._mode_controller = controller
    return controller


def register_mode_routes(app: FastAPI, gw: Any) -> None:
    """Register direct /api/v1/mode routes on the persistent Gateway app."""

    @app.get("/api/v1/mode", summary="Current runtime mode and capabilities")
    async def mode_status():
        controller = ensure_mode_controller(gw)
        commands_available = getattr(controller, "commands_available", None)
        available = bool(commands_available()) if callable(commands_available) else True
        return {"available": available, **controller.current_mode().to_dict()}

    @app.post("/api/v1/mode/switch", summary="Switch active runtime mode online")
    async def mode_switch(request: HttpRequest):
        try:
            body = await request.json()
        except ValueError:
            return JSONResponse(
                {"ok": False, "error": "invalid_json", "message": "Invalid JSON request"},
                status_code=400,
            )
        if not isinstance(body, dict):
            return JSONResponse(
                {"ok": False, "error": "invalid_body", "message": "Expected a JSON object"},
                status_code=400,
            )

        mode = body.get("mode")
        if not isinstance(mode, str) or not mode.strip():
            return JSONResponse(
                {"ok": False, "error": "mode_required", "message": "mode field is required"},
                status_code=400,
            )

        map_name = body.get("map_name")
        if map_name is None and "map" in body:
            map_name = body.get("map")
        initial_pose = body.get("initial_pose")
        teleop_avoid = body.get("teleop_avoid")
        reset_map = bool(body.get("reset_map", False))
        reason = str(body.get("reason") or "operator_switch")

        controller = ensure_mode_controller(gw)
        from lingtu.mode_controller import ModeSwitchError

        try:
            state = await asyncio.to_thread(
                controller.switch_mode,
                mode,
                map_name=map_name,
                initial_pose=initial_pose,
                teleop_avoid=teleop_avoid,
                reset_map=reset_map,
                reason=reason,
            )
        except ModeSwitchError as exc:
            return JSONResponse(exc.to_dict(), status_code=exc.status_code)
        return {"ok": True, **state.to_dict()}

    @app.post("/api/v1/mode/stop", summary="Stop active task and return to safe teleop_avoid standby")
    async def mode_stop(request: HttpRequest):
        reason = "operator_stop"
        try:
            raw = await request.body()
            if raw:
                body = await request.json()
                if isinstance(body, dict) and body.get("reason"):
                    reason = str(body["reason"])
        except ValueError:
            return JSONResponse(
                {"ok": False, "error": "invalid_json", "message": "Invalid JSON request"},
                status_code=400,
            )

        controller = ensure_mode_controller(gw)
        from lingtu.mode_controller import ModeSwitchError

        try:
            state = await asyncio.to_thread(controller.stop_to_standby, reason=reason)
        except ModeSwitchError as exc:
            return JSONResponse(exc.to_dict(), status_code=exc.status_code)
        return {"ok": True, **state.to_dict()}


__all__ = ["ensure_mode_controller", "register_mode_routes"]

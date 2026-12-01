"""Direct online mode-switching HTTP routes on GatewayModule (port 5050)."""

from __future__ import annotations

import asyncio
import json
import logging
import os
import threading
import time
from collections.abc import Mapping
from typing import TYPE_CHECKING, Any

from fastapi import FastAPI
from fastapi import Request as HttpRequest
from fastapi.responses import JSONResponse

from gateway.maps.transport import mapd_request
from gateway.navigation.commands import navigation_commands
from gateway.services.stop import is_estop_active

if TYPE_CHECKING:
    from lingtu.mode_controller import ModeState, RuntimeModeController

logger = logging.getLogger(__name__)

_ACTIVE_MAP_SAVE_STATES = frozenset({"WAITING_SNAPSHOT", "QUEUED", "RUNNING"})
_MODE_CONTROLLER_INIT_LOCK = threading.Lock()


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
    from gateway.services.exploration import stop_active_exploration

    stop_active_exploration(gw, reason=reason)


def _stop_gateway_visual_servo(gw: Any, reason: str) -> None:
    modules = getattr(gw, "_all_modules", None)
    servo = modules.get("VisualServoModule") if isinstance(modules, Mapping) else None
    cancel_fn = getattr(servo, "cancel_for_mode_switch", None)
    if callable(cancel_fn):
        cancel_fn(reason)


def _mode_payload(controller: Any, state: ModeState, gw: Any | None = None) -> dict[str, Any]:
    commands_available = getattr(controller, "commands_available", None)
    available = bool(commands_available()) if callable(commands_available) else True
    payload = {"available": available, **state.to_dict()}
    if gw is not None:
        try:
            from gateway.services.control_state import build_control_state

            payload["control_state"] = build_control_state(gw)
        except Exception:
            logger.debug("Failed to attach control_state to mode payload", exc_info=True)
    return payload


def mode_status_payload(gw: Any) -> dict[str, Any]:
    """Return the GET /api/v1/mode payload shape for routes and state snapshots."""

    controller = ensure_mode_controller(gw)
    return _mode_payload(controller, controller.current_mode(), gw=gw)


def _broadcast_mode_change(gw: Any, state: ModeState) -> None:
    try:
        controller = getattr(gw, "_mode_controller", None)
        payload = _mode_payload(controller, state, gw=gw) if controller is not None else state.to_dict()
        gw.push_event({"type": "mode", "data": payload})
        zenoh_bridge = getattr(gw, "_zenoh_bridge", None)
        if zenoh_bridge is not None:
            zenoh_bridge.notify_state_changed()
        if state.switching:
            return
        voice_bridge = getattr(gw, "_voice_cue_bridge", None)
        if voice_bridge is not None:
            voice_bridge.notify_mode(state.mode)
        from gateway.services.session_view import refresh_session_projection, session_snapshot

        refresh_session_projection(gw)
        gw.push_event({"type": "session", "data": session_snapshot(gw)})
    except Exception:
        logger.debug("Failed to broadcast mode change event", exc_info=True)


def _recover_live_mode(
    gw: Any,
    default_mode: str,
    *,
    env: str | None = None,
) -> tuple[str, str | None]:
    """Recover live mode and map from resident slamd/mapd after a Gateway-only restart."""

    from lingtu.mode_controller import resolve_slam_status_path

    slam_path = resolve_slam_status_path(env=env)
    try:
        stat = slam_path.stat()
        if time.time() - stat.st_mtime > 15.0:
            return default_mode, None
        slam = json.loads(slam_path.read_text(encoding="utf-8"))
    except (OSError, ValueError, json.JSONDecodeError):
        return default_mode, None
    if not isinstance(slam, Mapping) or slam.get("alive") is not True:
        return default_mode, None
    slam_mode = str(slam.get("mode") or "").strip().lower()
    if slam_mode == "localization":
        from gateway.maps.transport import active_map as read_active_map

        active = read_active_map(gw)
        if active:
            return "nav", active
    elif slam_mode == "mapping":
        gm = slam.get("global_mapping")
        gm_state = str(gm.get("state") or "").strip().lower() if isinstance(gm, Mapping) else ""
        if gm_state != "odometry_only":
            return "map", None
    return default_mode, None


def ensure_mode_controller(gw: Any) -> RuntimeModeController:
    """Return or construct the Gateway-owned RuntimeModeController safely."""

    existing = getattr(gw, "_mode_controller", None)
    if existing is not None and callable(getattr(existing, "switch_mode", None)):
        return existing

    with _MODE_CONTROLLER_INIT_LOCK:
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
        initial_map_name: str | None = None
        if compiled_product in {"", DEFAULT_MODE} and navigation_commands(gw) is not None:
            initial_mode, initial_map_name = _recover_live_mode(gw, initial_mode, env=env)
        session_id = str(getattr(gw, "_compiled_product_session_id", "") or "persistent").strip() or "persistent"

        controller = RuntimeModeController(
            env=env,
            profile=profile,
            session_id=session_id,
            initial_mode=initial_mode,
            initial_map_name=initial_map_name,
            nav_commands_provider=lambda: navigation_commands(gw),
            map_save_check=lambda: _assert_gateway_map_save_idle(gw),
            estop_check=lambda: is_estop_active(gw),
            explore_stop=lambda reason: _stop_gateway_exploration(gw, reason),
            visual_servo_stop=lambda reason: _stop_gateway_visual_servo(gw, reason),
            on_mode_changed=lambda state: _broadcast_mode_change(gw, state),
        )
        gw._mode_controller = controller
        return controller


def follow_mode_blocker(gw: Any) -> str | None:
    """Return a blocker code when person following is disallowed in the current mode."""

    controller = ensure_mode_controller(gw)
    mode = controller.current_mode().mode
    if mode in {"nav", "teleop_avoid"}:
        return None
    return f"follow_blocked_in_{mode}_mode"


def ensure_follow_autonomy_mode(
    gw: Any,
    *,
    follow_task_id: str = "",
) -> tuple[bool, str | None]:
    """Enter mapless autonomy from teleop_avoid standby for person following while preserving loaded maps."""

    controller = ensure_mode_controller(gw)
    state = controller.current_mode()
    if state.mode == "nav":
        return True, None
    blocker = follow_mode_blocker(gw)
    if blocker is not None:
        return False, blocker
    if not controller.commands_available():
        return True, None

    from lingtu.mode_controller import ModeSwitchError

    try:
        controller.switch_mode(
            "nav",
            allow_mapless=True,
            preserve_visual_servo=True,
            preserve_odometry=True,
            reason="visual_follow_auto_start",
        )
    except ModeSwitchError as exc:
        return False, exc.code
    gw._follow_auto_standby_mode = state.mode
    gw._follow_auto_task_id = str(follow_task_id or "").strip() or None
    return True, None


def restore_follow_standby_mode(
    gw: Any,
    *,
    follow_task_id: str | None = None,
    reason: str = "visual_follow_stopped",
) -> bool:
    """Return to standby only if follow auto-switched into mapless nav and no map was loaded."""

    prev_mode = getattr(gw, "_follow_auto_standby_mode", None)
    owner_task = getattr(gw, "_follow_auto_task_id", None)
    if not prev_mode:
        return False
    clean_task = str(follow_task_id or "").strip()
    if clean_task and owner_task and clean_task != owner_task:
        return False

    gw._follow_auto_standby_mode = None
    gw._follow_auto_task_id = None

    controller = ensure_mode_controller(gw)
    state = controller.current_mode()
    if state.mode != "nav" or state.map_name is not None:
        return False
    if not controller.commands_available():
        return False

    from lingtu.mode_controller import ModeSwitchError

    try:
        controller.switch_mode(
            str(prev_mode),
            preserve_visual_servo=True,
            preserve_odometry=True,
            reason=reason,
        )
    except ModeSwitchError:
        logger.warning("Restoring %s after follow ended failed", prev_mode, exc_info=True)
        return False
    return True


def _clear_follow_auto_standby(gw: Any) -> None:
    gw._follow_auto_standby_mode = None
    gw._follow_auto_task_id = None


def register_mode_routes(app: FastAPI, gw: Any) -> None:
    """Register direct /api/v1/mode routes on the persistent Gateway app."""

    @app.get("/api/v1/mode", summary="Current runtime mode and capabilities")
    async def mode_status():
        return mode_status_payload(gw)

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

        client_id = (
            str(request.headers.get("X-Operator-Id") or body.get("client_id") or "unknown").strip()
            or "unknown"
        )
        lease = getattr(gw, "_lease", None)
        if lease is not None and callable(getattr(lease, "check", None)) and not lease.check(client_id):
            return JSONResponse(
                {
                    "ok": False,
                    "error": "control_lease",
                    "message": "Another operator currently owns motion control.",
                    "detail": {"lease": lease.to_dict()},
                },
                status_code=403,
            )
        if is_estop_active(gw):
            return JSONResponse(
                {
                    "ok": False,
                    "error": "estop_latched",
                    "message": "Mode switch blocked while E-STOP is latched; clear E-STOP first",
                },
                status_code=409,
            )

        map_name = body.get("map_name")
        if map_name is None and "map" in body:
            map_name = body.get("map")
        initial_pose = body.get("initial_pose")
        teleop_avoid = body.get("teleop_avoid")
        reset_map = bool(body.get("reset_map", False))
        allow_mapless = bool(body.get("allow_mapless", False))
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
                allow_mapless=allow_mapless,
                reason=reason,
            )
        except ModeSwitchError as exc:
            return JSONResponse(exc.to_dict(), status_code=exc.status_code)
        _clear_follow_auto_standby(gw)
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
        if is_estop_active(gw):
            return JSONResponse(
                {
                    "ok": False,
                    "error": "estop_latched",
                    "message": "Mode switch blocked while E-STOP is latched; clear E-STOP first",
                },
                status_code=409,
            )

        controller = ensure_mode_controller(gw)
        from lingtu.mode_controller import ModeSwitchError

        try:
            state = await asyncio.to_thread(controller.stop_to_standby, reason=reason)
        except ModeSwitchError as exc:
            return JSONResponse(exc.to_dict(), status_code=exc.status_code)
        _clear_follow_auto_standby(gw)
        return {"ok": True, **state.to_dict()}


__all__ = [
    "ensure_follow_autonomy_mode",
    "ensure_mode_controller",
    "follow_mode_blocker",
    "mode_status_payload",
    "register_mode_routes",
    "restore_follow_standby_mode",
]

"""Direct online mode-switching HTTP routes on GatewayModule (port 5050)."""

from __future__ import annotations

import asyncio
import json
import logging
import math
import os
import threading
import time
import uuid
from collections.abc import Mapping
from pathlib import Path
from typing import TYPE_CHECKING, Any

from fastapi import FastAPI
from fastapi import Request as HttpRequest
from fastapi.responses import JSONResponse

from gateway.maps.transport import map_management_available, mapd_request
from gateway.navigation.commands import navigation_commands
from gateway.services.control.stop import is_estop_active

if TYPE_CHECKING:
    from lingtu.mode_controller import ModeState, RuntimeModeController

logger = logging.getLogger(__name__)

_ACTIVE_MAP_SAVE_STATES = frozenset({"WAITING_SNAPSHOT", "QUEUED", "RUNNING"})
_MODE_CONTROLLER_INIT_LOCK = threading.Lock()


def _assert_gateway_map_save_idle(gw: Any) -> None:
    """Check mapd SaveMap operations in-process without loopback HTTP."""

    require_mapd = (
        map_management_available(gw)
        or getattr(gw, "_map_client", None) is not None
        or str(getattr(gw, "_compiled_env", "") or "").strip().lower() == "real"
    )
    if not require_mapd:
        return

    from lingtu.mode_controller import ModeSwitchError

    try:
        response = mapd_request(gw, {"action": "list_operations", "limit": 1000})
    except Exception as exc:
        raise ModeSwitchError(
            "map_save_status_unavailable",
            f"Failed to verify active SaveMap operations: {exc}",
            status_code=503,
        ) from exc
    if not isinstance(response, Mapping) or not isinstance(response.get("operations"), list):
        raise ModeSwitchError(
            "map_save_status_unavailable",
            "mapd returned invalid SaveMap operation listing",
            status_code=503,
        )
    operations = response["operations"]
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
    from gateway.services.exploration.exploration import stop_active_exploration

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
        restore_error = getattr(gw, "_follow_auto_restore_error", None)
        if restore_error:
            payload["follow_standby_restore_error"] = str(restore_error)
        try:
            from gateway.services.control.control_state import build_control_state

            payload["control_state"] = build_control_state(gw)
        except Exception:
            logger.debug("Failed to attach control_state to mode payload", exc_info=True)
    return payload


def mode_status_payload(gw: Any) -> dict[str, Any]:
    """Return the GET /api/v1/mode payload shape for routes and state snapshots."""

    controller = ensure_mode_controller(gw)
    return _mode_payload(controller, controller.current_mode(), gw=gw)


def _clear_gateway_paths(gw: Any) -> None:
    lock = getattr(gw, "_state_lock", None)
    if lock is not None:
        with lock:
            gw._last_path = []
            gw._last_local_path = []
            gw._last_path_meta = None
            gw._last_local_path_meta = None
            gw._local_path_last_sent_mono = -1.0
    else:
        gw._last_path = []
        gw._last_local_path = []
        gw._last_path_meta = None
        gw._last_local_path_meta = None
        gw._local_path_last_sent_mono = -1.0
    empty_meta = {"frame_id": None, "stamp_s": None, "receive_sequence": None}
    gw.push_event({"type": "global_path", "points": [], **empty_meta})
    gw.push_event({"type": "local_path", "points": [], **empty_meta})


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
        _clear_gateway_paths(gw)
        voice_bridge = getattr(gw, "_voice_cue_bridge", None)
        if voice_bridge is not None:
            voice_bridge.notify_mode(
                state.mode,
                teleop_avoid=getattr(state, "teleop_avoid", None),
            )
        from gateway.services.runtime.session_view import refresh_session_projection, session_snapshot

        refresh_session_projection(gw)
        gw.push_event({"type": "session", "data": session_snapshot(gw)})
    except Exception:
        logger.debug("Failed to broadcast mode change event", exc_info=True)


def _env_max_age(key: str, default_s: float) -> float:
    raw = str(os.environ.get(key) or "").strip()
    if not raw:
        return default_s
    try:
        parsed = float(raw)
    except ValueError:
        return default_s
    return parsed if math.isfinite(parsed) and parsed > 0.0 else default_s


def _read_fresh_status(
    path: Path,
    *,
    max_age_s: float,
    stamp_keys: tuple[str, ...] = ("stamp_s",),
) -> Mapping[str, Any] | None:
    try:
        stat = path.stat()
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError, json.JSONDecodeError):
        return None
    if not isinstance(payload, Mapping):
        return None
    ref_time: float | None = None
    for key in stamp_keys:
        raw = payload.get(key)
        if raw is None or isinstance(raw, bool):
            continue
        try:
            parsed = float(raw)
        except (TypeError, ValueError):
            continue
        if math.isfinite(parsed):
            ref_time = parsed
            break
    if ref_time is None:
        ref_time = stat.st_mtime
    age_s = time.time() - ref_time
    if not (-0.5 <= age_s <= max_age_s):
        return None
    return payload


def _recover_live_mode(
    gw: Any,
    default_mode: str,
    *,
    env: str | None = None,
) -> tuple[str, str | None, bool | None]:
    """Recover live mode, map, and avoid flag from resident daemons after a Gateway-only restart."""

    from lingtu.mode_controller import (
        _explore_snapshot_active,
        resolve_explore_status_path,
        resolve_nav_status_path,
        resolve_slam_status_path,
    )

    explore = _read_fresh_status(
        resolve_explore_status_path(),
        max_age_s=_env_max_age("LINGTU_EXPLORE_STATUS_MAX_AGE_S", 6.0),
    )
    nav = _read_fresh_status(
        resolve_nav_status_path(env=env),
        max_age_s=_env_max_age("LINGTU_NAV_STATUS_MAX_AGE_S", 15.0),
    )
    slam = _read_fresh_status(
        resolve_slam_status_path(env=env),
        max_age_s=15.0,
        stamp_keys=("snapshot_written_at_s",),
    )

    nav_ctrl = str(nav.get("control_mode") or "").strip().lower() if nav is not None else ""
    nav_map_id = str(nav.get("map_id") or "").strip() if nav is not None else ""

    if explore is not None and _explore_snapshot_active(explore):
        route = str(explore.get("route") or "").strip().lower()
        exp_map = explore.get("map")
        exp_map_id = str(exp_map.get("map_id") or "").strip() if isinstance(exp_map, Mapping) else ""
        slam_is_loc = (
            slam is not None
            and slam.get("alive") is True
            and str(slam.get("mode") or "").strip().lower() == "localization"
        )
        if route == "map" or exp_map_id or slam_is_loc:
            from gateway.maps.transport import active_map as read_active_map

            recovered_map = exp_map_id or nav_map_id or read_active_map(gw) or None
            return "explore", recovered_map, True
        return "explore", None, True

    if slam is not None and slam.get("alive") is True:
        slam_mode = str(slam.get("mode") or "").strip().lower()
        if slam_mode == "localization":
            from gateway.maps.transport import active_map as read_active_map

            active = nav_map_id or read_active_map(gw)
            if active:
                if nav_ctrl in {"teleop", "teleop_avoid"}:
                    return "map", active, nav_ctrl != "teleop"
                return "nav", active, True
        elif slam_mode == "mapping":
            gm = slam.get("global_mapping")
            gm_state = str(gm.get("state") or "").strip().lower() if isinstance(gm, Mapping) else ""
            if gm_state != "odometry_only":
                if nav_ctrl == "autonomy":
                    return "explore", None, True
                return "map", None, (nav_ctrl != "teleop")

    if nav_ctrl in {"teleop", "teleop_avoid"}:
        return nav_ctrl, None, nav_ctrl == "teleop_avoid"
    return default_mode, None, None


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
        initial_teleop_avoid: bool | None = None
        if compiled_product in {"", "teleop", "teleop_avoid"} and navigation_commands(gw) is not None:
            initial_mode, initial_map_name, initial_teleop_avoid = _recover_live_mode(
                gw, initial_mode, env=env
            )
        session_id = str(getattr(gw, "_compiled_product_session_id", "") or "persistent").strip() or "persistent"

        controller = RuntimeModeController(
            env=env,
            profile=profile,
            session_id=session_id,
            initial_mode=initial_mode,
            initial_map_name=initial_map_name,
            initial_teleop_avoid=initial_teleop_avoid,
            nav_commands_provider=lambda: navigation_commands(gw),
            map_save_check=lambda: _assert_gateway_map_save_idle(gw),
            estop_check=lambda: is_estop_active(gw),
            explore_stop=lambda reason: _stop_gateway_exploration(gw, reason),
            visual_servo_stop=lambda reason: _stop_gateway_visual_servo(gw, reason),
            on_mode_changed=lambda state: _broadcast_mode_change(gw, state),
        )
        gw._mode_controller = controller
        return controller


def _follow_auto_lock(gw: Any) -> threading.RLock:
    lock = getattr(gw, "_follow_auto_lock", None)
    if lock is not None:
        return lock
    with _MODE_CONTROLLER_INIT_LOCK:
        lock = getattr(gw, "_follow_auto_lock", None)
        if lock is None:
            lock = threading.RLock()
            gw._follow_auto_lock = lock
        return lock


def _clear_follow_auto_fields(gw: Any) -> None:
    gw._follow_auto_standby_mode = None
    gw._follow_auto_task_id = None
    gw._follow_auto_token = None
    gw._follow_auto_restore_error = None
    gw._follow_auto_restoring_token = None


def follow_mode_blocker(gw: Any) -> str | None:
    """Return a blocker code when person following is disallowed in the current mode."""

    controller = ensure_mode_controller(gw)
    mode = controller.current_mode().mode
    if mode in {"nav", "teleop", "teleop_avoid"}:
        return None
    return f"follow_blocked_in_{mode}_mode"


def acquire_follow_autonomy_mode(
    gw: Any,
    *,
    follow_task_id: str = "",
) -> tuple[bool, str | None, str | None]:
    """Switch from either teleop mode to mapless nav and return a token for restoration."""

    with _follow_auto_lock(gw):
        controller = ensure_mode_controller(gw)
        state = controller.current_mode()
        if state.mode == "nav":
            return True, None, None
        blocker = follow_mode_blocker(gw)
        if blocker is not None:
            return False, blocker, None
        if not controller.commands_available():
            return True, None, None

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
            return False, exc.code, None
        token = uuid.uuid4().hex
        gw._follow_auto_standby_mode = state.mode
        gw._follow_auto_task_id = str(follow_task_id or "").strip() or None
        gw._follow_auto_token = token
        gw._follow_auto_restore_error = None
        gw._follow_auto_restoring_token = None
        return True, None, token


def ensure_follow_autonomy_mode(
    gw: Any,
    *,
    follow_task_id: str = "",
) -> tuple[bool, str | None]:
    """Enter mapless autonomy from either teleop mode for person following while preserving loaded maps."""

    ok, err_code, _ = acquire_follow_autonomy_mode(gw, follow_task_id=follow_task_id)
    return ok, err_code


def bind_follow_autonomy_task(gw: Any, lease_token: str, follow_task_id: str) -> bool:
    """Attach the admitted Follow task ID to the standby lease acquired for this request."""

    clean_task = str(follow_task_id or "").strip()
    if not lease_token or not clean_task:
        return False
    with _follow_auto_lock(gw):
        if getattr(gw, "_follow_auto_token", None) != lease_token:
            return False
        gw._follow_auto_task_id = clean_task
        return True


def _restore_owner_matches(
    gw: Any,
    *,
    follow_task_id: str | None = None,
    lease_token: str | None = None,
) -> bool:
    prev_mode = getattr(gw, "_follow_auto_standby_mode", None)
    if not prev_mode:
        return False
    owner_task = getattr(gw, "_follow_auto_task_id", None)
    owner_token = getattr(gw, "_follow_auto_token", None)
    if lease_token:
        return owner_token == lease_token
    clean_task = str(follow_task_id or "").strip()
    if owner_task:
        return clean_task == owner_task
    return True


def restore_follow_standby_mode(
    gw: Any,
    *,
    follow_task_id: str | None = None,
    lease_token: str | None = None,
    reason: str = "visual_follow_stopped",
) -> bool:
    """Return to standby only for the owning Follow lease/task when no map is loaded."""

    with _follow_auto_lock(gw):
        if not _restore_owner_matches(gw, follow_task_id=follow_task_id, lease_token=lease_token):
            return False
        prev_mode = getattr(gw, "_follow_auto_standby_mode", None)
        controller = ensure_mode_controller(gw)
        state = controller.current_mode()
        if state.mode != "nav" or state.map_name is not None or not controller.commands_available():
            _clear_follow_auto_fields(gw)
            return False

        from lingtu.mode_controller import ModeSwitchError

        try:
            controller.switch_mode(
                str(prev_mode),
                preserve_visual_servo=True,
                preserve_odometry=True,
                reason=reason,
            )
        except ModeSwitchError as exc:
            gw._follow_auto_restore_error = exc.code
            logger.warning("Restoring %s after follow ended failed (%s)", prev_mode, exc.code, exc_info=True)
            return False
        _clear_follow_auto_fields(gw)
        return True


def schedule_follow_standby_restore(
    gw: Any,
    *,
    follow_task_id: str | None,
    reason: str = "visual_follow_terminal",
) -> bool:
    """Run at most one background standby restore for a terminal owned Follow task."""

    with _follow_auto_lock(gw):
        if not _restore_owner_matches(gw, follow_task_id=follow_task_id):
            return False
        owner_token = getattr(gw, "_follow_auto_token", None)
        if owner_token and getattr(gw, "_follow_auto_restoring_token", None) == owner_token:
            return False
        gw._follow_auto_restoring_token = owner_token

    def _restore() -> None:
        try:
            restore_follow_standby_mode(
                gw,
                follow_task_id=follow_task_id,
                lease_token=owner_token,
                reason=reason,
            )
        finally:
            with _follow_auto_lock(gw):
                if getattr(gw, "_follow_auto_restoring_token", None) == owner_token:
                    gw._follow_auto_restoring_token = None

    threading.Thread(target=_restore, name="follow-restore-standby", daemon=True).start()
    return True


def _clear_follow_auto_standby(gw: Any) -> None:
    with _follow_auto_lock(gw):
        _clear_follow_auto_fields(gw)


def execute_mode_switch(
    gw: Any,
    body: Mapping[str, Any],
    *,
    client_id: str = "unknown",
    default_reason: str = "operator_switch",
) -> tuple[int, dict[str, Any]]:
    """Validate lease, E-STOP, and payload before running one online mode switch."""

    mode = body.get("mode")
    if not isinstance(mode, str) or not mode.strip():
        return 400, {"ok": False, "error": "mode_required", "message": "mode field is required"}

    clean_client = str(client_id or "unknown").strip() or "unknown"
    lease = getattr(gw, "_lease", None)
    if lease is not None and callable(getattr(lease, "check", None)) and not lease.check(clean_client):
        return 403, {
            "ok": False,
            "error": "control_lease",
            "message": "Another operator currently owns motion control.",
            "detail": {"lease": lease.to_dict()},
        }
    if is_estop_active(gw):
        return 409, {
            "ok": False,
            "error": "estop_latched",
            "message": "Mode switch blocked while E-STOP is latched; clear E-STOP first",
        }

    map_name = body.get("map_name")
    if map_name is None and "map" in body:
        map_name = body.get("map")
    initial_pose = body.get("initial_pose")
    teleop_avoid = body.get("teleop_avoid")
    reset_map = bool(body.get("reset_map", False))
    allow_mapless = bool(body.get("allow_mapless", False))
    reason = str(body.get("reason") or default_reason)

    controller = ensure_mode_controller(gw)
    from lingtu.mode_controller import ModeSwitchError

    try:
        state = controller.switch_mode(
            mode,
            map_name=map_name,
            initial_pose=initial_pose,
            teleop_avoid=teleop_avoid,
            reset_map=reset_map,
            allow_mapless=allow_mapless,
            reason=reason,
        )
    except ModeSwitchError as exc:
        return exc.status_code, exc.to_dict()
    _clear_follow_auto_standby(gw)
    return 200, {"ok": True, **state.to_dict()}


def execute_mode_stop(
    gw: Any,
    *,
    reason: str = "operator_stop",
) -> tuple[int, dict[str, Any]]:
    """Validate E-STOP and return to teleop standby."""

    if is_estop_active(gw):
        return 409, {
            "ok": False,
            "error": "estop_latched",
            "message": "Mode switch blocked while E-STOP is latched; clear E-STOP first",
        }

    controller = ensure_mode_controller(gw)
    from lingtu.mode_controller import ModeSwitchError

    try:
        state = controller.stop_to_standby(reason=reason)
    except ModeSwitchError as exc:
        return exc.status_code, exc.to_dict()
    _clear_follow_auto_standby(gw)
    return 200, {"ok": True, **state.to_dict()}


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

        client_id = (
            str(request.headers.get("X-Operator-Id") or body.get("client_id") or "unknown").strip()
            or "unknown"
        )
        status_code, payload = await asyncio.to_thread(
            execute_mode_switch,
            gw,
            body,
            client_id=client_id,
            default_reason="operator_switch",
        )
        return payload if status_code == 200 else JSONResponse(payload, status_code=status_code)

    @app.post("/api/v1/mode/stop", summary="Stop active task and return to teleop standby")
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
        status_code, payload = await asyncio.to_thread(execute_mode_stop, gw, reason=reason)
        return payload if status_code == 200 else JSONResponse(payload, status_code=status_code)


__all__ = [
    "acquire_follow_autonomy_mode",
    "bind_follow_autonomy_task",
    "ensure_follow_autonomy_mode",
    "ensure_mode_controller",
    "execute_mode_stop",
    "execute_mode_switch",
    "follow_mode_blocker",
    "mode_status_payload",
    "register_mode_routes",
    "restore_follow_standby_mode",
    "schedule_follow_standby_restore",
]

"""Gateway Zenoh 1.x state publisher, RPC queryable, and zero-copy snapshot bridge."""

from __future__ import annotations

import json
import logging
import os
import threading
import time
from collections.abc import Mapping
from pathlib import Path
from typing import Any

from transport.zenoh_client import (
    QosProfile,
    ZenohBusError,
    ZenohBusUnavailableError,
    ZenohLivelinessToken,
    ZenohPublisher,
    ZenohQueryable,
    ZenohSession,
)

logger = logging.getLogger(__name__)

KEY_SVC_NAV = "doso/svc/nav"
KEY_NAV_STATE = "doso/nav/state"
KEY_NAV_RPC = "doso/nav/rpc"
KEY_NAV_SNAPSHOT = "doso/nav/camera/snapshot"

_MIN_PUBLISH_INTERVAL_S = 0.2


def _env_enabled(name: str, default: bool = True) -> bool:
    raw = os.environ.get(name)
    if raw is None or not raw.strip():
        return default
    return raw.strip().lower() not in {"0", "false", "no", "off"}


def _default_domain_id() -> int:
    for key in ("DOSO_ZENOH_DOMAIN", "LINGTU_DDS_DOMAIN"):
        raw = os.environ.get(key)
        if raw is not None and raw.strip():
            try:
                return int(raw.strip())
            except ValueError:
                pass
    return 0


def _unwrap_gateway_result(result: Any) -> tuple[int, dict[str, Any]]:
    """Normalize FastAPI JSONResponse or dict into ``(status_code, dict)``."""
    if hasattr(result, "body") and hasattr(result, "status_code"):
        status_code = int(getattr(result, "status_code", 200))
        raw = bytes(getattr(result, "body", b"") or b"")
        try:
            parsed = json.loads(raw.decode("utf-8")) if raw else {}
        except (UnicodeDecodeError, json.JSONDecodeError):
            parsed = {"raw": raw.decode("utf-8", errors="replace")}
        return status_code, parsed if isinstance(parsed, dict) else {"data": parsed}
    if isinstance(result, Mapping):
        return 200, dict(result)
    return 200, {"result": result}


def _read_video_status_sync(gw: Any) -> dict[str, Any]:
    """Read native video status JSON without making async HTTP probes."""
    status_file = str(getattr(gw, "_webrtc_status_file", "") or "").strip()
    if status_file:
        path = Path(status_file)
        if path.is_file():
            try:
                stat = path.stat()
                raw = json.loads(path.read_text(encoding="utf-8"))
                if isinstance(raw, dict):
                    return {
                        "backend": "gstreamer",
                        "source_status": raw,
                        "source_status_age_s": max(0.0, time.time() - stat.st_mtime),
                        "whep_available": True,
                    }
            except Exception:
                return {"backend": "gstreamer", "source_reason": "video_status_read_failed"}
    return {"backend": "go2rtc", "available": True}


def _maps_snapshot(gw: Any) -> dict[str, Any]:
    from gateway.maps.transport import map_client
    from gateway.services.app_bootstrap import _map_summary
    from gateway.services.runtime_status import safe_session

    session = safe_session(gw)
    summary = _map_summary(gw, session)
    active = str(summary.get("active") or "").strip()
    maps_out: list[dict[str, Any]] = []
    try:
        res = map_client(gw, timeout_s=0.4).service("list_maps")
        raw_maps = res.get("maps") if isinstance(res, Mapping) else None
        if isinstance(raw_maps, list):
            for item in raw_maps:
                if not isinstance(item, Mapping):
                    continue
                name = str(item.get("name") or item.get("map_id") or "").strip()
                if name:
                    maps_out.append({"name": name, "map_id": str(item.get("map_id") or name)})
            if not active and isinstance(res.get("active_map"), str):
                active = str(res["active_map"]).strip()
    except Exception:
        pass
    return {"active": active or None, "maps": maps_out}


def _build_published_state(gw: Any) -> dict[str, Any]:
    from gateway.services.media_status import build_camera_video_diagnostics
    from gateway.services.state_snapshot import build_state_snapshot

    snap = build_state_snapshot(gw)
    snap["camera_diagnostics"] = build_camera_video_diagnostics(gw, _read_video_status_sync(gw))
    controller = getattr(gw, "_mode_controller", None)
    if controller is not None and callable(getattr(controller, "current_mode", None)):
        try:
            snap["mode"] = controller.current_mode().to_dict()
        except Exception:
            pass
    return snap


def _filter_model_fields(body: Mapping[str, Any], model_cls: Any) -> dict[str, Any]:
    fields = getattr(model_cls, "model_fields", None) or {}
    return {k: v for k, v in body.items() if k in fields}


class GatewayZenohBridge:
    """Expose GatewayModule state, RPC, camera snapshot, and liveliness over Zenoh 1.x."""

    def __init__(
        self,
        gw: Any,
        *,
        domain_id: int | None = None,
        publish_interval_s: float = 1.0,
    ) -> None:
        self._gw = gw
        self._domain_id = _default_domain_id() if domain_id is None else int(domain_id)
        self._publish_interval_s = max(0.2, float(publish_interval_s))
        self._session: ZenohSession | None = None
        self._liveliness: ZenohLivelinessToken | None = None
        self._state_pub: ZenohPublisher | None = None
        self._rpc_q: ZenohQueryable | None = None
        self._snap_q: ZenohQueryable | None = None
        self._stop_event = threading.Event()
        self._wake_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._last_publish_mono = 0.0

    @property
    def domain_id(self) -> int:
        return self._domain_id

    @property
    def active(self) -> bool:
        return self._session is not None and not self._stop_event.is_set()

    def start(self) -> None:
        if self._session is not None:
            return
        self._stop_event.clear()
        session = ZenohSession(domain_id=self._domain_id)
        try:
            self._session = session
            self._state_pub = session.declare_publisher(KEY_NAV_STATE, QosProfile.SYSTEM_STATUS)
            self._rpc_q = session.declare_queryable_json(KEY_NAV_RPC, self._handle_rpc)
            self._snap_q = session.declare_queryable(KEY_NAV_SNAPSHOT, self._handle_snapshot)
            try:
                self._liveliness = session.declare_liveliness(KEY_SVC_NAV)
            except ZenohBusError:
                logger.debug("GatewayZenohBridge: liveliness unsupported by loaded cdylib")
            self.publish_state()
            self._thread = threading.Thread(
                target=self._publish_loop,
                daemon=True,
                name="gateway_zenoh_state",
            )
            self._thread.start()
        except Exception:
            self.stop()
            raise

    def stop(self) -> None:
        self._stop_event.set()
        self._wake_event.set()
        thread = self._thread
        self._thread = None
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=1.5)
        for attr in ("_rpc_q", "_snap_q", "_state_pub", "_liveliness", "_session"):
            handle = getattr(self, attr, None)
            setattr(self, attr, None)
            if handle is not None:
                try:
                    handle.close()
                except Exception:
                    logger.debug("GatewayZenohBridge: failed closing %s", attr, exc_info=True)

    def notify_state_changed(self) -> None:
        if self._session is not None:
            self._wake_event.set()

    def publish_state(self) -> None:
        pub = self._state_pub
        if pub is None:
            return
        try:
            payload = _build_published_state(self._gw)
            pub.publish_json(payload)
            self._last_publish_mono = time.monotonic()
        except Exception:
            logger.debug("GatewayZenohBridge: state publish failed", exc_info=True)

    def _publish_loop(self) -> None:
        while not self._stop_event.is_set():
            self._wake_event.wait(timeout=self._publish_interval_s)
            if self._stop_event.is_set():
                break
            self._wake_event.clear()
            elapsed = time.monotonic() - self._last_publish_mono
            if elapsed < _MIN_PUBLISH_INTERVAL_S:
                continue
            self.publish_state()

    def _handle_snapshot(self, _key: str, _req: bytes) -> bytes:
        gw = self._gw
        lock = getattr(gw, "_jpeg_lock", None)
        if lock is not None:
            with lock:
                frame = getattr(gw, "_latest_jpeg", None)
        else:
            frame = getattr(gw, "_latest_jpeg", None)
        if isinstance(frame, (bytes, bytearray)) and len(frame) > 0:
            return bytes(frame)
        media = getattr(gw, "_camera_module", None)
        snapshot = getattr(media, "snapshot_jpeg", None)
        if callable(snapshot):
            try:
                live = snapshot()
                if isinstance(live, (bytes, bytearray)) and len(live) > 0:
                    return bytes(live)
            except Exception:
                pass
        return b""

    def _handle_rpc(self, _key: str, req: dict[str, Any]) -> dict[str, Any]:
        action = str(req.get("action") or "").strip().lower()
        body = req.get("body") if isinstance(req.get("body"), Mapping) else req
        try:
            return self._dispatch_action(action, body)
        except Exception as exc:
            logger.debug("GatewayZenohBridge: rpc action=%s failed", action, exc_info=True)
            return {
                "ok": False,
                "status_code": 500,
                "error": "rpc_error",
                "message": str(exc),
            }

    def _dispatch_action(self, action: str, body: Mapping[str, Any]) -> dict[str, Any]:
        gw = self._gw
        if action == "ping":
            return {
                "ok": True,
                "status_code": 200,
                "data": {
                    "service": "lingtu-gateway",
                    "domain_id": self._domain_id,
                    "ts": time.time(),
                },
            }
        if action == "state":
            from gateway.services.state_snapshot import build_state_snapshot

            return {"ok": True, "status_code": 200, "data": build_state_snapshot(gw)}
        if action == "localization_status":
            from gateway.services.runtime_status import build_localization_status

            return {"ok": True, "status_code": 200, "data": build_localization_status(gw)}
        if action == "navigation_status":
            from gateway.navigation.status import build_navigation_status

            return {"ok": True, "status_code": 200, "data": build_navigation_status(gw)}
        if action == "camera_diagnostics":
            from gateway.services.media_status import build_camera_video_diagnostics

            diag = build_camera_video_diagnostics(gw, _read_video_status_sync(gw))
            return {"ok": True, "status_code": 200, "data": diag}
        if action == "maps":
            return {"ok": True, "status_code": 200, "data": _maps_snapshot(gw)}
        if action == "places_resolve":
            from gateway.maps.places import _MapdPlacePort, _serialize_resolution
            from memory.spatial.places import PlaceCatalog, PlaceCatalogError

            query = str(body.get("q") or body.get("query") or "").strip()
            if not query:
                return {"ok": False, "status_code": 400, "error": "query_required", "message": "q is required"}
            try:
                resolution = PlaceCatalog(_MapdPlacePort(gw)).resolve(
                    query,
                    map_id=(str(body["map"]).strip() if body.get("map") else None),
                    building_id=(str(body["building"]).strip() if body.get("building") else None),
                    floor_id=(str(body["floor"]).strip() if body.get("floor") else None),
                    kind=(str(body["kind"]).strip() if body.get("kind") else None),
                )
            except PlaceCatalogError as exc:
                return {"ok": False, "status_code": 400, "error": "invalid_place_query", "message": str(exc)}
            except (TypeError, RuntimeError) as exc:
                return {"ok": False, "status_code": 503, "error": "place_catalog_unavailable", "message": str(exc)}
            return {"ok": True, "status_code": 200, "data": _serialize_resolution(resolution)}
        if action == "instruction":
            from gateway.schemas import InstructionRequest
            from gateway.services import instructions

            request_obj = InstructionRequest(**_filter_model_fields(body, InstructionRequest))
            status_code, data = _unwrap_gateway_result(instructions.send(gw, request_obj))
            self.notify_state_changed()
            return {"ok": 200 <= status_code < 300, "status_code": status_code, "data": data}
        if action == "goal":
            from gateway.navigation import actions as nav_actions
            from gateway.schemas import GoalRequest

            request_obj = GoalRequest(**_filter_model_fields(body, GoalRequest))
            status_code, data = _unwrap_gateway_result(nav_actions.go(gw, request_obj))
            self.notify_state_changed()
            return {"ok": 200 <= status_code < 300, "status_code": status_code, "data": data}
        if action == "cancel":
            from gateway.navigation import actions as nav_actions
            from gateway.schemas import CancelRequest

            request_obj = CancelRequest(**_filter_model_fields(body, CancelRequest))
            task_id = str(body.get("task_id") or "").strip() or None
            status_code, data = _unwrap_gateway_result(nav_actions.cancel(gw, request_obj, task_id=task_id))
            self.notify_state_changed()
            return {"ok": 200 <= status_code < 300, "status_code": status_code, "data": data}
        if action == "mode_get":
            from gateway.routes.mode import ensure_mode_controller

            controller = ensure_mode_controller(gw)
            commands_available = getattr(controller, "commands_available", None)
            available = bool(commands_available()) if callable(commands_available) else True
            data = {"available": available, **controller.current_mode().to_dict()}
            return {"ok": True, "status_code": 200, "data": data}
        if action == "mode_switch":
            from gateway.routes.mode import ensure_mode_controller
            from lingtu.mode_controller import ModeSwitchError

            mode = str(body.get("mode") or "").strip()
            if not mode:
                return {"ok": False, "status_code": 400, "error": "mode_required", "message": "mode field is required"}
            controller = ensure_mode_controller(gw)
            try:
                state = controller.switch_mode(
                    mode,
                    map_name=body.get("map_name") if body.get("map_name") is not None else body.get("map"),
                    initial_pose=body.get("initial_pose"),
                    teleop_avoid=body.get("teleop_avoid"),
                    reset_map=bool(body.get("reset_map", False)),
                    reason=str(body.get("reason") or "zenoh_switch"),
                )
            except ModeSwitchError as exc:
                return {"ok": False, "status_code": exc.status_code, "data": exc.to_dict()}
            self.notify_state_changed()
            return {"ok": True, "status_code": 200, "data": {"ok": True, **state.to_dict()}}
        if action == "mode_stop":
            from gateway.routes.mode import ensure_mode_controller
            from lingtu.mode_controller import ModeSwitchError

            controller = ensure_mode_controller(gw)
            try:
                state = controller.stop_to_standby(reason=str(body.get("reason") or "zenoh_stop"))
            except ModeSwitchError as exc:
                return {"ok": False, "status_code": exc.status_code, "data": exc.to_dict()}
            self.notify_state_changed()
            return {"ok": True, "status_code": 200, "data": {"ok": True, **state.to_dict()}}
        return {
            "ok": False,
            "status_code": 404,
            "error": "unknown_action",
            "message": f"unknown action: {action}",
        }


def start_zenoh_bridge(gw: Any) -> GatewayZenohBridge | None:
    """Start the Gateway Zenoh bridge when enabled and native cdylib is present."""
    if not _env_enabled("LINGTU_ZENOH_GATEWAY", default=True):
        return None
    existing = getattr(gw, "_zenoh_bridge", None)
    if existing is not None and existing.active:
        return existing
    bridge = GatewayZenohBridge(gw)
    try:
        bridge.start()
    except ZenohBusUnavailableError as exc:
        logger.info("GatewayZenohBridge skipped (native bus unavailable): %s", exc)
        return None
    except Exception:
        logger.warning("GatewayZenohBridge failed to start; HTTP gateway unaffected", exc_info=True)
        return None
    gw._zenoh_bridge = bridge
    logger.info("GatewayZenohBridge started on Zenoh domain %d", bridge.domain_id)
    return bridge


def stop_zenoh_bridge(gw: Any) -> None:
    bridge = getattr(gw, "_zenoh_bridge", None)
    gw._zenoh_bridge = None
    if bridge is not None:
        bridge.stop()

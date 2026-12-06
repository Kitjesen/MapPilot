"""SSE and WebSocket routes for GatewayModule."""

import asyncio
import json
import logging
import math
import time
from collections.abc import Coroutine, Mapping
from typing import Annotated, Any

from anyio import CancelScope
from fastapi import Query
from fastapi.responses import StreamingResponse
from starlette.websockets import WebSocket as StarletteWebSocket
from starlette.websockets import WebSocketDisconnect as StarletteWebSocketDisconnect

from gateway.schemas import SSEEventEnvelope
from gateway.services.runtime.safety_status import safety_stop_active
from gateway.services.viewer.sse import subscribe_with_event_id, unsubscribe, update_subscription_event_types
from gateway.services.runtime.state_snapshot import build_state_snapshot
from gateway.services.control.teleop import NativeTeleopSession, TeleopSessionResult
from gateway.services.viewer.traffic import SSE_RETRY_MS, format_sse_message, normalize_sse_event, prepare_sse_delivery

logger = logging.getLogger(__name__)

REALTIME_SEND_TIMEOUT_S = 2.0
TELEOP_INPUT_WINDOW_S = 0.35
TELEOP_RECEIVE_TIMEOUT_S = 3.0
EVENTS_WS_DEFAULT_MAX_HZ = 10.0
EVENTS_WS_MAX_HZ_LIMIT = 30.0
EVENTS_WS_HEARTBEAT_S = 15.0
EVENTS_WS_THROTTLED_TYPES = frozenset({
    "odometry",
    "joint_state",
    "slam_diag",
    "map_scene",
    "map_cloud",
    "gnss_fusion",
    "native_traversability",
})


def _parse_event_types_param(raw: Any) -> set[str] | None:
    if raw is None:
        return None
    if isinstance(raw, str):
        items = [part.strip() for part in raw.split(",") if part.strip()]
    elif isinstance(raw, (list, tuple, set)):
        items = [str(part).strip() for part in raw if str(part).strip()]
    else:
        return None
    if not items or "*" in items:
        return None
    return set(items)


def _clamp_ws_max_hz(raw: Any, default: float = EVENTS_WS_DEFAULT_MAX_HZ) -> float:
    if raw is None or raw == "":
        return default
    try:
        value = float(raw)
    except (TypeError, ValueError):
        return default
    if not math.isfinite(value) or value <= 0.0:
        return 0.0
    return min(EVENTS_WS_MAX_HZ_LIMIT, value)


def _parse_bool_param(raw: Any, default: bool = False) -> bool:
    if raw is None or raw == "":
        return default
    text = str(raw).strip().lower()
    if text in {"1", "true", "yes", "on"}:
        return True
    if text in {"0", "false", "no", "off"}:
        return False
    return default


def _public_control_rejection(result: TeleopSessionResult, *, request_id: str) -> dict[str, object]:
    if result.reason == "input_expired":
        error = "input_expired"
        message = "Teleop input expired; release and press the key again."
    elif result.reason == "connection_in_use":
        error = "control_in_use"
        message = "Another operator is connected."
    elif (
        result.reason in {"authority_busy", "not_active_source"}
        or result.reason.startswith("authority_held_by:")
    ):
        error = "external_control_in_use"
        message = "Another controller currently owns robot motion."
    else:
        error = "control_unavailable"
        message = "Robot motion control is temporarily unavailable."
    logger.warning("Web teleop rejected internally: %s", result.reason)
    return {
        "type": "control_rejected",
        "error": error,
        "message": message,
        "request_id": request_id,
    }

def _shutdown_requested(gw: Any) -> bool:
    stop_event = getattr(gw, "_stop_event", None)
    if stop_event is not None and stop_event.is_set():
        return True
    server = getattr(gw, "_server", None)
    return bool(getattr(server, "should_exit", False))


def register_realtime_routes(app, gw) -> None:
    async def stream_until_disconnect(ws: StarletteWebSocket, sender: Coroutine[Any, Any, None]) -> None:
        async def disconnected() -> None:
            while not _shutdown_requested(gw):
                try:
                    message = await asyncio.wait_for(ws.receive(), timeout=0.5)
                except asyncio.TimeoutError:
                    continue
                if message["type"] == "websocket.disconnect":
                    return

        tasks = (asyncio.create_task(sender), asyncio.create_task(disconnected()))
        try:
            completed, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for task in completed:
                task.result()
        finally:
            for task in tasks:
                task.cancel()
            with CancelScope(shield=True):
                await asyncio.gather(*tasks, return_exceptions=True)

    async def send_bytes_or_disconnect(
        ws: StarletteWebSocket,
        payload: bytes,
        *,
        label: str,
    ) -> bool:
        try:
            await asyncio.wait_for(
                ws.send_bytes(payload),
                timeout=REALTIME_SEND_TIMEOUT_S,
            )
            return True
        except Exception as e:
            logger.debug("%s send failed: %s", label, e)
            return False

    async def send_camera_frames(ws: StarletteWebSocket, *, label: str) -> None:
        last_seq: int | None = None
        while True:
            with gw._jpeg_lock:
                frame = gw._latest_jpeg
                seq = getattr(gw, "_latest_jpeg_seq", 0)
            if frame and seq != last_seq:
                if not await send_bytes_or_disconnect(ws, frame, label=label):
                    break
                last_seq = seq
            await asyncio.sleep(0.1)

    async def send_queued_frames(ws: StarletteWebSocket, queue: asyncio.Queue, latest: bytes | None, *, label: str) -> None:
        if latest is not None and not await send_bytes_or_disconnect(ws, latest, label=label):
            return
        while True:
            frame = await queue.get()
            if not await send_bytes_or_disconnect(ws, frame, label=label):
                return

    async def ws_teleop_endpoint(ws: StarletteWebSocket):
        await ws.accept()
        send_lock = asyncio.Lock()
        ws_closed = False

        # Serialize all sends/closes so displacement handover cannot race with the receive loop.
        async def send_teleop_text(payload: str) -> None:
            async with send_lock:
                if ws_closed:
                    return
                await asyncio.wait_for(ws.send_text(payload), timeout=REALTIME_SEND_TIMEOUT_S)

        async def close_teleop_ws(code: int) -> None:
            nonlocal ws_closed
            async with send_lock:
                if ws_closed:
                    return
                ws_closed = True
                await asyncio.wait_for(ws.close(code=code), timeout=REALTIME_SEND_TIMEOUT_S)

        client_id = str(ws.query_params.get("client_id") or f"teleop-ws-{id(ws)}")
        takeover = str(ws.query_params.get("takeover") or "").strip().lower() in {"1", "true", "yes"}
        conn_id = f"teleop-{id(ws)}"
        session = NativeTeleopSession(gw, f"web:{id(ws)}")
        client_ip = None
        try:
            client_ip = ws.client.host if ws.client else None
        except Exception:
            pass
        registry = getattr(gw, "_ws_registry", None)
        if registry is not None:
            registry.register(conn_id, "/ws/teleop", client_id=client_id, client_ip=client_ip)

        loop = asyncio.get_running_loop()

        async def _close_displaced() -> None:
            nonlocal ws_closed
            try:
                async with send_lock:
                    if ws_closed:
                        return
                    await asyncio.wait_for(
                        ws.send_text(
                            json.dumps(
                                {
                                    "type": "control_rejected",
                                    "error": "control_taken_over",
                                    "message": "控制权已被其他页面接管",
                                }
                            )
                        ),
                        timeout=REALTIME_SEND_TIMEOUT_S,
                    )
                    ws_closed = True
                    await asyncio.wait_for(ws.close(code=4410), timeout=REALTIME_SEND_TIMEOUT_S)
            except Exception:
                pass

        def _on_displace() -> None:
            try:
                loop.call_soon_threadsafe(lambda: asyncio.create_task(_close_displaced()))
            except RuntimeError:
                pass

        opened = await asyncio.to_thread(session.open, takeover=takeover, on_displace=_on_displace)
        if not opened.accepted:
            try:
                await send_teleop_text(
                    json.dumps(
                        {
                            "type": "control_rejected",
                            "error": "control_in_use",
                            "message": "Another operator is connected.",
                        }
                    )
                )
                await close_teleop_ws(4409)
            except (asyncio.TimeoutError, StarletteWebSocketDisconnect):
                pass
            finally:
                if registry is not None:
                    registry.unregister(conn_id)
            return
        if takeover:
            # Clear a foreign active HTTP lease without minting a new 30 s lock that
            # would block this page's own or another client's subsequent HTTP commands.
            lease = getattr(gw, "_lease", None)
            if lease is not None and callable(getattr(lease, "to_dict", None)):
                lease_state = lease.to_dict()
                holder = lease_state.get("holder")
                if lease_state.get("active") and holder and holder != client_id:
                    lease.release(holder)
        client_count = gw._teleop_client_connected()
        media_lifecycle = getattr(gw, "_camera_module", None)
        if media_lifecycle is not None:
            media_lifecycle.on_client_connect()
        logger.info("Teleop WS connected (%d clients)", client_count)
        input_window: str | None = None
        input_deadline_s = 0.0
        input_sequence = 0
        send_timed_out = False

        def next_input_window() -> str:
            nonlocal input_window, input_deadline_s, input_sequence
            # Echo a one-use window; its expiry uses only the NX monotonic clock.
            input_sequence += 1
            input_window = str(input_sequence)
            input_deadline_s = time.monotonic() + TELEOP_INPUT_WINDOW_S
            return input_window

        try:
            last_rx = time.monotonic()
            while not _shutdown_requested(gw):
                remaining = TELEOP_RECEIVE_TIMEOUT_S - (time.monotonic() - last_rx)
                if remaining <= 0.0:
                    raise asyncio.TimeoutError()
                try:
                    msg = await asyncio.wait_for(ws.receive(), timeout=min(remaining, 0.5))
                except asyncio.TimeoutError:
                    if (time.monotonic() - last_rx) >= TELEOP_RECEIVE_TIMEOUT_S:
                        raise
                    continue
                last_rx = time.monotonic()
                if msg["type"] == "websocket.disconnect":
                    break
                raw = msg.get("text")
                if raw is None:
                    raw_bytes = msg.get("bytes")
                    if not raw_bytes:
                        continue
                    try:
                        raw = raw_bytes.decode()
                    except (AttributeError, UnicodeDecodeError):
                        continue
                if not raw:
                    continue
                try:
                    data = json.loads(raw)
                except json.JSONDecodeError:
                    continue
                if not isinstance(data, dict):
                    continue
                msg_type = data.get("type", "")
                if msg_type == "input_request":
                    await send_teleop_text(json.dumps({
                        "type": "input_ack",
                        "request_id": str(data.get("request_id") or ""),
                        "input_window": next_input_window(),
                    }))
                    continue
                if msg_type == "velocity":
                    request_id = str(data.get("request_id") or "") or (
                        f"web-velocity-{time.monotonic_ns()}"
                    )
                    if data.get("deadman") is not True:
                        input_window = None
                        held = await asyncio.to_thread(
                            session.hold,
                            request_id=request_id,
                        )
                        if held.accepted:
                            await send_teleop_text(
                                json.dumps(
                                    {
                                        "type": "control_ack",
                                        "action": "hold",
                                        "accepted": True,
                                        "request_id": request_id,
                                        "stage": (
                                            "final_zero_published"
                                            if held.final_output_confirmed
                                            else "no_active_command"
                                        ),
                                        "final_cmd_vel_confirmed": held.final_output_confirmed,
                                        "motor_confirmed": False,
                                    }
                                )
                            )
                        else:
                            logger.error("Web teleop hold failed internally: %s", held.reason)
                            await send_teleop_text(
                                json.dumps(
                                    {
                                        "type": "control_rejected",
                                        "error": "hold_unconfirmed",
                                        "message": "Robot did not confirm the hold command.",
                                        "request_id": request_id,
                                        "final_cmd_vel_confirmed": False,
                                        "motor_confirmed": False,
                                    }
                                )
                            )
                        continue
                    window_valid = (
                        input_window is not None
                        and data.get("input_window") == input_window
                        and time.monotonic() < input_deadline_s
                    )
                    input_window = None
                    if not window_valid:
                        await asyncio.to_thread(session.hold, request_id=request_id)
                        await send_teleop_text(json.dumps(_public_control_rejection(
                            TeleopSessionResult(False, "input_expired"), request_id=request_id,
                        )))
                        continue
                    raw_manual_mode = data.get("manual_mode", False)
                    if not isinstance(raw_manual_mode, bool):
                        await send_teleop_text(
                            json.dumps(
                                {
                                    "type": "control_rejected",
                                    "error": "invalid_manual_mode",
                                    "message": "manual_mode must be a boolean.",
                                    "request_id": request_id,
                                }
                            )
                        )
                        continue
                    try:
                        vx_mps = float(data.get("vx_mps", 0))
                        vy_mps = float(data.get("vy_mps", 0))
                        yaw_rps = float(data.get("yaw_rps", 0))
                    except (TypeError, ValueError):
                        await send_teleop_text(
                            json.dumps(
                                {
                                    "type": "control_rejected",
                                    "error": "invalid_velocity",
                                    "message": "Velocity fields must be numeric m/s and rad/s values.",
                                    "request_id": request_id,
                                }
                            )
                        )
                        continue
                    if not all(math.isfinite(value) for value in (vx_mps, vy_mps, yaw_rps)):
                        await send_teleop_text(
                            json.dumps(
                                {
                                    "type": "control_rejected",
                                    "error": "invalid_velocity",
                                    "message": "Velocity fields must be finite.",
                                    "request_id": request_id,
                                }
                            )
                        )
                        continue
                    with gw._state_lock:
                        safety = getattr(gw, "_navigation_state", None)
                    if safety_stop_active(safety):
                        await send_teleop_text(
                            json.dumps(
                                {
                                    "type": "control_rejected",
                                    "error": "safety_stop",
                                    "message": "Safety STOP is active.",
                                    "request_id": request_id,
                                }
                            )
                        )
                        continue
                    submitted = await asyncio.to_thread(
                        session.move,
                        vx_mps,
                        vy_mps,
                        yaw_rps,
                        request_id=request_id,
                        manual_mode=raw_manual_mode,
                        deadline_monotonic_s=input_deadline_s,
                    )
                    if not submitted.accepted:
                        await send_teleop_text(
                            json.dumps(_public_control_rejection(submitted, request_id=request_id))
                        )
                    else:
                        await send_teleop_text(
                            json.dumps(
                                {
                                    "type": "ingress_ack",
                                    "action": "queued",
                                    "ingress_accepted": True,
                                    "stage": "gateway_queue_accepted",
                                    "request_id": request_id,
                                    "replaceable": True,
                                    "final_cmd_vel_confirmed": False,
                                    "motor_confirmed": False,
                                    "input_window": next_input_window(),
                                }
                            )
                        )
                else:
                    await send_teleop_text(
                        json.dumps(
                            {
                                "type": "control_rejected",
                                "error": "unsupported_message",
                                "message": "Web teleop accepts only velocity or hold input.",
                                **(
                                    {"request_id": str(data["request_id"])}
                                    if data.get("request_id")
                                    else {}
                                ),
                            }
                        )
                    )
        except StarletteWebSocketDisconnect:
            pass
        except asyncio.TimeoutError:
            send_timed_out = True
            logger.warning("Teleop WS receive/send timed out; releasing control")
        finally:
            if registry is not None:
                registry.unregister(conn_id)
            client_count = gw._teleop_client_disconnected()
            try:
                disconnected = await asyncio.to_thread(
                    session.disconnect,
                    request_id=f"web-disconnect-{time.monotonic_ns()}",
                )
            except Exception as exc:
                logger.error("Teleop WS disconnect zero release failed: %s", exc)
                disconnected = TeleopSessionResult(False, "disconnect_failed")
            if not disconnected.accepted and hasattr(gw, "push_event"):
                gw.push_event(
                    {
                        "type": "control_rejected",
                        "data": {
                            "error": "disconnect_unconfirmed",
                            "message": "Robot did not confirm the disconnect hold.",
                            "client_id": client_id,
                        },
                    }
                )
            if media_lifecycle is not None:
                media_lifecycle.on_client_disconnect()
            logger.info("Teleop WS disconnected (%d clients)", client_count)
            if send_timed_out:
                try:
                    await close_teleop_ws(1013)
                except Exception as exc:
                    logger.debug("Teleop WS timeout close failed: %s", exc)

    async def ws_camera_endpoint(ws: StarletteWebSocket):
        await ws.accept()
        conn_id = f"camera-{id(ws)}"
        client_ip = None
        try:
            client_ip = ws.client.host if ws.client else None
        except Exception:
            pass
        registry = getattr(gw, "_ws_registry", None)
        if registry is not None:
            registry.register(conn_id, "/ws/camera", client_ip=client_ip)
        tm = getattr(gw, "_camera_module", None)
        if tm is not None and hasattr(tm, "on_camera_client_connect"):
            tm.on_camera_client_connect()
        try:
            await stream_until_disconnect(ws, send_camera_frames(ws, label="camera ws"))
        except StarletteWebSocketDisconnect:
            pass
        finally:
            if tm is not None and hasattr(tm, "on_camera_client_disconnect"):
                tm.on_camera_client_disconnect()
            if registry is not None:
                registry.unregister(conn_id)

    async def ws_cloud_endpoint(ws: StarletteWebSocket):
        await ws.accept()
        conn_id = f"cloud-{id(ws)}"
        client_ip = None
        try:
            client_ip = ws.client.host if ws.client else None
        except Exception:
            pass
        registry = getattr(gw, "_ws_registry", None)
        if registry is not None:
            registry.register(conn_id, "/ws/cloud", client_ip=client_ip)
        q, latest = gw._cloud_viewer.cloud_subscribe()
        try:
            await stream_until_disconnect(ws, send_queued_frames(ws, q, latest, label="cloud ws"))
        except StarletteWebSocketDisconnect:
            pass
        except Exception as e:
            logger.debug("cloud ws send failed: %s", e)
        finally:
            gw._cloud_viewer.cloud_unsubscribe(q)
            if registry is not None:
                registry.unregister(conn_id)

    async def ws_scan_endpoint(ws: StarletteWebSocket):
        await ws.accept()
        conn_id = f"scan-{id(ws)}"
        client_ip = None
        try:
            client_ip = ws.client.host if ws.client else None
        except Exception:
            pass
        registry = getattr(gw, "_ws_registry", None)
        if registry is not None:
            registry.register(conn_id, "/ws/scan", client_ip=client_ip)
        q, latest = gw._cloud_viewer.scan_subscribe()
        try:
            await stream_until_disconnect(ws, send_queued_frames(ws, q, latest, label="scan ws"))
        except StarletteWebSocketDisconnect:
            pass
        except Exception as e:
            logger.debug("scan ws send failed: %s", e)
        finally:
            gw._cloud_viewer.scan_unsubscribe(q)
            if registry is not None:
                registry.unregister(conn_id)

    async def ws_events_endpoint(ws: StarletteWebSocket):
        await ws.accept()
        client_id = str(ws.query_params.get("client_id") or f"events-ws-{id(ws)}")
        conn_id = f"events-{id(ws)}"
        client_ip = None
        try:
            client_ip = ws.client.host if ws.client else None
        except Exception:
            pass
        registry = getattr(gw, "_ws_registry", None)
        if registry is not None:
            registry.register(conn_id, "/ws/events", client_id=client_id, client_ip=client_ip)

        selected_event_types: set[str] | None = _parse_event_types_param(ws.query_params.get("types"))
        max_hz = _clamp_ws_max_hz(ws.query_params.get("max_hz"), default=EVENTS_WS_DEFAULT_MAX_HZ)
        include_elevation = _parse_bool_param(ws.query_params.get("include_elevation"), default=False)
        include_snapshot = _parse_bool_param(ws.query_params.get("include_snapshot"), default=True)

        q, snapshot_event_id = subscribe_with_event_id(
            gw,
            event_types=selected_event_types,
            include_elevation_payload=include_elevation,
        )
        send_lock = asyncio.Lock()
        last_tx_mono = time.monotonic()
        last_sent_by_type: dict[str, float] = {}
        pending_by_type: dict[str, dict[str, Any]] = {}

        async def _send_json(payload: Mapping[str, Any]) -> bool:
            nonlocal last_tx_mono
            text = json.dumps(dict(payload), separators=(",", ":"))
            try:
                async with send_lock:
                    await asyncio.wait_for(ws.send_text(text), timeout=REALTIME_SEND_TIMEOUT_S)
                    last_tx_mono = time.monotonic()
                return True
            except Exception as e:
                logger.debug("events ws send failed: %s", e)
                return False

        async def _flush_due_pending() -> bool:
            if not pending_by_type:
                return True
            now_mono = time.monotonic()
            min_interval = (1.0 / max_hz) if max_hz > 0.0 else 0.0
            due_types = [
                event_type
                for event_type in list(pending_by_type)
                if min_interval <= 0.0 or (now_mono - last_sent_by_type.get(event_type, 0.0)) >= min_interval
            ]
            for event_type in due_types:
                queued = pending_by_type.pop(event_type, None)
                if queued is None:
                    continue
                if selected_event_types is not None and event_type not in selected_event_types:
                    continue
                if not await _send_json(queued):
                    return False
                last_sent_by_type[event_type] = time.monotonic()
            return True

        async def _sender() -> None:
            if include_snapshot:
                snapshot = {
                    "type": "snapshot",
                    "data": await asyncio.to_thread(build_state_snapshot, gw),
                    "reliable_seq": 0,
                }
                if not await _send_json(normalize_sse_event(snapshot, event_id=snapshot_event_id)):
                    return

            while not _shutdown_requested(gw):
                if not await _flush_due_pending():
                    return

                timeout = EVENTS_WS_HEARTBEAT_S
                if pending_by_type and max_hz > 0.0:
                    now_mono = time.monotonic()
                    min_interval = 1.0 / max_hz
                    next_due = min(
                        last_sent_by_type.get(event_type, 0.0) + min_interval
                        for event_type in pending_by_type
                    )
                    timeout = max(0.005, min(EVENTS_WS_HEARTBEAT_S, next_due - now_mono))
                else:
                    since_tx = time.monotonic() - last_tx_mono
                    timeout = max(0.05, EVENTS_WS_HEARTBEAT_S - since_tx)

                try:
                    event = await asyncio.wait_for(q.get(), timeout=min(timeout, 0.5))
                except asyncio.TimeoutError:
                    if _shutdown_requested(gw):
                        return
                    if pending_by_type:
                        if not await _flush_due_pending():
                            return
                        continue
                    if (time.monotonic() - last_tx_mono) >= EVENTS_WS_HEARTBEAT_S - 0.05:
                        if not await _send_json(normalize_sse_event({"type": "ping"}, now=time.time())):
                            return
                    continue

                event_type = str(event.get("type") or "")
                if selected_event_types is not None and event_type not in selected_event_types:
                    continue
                prepared = prepare_sse_delivery(event)
                if prepared is None:
                    continue

                if max_hz > 0.0 and event_type in EVENTS_WS_THROTTLED_TYPES:
                    now_mono = time.monotonic()
                    min_interval = 1.0 / max_hz
                    if (now_mono - last_sent_by_type.get(event_type, 0.0)) < min_interval:
                        pending_by_type[event_type] = prepared
                        continue
                    pending_by_type.pop(event_type, None)
                    if not await _send_json(prepared):
                        return
                    last_sent_by_type[event_type] = time.monotonic()
                else:
                    if not await _send_json(prepared):
                        return

        async def _receiver() -> None:
            nonlocal selected_event_types, max_hz
            while not _shutdown_requested(gw):
                try:
                    message = await asyncio.wait_for(ws.receive(), timeout=0.5)
                except asyncio.TimeoutError:
                    continue
                if message["type"] == "websocket.disconnect":
                    return
                text = message.get("text")
                if not isinstance(text, str) or not text.strip():
                    continue
                try:
                    data = json.loads(text)
                except (ValueError, TypeError):
                    continue
                if not isinstance(data, Mapping):
                    continue
                msg_type = str(data.get("type") or "").strip().lower()
                if msg_type == "ping":
                    pong: dict[str, Any] = {"type": "pong", "ts": time.time()}
                    if data.get("id") is not None:
                        pong["id"] = data["id"]
                    if not await _send_json(pong):
                        return
                elif msg_type == "subscribe":
                    selected_event_types = _parse_event_types_param(data.get("types"))
                    update_subscription_event_types(gw, q, selected_event_types)
                    if selected_event_types is not None:
                        for key in list(pending_by_type):
                            if key not in selected_event_types:
                                pending_by_type.pop(key, None)
                    if "max_hz" in data:
                        max_hz = _clamp_ws_max_hz(data.get("max_hz"), default=max_hz)
                    ack = {
                        "type": "subscribed",
                        "types": sorted(selected_event_types) if selected_event_types is not None else None,
                        "max_hz": max_hz,
                        "ts": time.time(),
                    }
                    if not await _send_json(ack):
                        return
                elif msg_type == "set_rate":
                    max_hz = _clamp_ws_max_hz(data.get("max_hz"), default=max_hz)
                    if not await _send_json({"type": "rate_updated", "max_hz": max_hz, "ts": time.time()}):
                        return

        tasks = (asyncio.create_task(_sender()), asyncio.create_task(_receiver()))
        try:
            completed, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for task in completed:
                task.result()
        except StarletteWebSocketDisconnect:
            pass
        except Exception as e:
            logger.debug("events ws closed with error: %s", e)
        finally:
            for task in tasks:
                task.cancel()
            with CancelScope(shield=True):
                await asyncio.gather(*tasks, return_exceptions=True)
            unsubscribe(gw, q)
            if registry is not None:
                registry.unregister(conn_id)

    add_ws = getattr(app, "add_websocket_route", None) or app.add_api_websocket_route
    add_ws("/ws/events", ws_events_endpoint)
    add_ws("/ws/teleop", ws_teleop_endpoint)
    add_ws("/ws/camera", ws_camera_endpoint)
    add_ws("/ws/cloud", ws_cloud_endpoint)
    add_ws("/ws/scan", ws_scan_endpoint)

    @app.get(
        "/api/v1/events",
        summary="SSE event stream",
        response_class=StreamingResponse,
        responses={200: {"content": {"text/event-stream": {"schema": SSEEventEnvelope.model_json_schema()}}}},
    )
    async def sse_events(
        topic: Annotated[
            str | None,
            Query(
                description=(
                    "Optional runtime dataflow topic or alias. When set, the "
                    "SSE stream emits only Gateway events backing that stream."
                )
            ),
        ] = None,
        include_elevation: Annotated[
            bool,
            Query(
                description=(
                    "Opt in to the large /maps/elevation grid payload. "
                    "The default stream sends elevation metadata only."
                )
            ),
        ] = False,
    ):
        topic_filter = topic.strip() if isinstance(topic, str) else ""
        selected_event_types: set[str] | None = None
        subscription_payload: dict[str, Any] | None = None
        if topic_filter:
            from gateway.services.runtime.runtime_dataflow import build_runtime_dataflow_topic_detail

            detail = build_runtime_dataflow_topic_detail(gw, topic_filter)
            inspection = detail.get("inspection") if isinstance(detail.get("inspection"), Mapping) else {}
            stream_interfaces = [
                dict(item) for item in (inspection.get("stream_interfaces") or []) if isinstance(item, Mapping)
            ]
            selected_event_types = {str(item.get("event_type")) for item in stream_interfaces if item.get("event_type")}
            subscription_payload = {
                "ok": bool(detail.get("ok")) and bool(selected_event_types),
                "selector": topic_filter,
                "topic": (
                    (detail.get("topic") or {}).get("topic") if isinstance(detail.get("topic"), Mapping) else None
                ),
                "event_types": sorted(selected_event_types),
                "stream_interfaces": stream_interfaces,
                "blockers": [] if selected_event_types else ["no_gateway_sse_stream"],
            }

        # /maps/elevation is an explicit capability request.  A general map
        # scene subscription remains metadata-only unless include_elevation=1
        # is supplied by the client.
        elevation_payload = bool(
            include_elevation or topic_filter.rstrip("/") == "/maps/elevation"
        )
        q, snapshot_event_id = subscribe_with_event_id(
            gw,
            event_types=selected_event_types,
            include_elevation_payload=elevation_payload,
        )

        async def _stream():
            try:
                if subscription_payload is not None:
                    yield format_sse_message(
                        normalize_sse_event(
                            {
                                "type": "runtime_dataflow_subscription",
                                "data": subscription_payload,
                                "reliable_seq": 0,
                            },
                            event_id=snapshot_event_id,
                        ),
                        retry_ms=SSE_RETRY_MS,
                    )
                else:
                    snapshot = {
                        "type": "snapshot",
                        "data": await asyncio.to_thread(build_state_snapshot, gw),
                        "reliable_seq": 0,
                    }
                    yield format_sse_message(
                        normalize_sse_event(snapshot, event_id=snapshot_event_id),
                        retry_ms=SSE_RETRY_MS,
                    )

                last_ping_mono = time.monotonic()
                while not _shutdown_requested(gw):
                    try:
                        event = await asyncio.wait_for(q.get(), timeout=0.5)
                    except asyncio.TimeoutError:
                        if _shutdown_requested(gw):
                            break
                        if (time.monotonic() - last_ping_mono) >= 1.0:
                            last_ping_mono = time.monotonic()
                            yield format_sse_message(
                                normalize_sse_event(
                                    {"type": "ping"},
                                    now=time.time(),
                                )
                            )
                        continue
                    if selected_event_types is not None and event.get("type") not in selected_event_types:
                        continue
                    event = prepare_sse_delivery(event)
                    if event is None:
                        continue
                    last_ping_mono = time.monotonic()
                    yield format_sse_message(event)
                    await asyncio.sleep(0)
            finally:
                unsubscribe(gw, q)

        return StreamingResponse(
            _stream(),
            media_type="text/event-stream",
            headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"},
        )

"""Gateway background thread lifecycle helpers."""

from __future__ import annotations

import logging
import threading
from typing import Any

logger = logging.getLogger(__name__)


def start_background_threads(gw: Any) -> None:
    stop_event = gw._stop_event
    scheduler = getattr(gw, "_inspection_scheduler", None)
    if scheduler is not None:
        scheduler.start()
    # Start HTTP before importing gRPC/protobuf so :5050 initializes concurrently.
    if not gw._defer_server and (gw._server_thread is None or not gw._server_thread.is_alive()):
        gw._server_thread = threading.Thread(
            target=gw._run_server,
            args=(stop_event,),
            daemon=True,
            name="gateway",
        )
        gw._server_thread.start()
    if gw._grpc_server is None:
        from gateway.rpc.server import start

        gw._grpc_server = start(gw, f"{gw._host}:{gw._grpc_port}")
    if getattr(gw, "_zenoh_bridge", None) is None:
        from gateway.services.host.zenoh_bridge import start_zenoh_bridge

        start_zenoh_bridge(gw)
    if getattr(gw, "_voice_cue_bridge", None) is None:
        from gateway.services.agent.voice_cue_bridge import start_voice_cue_bridge

        start_voice_cue_bridge(gw)
    if getattr(gw, "_brainstem_telemetry", None) is None:
        from gateway.services.telemetry.brainstem_telemetry import start_brainstem_telemetry

        start_brainstem_telemetry(gw)
    if getattr(gw, "_yunzhuo_avoid_bridge", None) is None:
        from gateway.services.control.yunzhuo_avoid_bridge import start_yunzhuo_avoid_bridge

        start_yunzhuo_avoid_bridge(gw)

    if gw._drift_watchdog_enabled and (gw._drift_watchdog_thread is None or not gw._drift_watchdog_thread.is_alive()):
        gw._drift_watchdog_thread = threading.Thread(
            target=gw._drift_watchdog_loop,
            args=(stop_event,),
            daemon=True,
            name="drift_watchdog",
        )
        gw._drift_watchdog_thread.start()


def stop_background_threads(gw: Any) -> None:
    gw._stop_event.set()
    scheduler = getattr(gw, "_inspection_scheduler", None)
    if scheduler is not None:
        scheduler.stop()
    if gw._grpc_server is not None:
        gw._grpc_server.stop(0).wait(timeout=2.0)
        gw._grpc_server = None
    if getattr(gw, "_zenoh_bridge", None) is not None:
        from gateway.services.host.zenoh_bridge import stop_zenoh_bridge

        stop_zenoh_bridge(gw)
    if getattr(gw, "_voice_cue_bridge", None) is not None:
        from gateway.services.agent.voice_cue_bridge import stop_voice_cue_bridge

        stop_voice_cue_bridge(gw)
    if getattr(gw, "_brainstem_telemetry", None) is not None:
        from gateway.services.telemetry.brainstem_telemetry import stop_brainstem_telemetry

        stop_brainstem_telemetry(gw)
    if getattr(gw, "_yunzhuo_avoid_bridge", None) is not None:
        from gateway.services.control.yunzhuo_avoid_bridge import stop_yunzhuo_avoid_bridge

        stop_yunzhuo_avoid_bridge(gw)
    server = gw._server
    if server is not None:
        try:
            server.should_exit = True
        except Exception:
            logger.debug(
                "GatewayModule: failed to signal uvicorn shutdown",
                exc_info=True,
            )

    current = threading.current_thread()
    for attr_name in (
        "_server_thread",
        "_drift_watchdog_thread",
        "_brainstem_health_refresh_thread",
    ):
        thread = getattr(gw, attr_name, None)
        if thread is None:
            continue
        if thread is current:
            setattr(gw, attr_name, None)
            continue
        if thread.is_alive():
            thread.join(timeout=2.0)
            if thread.is_alive():
                logger.warning(
                    "GatewayModule: %s did not stop within timeout",
                    thread.name,
                )
                continue
        setattr(gw, attr_name, None)

"""FastAPI app assembly for GatewayModule.

GatewayModule owns runtime ports and state.  This module owns HTTP app
construction, middleware, and route registration.
"""

from __future__ import annotations

import asyncio
import logging
import os
import time
from typing import Any, Literal

logger = logging.getLogger(__name__)

GatewayProfile = Literal["full", "compact"]
GATEWAY_PROFILES: tuple[GatewayProfile, ...] = ("full", "compact")


def resolve_gateway_profile(profile: str | None = None) -> GatewayProfile:
    """Resolve the active Gateway route profile (`full` default, `compact` mobile/embedded)."""
    raw = profile if profile is not None else os.environ.get("LINGTU_GATEWAY_PROFILE", "full")
    normalized = str(raw or "full").strip().lower()
    if normalized == "compact":
        return "compact"
    if normalized not in {"", "full"}:
        logger.warning("Unknown LINGTU_GATEWAY_PROFILE=%r; falling back to 'full'", raw)
    return "full"


def build_gateway_app(gw: Any, *, profile: str | None = None):
    try:
        from fastapi import FastAPI
        from fastapi.encoders import jsonable_encoder
        from fastapi.exceptions import RequestValidationError
        from fastapi.middleware.cors import CORSMiddleware
        from fastapi.responses import JSONResponse
    except ImportError:
        logger.error("FastAPI not installed -run: pip install fastapi uvicorn")
        return None

    active_profile = resolve_gateway_profile(profile)
    cors_origins = os.environ.get(
        "LINGTU_CORS_ORIGINS",
        "http://localhost:5050,http://127.0.0.1:5050",
    ).split(",")
    app = FastAPI(
        title="LingTu Gateway",
        version="2.0",
        docs_url="/docs",
        redoc_url="/redoc",
    )
    app.state.gateway_profile = active_profile
    try:
        gw._app = app
    except (AttributeError, TypeError):
        pass
    from gateway.media_access import MediaAccessMiddleware

    app.add_middleware(
        MediaAccessMiddleware,
        required=os.environ.get("LINGTU_MEDIA_REQUIRE_TOKEN") == "1",
        viewer_token=os.environ.get("LINGTU_MEDIA_VIEWER_TOKEN"),
    )
    app.add_middleware(
        CORSMiddleware,
        allow_origins=cors_origins,
        allow_methods=["*"],
        allow_headers=["*"],
        expose_headers=[
            "Location",
            "ETag",
            "X-Lingtu-Minimap-Meta",
            "X-Lingtu-Map-Id",
            "X-Lingtu-Content-Epoch",
            "X-Lingtu-Frame-Id",
        ],
    )

    from gateway.routes.agent_workspace import register_agent_workspace_routes
    from gateway.routes.body import register_body_routes
    from gateway.routes.commands import register_command_routes
    from gateway.routes.health import register_health_routes
    from gateway.routes.mode import register_mode_routes
    from gateway.routes.sensor_control import register_sensor_control_routes
    from gateway.routes.status import register_status_routes
    from gateway.routes.video import register_video_routes
    from gateway.services.rate_limit import RateLimitMiddleware

    app.add_middleware(RateLimitMiddleware)

    # ------------------------------------------------------------------
    # Global exception handlers - structured JSON errors for all routes
    # ------------------------------------------------------------------

    @app.exception_handler(RequestValidationError)
    async def _validation_error_handler(request, exc):
        return JSONResponse(
            status_code=422,
            content=jsonable_encoder({"error": "validation_error", "detail": exc.errors()}),
        )

    @app.exception_handler(Exception)
    async def _unhandled_exception_handler(request, exc):
        """Catch-all handler: log the traceback and return a safe JSON body."""
        logger.error(
            "Unhandled exception on %s %s: %s",
            request.method,
            request.url.path,
            exc,
            exc_info=True,
        )
        return JSONResponse(
            status_code=500,
            content={
                "error": "internal_server_error",
                "message": "An unexpected error occurred. Check gateway logs.",
                "path": str(request.url.path),
            },
        )

    @app.exception_handler(asyncio.TimeoutError)
    async def _timeout_exception_handler(request, exc):
        """Return 504 when a request exceeds its time budget."""
        logger.warning(
            "Request timeout on %s %s",
            request.method,
            request.url.path,
        )
        return JSONResponse(
            status_code=504,
            content={
                "error": "gateway_timeout",
                "message": "The request exceeded its time budget.",
                "path": str(request.url.path),
            },
        )

    # ------------------------------------------------------------------
    # Request timing middleware - adds X-Response-Time header
    # ------------------------------------------------------------------

    @app.middleware("http")
    async def _timing_middleware(request, call_next):
        start = time.perf_counter()
        response = await call_next(request)
        elapsed_ms = (time.perf_counter() - start) * 1000.0
        response.headers["X-Response-Time-Ms"] = f"{elapsed_ms:.1f}"
        return response

    # Slim lt-agent semantic sidecar & SDK HTTP surface; pure-Rust lingtu_gateway
    # owns primary maps, navigation, inspection, recordings, realtime, and teleop routes.
    register_status_routes(app, gw)
    register_health_routes(app, gw)
    register_mode_routes(app, gw)
    register_command_routes(app, gw, profile=active_profile)
    if active_profile != "compact":
        register_agent_workspace_routes(app, gw)
    register_body_routes(app, gw)
    if active_profile != "compact":
        register_sensor_control_routes(app, gw)
    register_video_routes(app, gw)

    return app

"""App and web client routes for GatewayModule."""

from __future__ import annotations

from gateway.schemas import (
    AppBootstrapResponse,
    AppCapabilitiesResponse,
    AppTrafficResponse,
)
from gateway.services.host.app_bootstrap import (
    build_app_bootstrap,
    build_app_capabilities,
    build_app_traffic,
)


def register_app_routes(app, gw, *, profile: str = "full") -> None:
    if profile != "compact":
        from gateway.routes.amap import register_amap_routes

        register_amap_routes(app)

    @app.get("/api/v1/geography/location", summary="Fresh WGS84 position from the robot GNSS owner")
    def geographic_location_snapshot():
        from fastapi.responses import JSONResponse

        from gateway.services.telemetry.geography import geographic_location

        return JSONResponse(geographic_location(), headers={"Cache-Control": "no-store"})

    @app.get(
        "/api/v1/app/bootstrap",
        summary="App/Web bootstrap snapshot",
        response_model=AppBootstrapResponse,
    )
    async def app_bootstrap():
        return build_app_bootstrap(gw)

    @app.get(
        "/api/v1/app/capabilities",
        summary="App/Web API capability manifest",
        response_model=AppCapabilitiesResponse,
    )
    async def app_capabilities():
        return build_app_capabilities(gw)

    @app.get(
        "/api/v1/app/traffic",
        summary="App/Web realtime traffic and client polling policy",
        response_model=AppTrafficResponse,
    )
    async def app_traffic():
        return build_app_traffic(gw)

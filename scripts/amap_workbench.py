"""Local interactive Amap setup and car-style route navigation workbench.

Binds strictly to loopback (127.0.0.1) so users can configure Amap keys,
verify live connectivity, search POIs, and test walking routes directly in
the browser without manually editing JSON files.
"""

from __future__ import annotations

import argparse
import asyncio
import math
import sys
from pathlib import Path
from typing import Any

_REPO_ROOT = Path(__file__).resolve().parents[1]
_SRC_DIR = _REPO_ROOT / "src"
if str(_SRC_DIR) not in sys.path:
    sys.path.insert(0, str(_SRC_DIR))

from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import HTMLResponse, JSONResponse, Response

from decision.openxnav.map_snapshot import encode_png_data_url, render_route_map_png
from decision.semantic_navigation.route_provider import (
    GeoReference,
    MacroRoute,
    MacroStep,
    gcj02_to_wgs84,
    map_walk_type,
)
from gateway.services.geography import (
    geographic_location,
    load_amap_config,
    plan_geographic_route,
    proxy_amap_service,
    save_amap_config,
    search_geographic_pois,
    verify_amap_web_key,
)

_HTML_PATH = _SRC_DIR / "gateway" / "static" / "amap_workbench.html"


def _build_route_preview_png(route_dict: dict[str, Any], dest_name: str) -> str:
    poly = route_dict.get("polyline_gcj02") or []
    if len(poly) < 2:
        raise ValueError("route polyline is empty")
    o_lng, o_lat = gcj02_to_wgs84(float(poly[0][0]), float(poly[0][1]))
    georef = GeoReference(origin_lat_deg=o_lat, origin_lng_deg=o_lng)

    pts_local: list[tuple[float, float]] = []
    pts_ll: list[tuple[float, float]] = []
    for lng_g, lat_g in poly:
        ll = (float(lng_g), float(lat_g))
        pts_ll.append(ll)
        w_lng, w_lat = gcj02_to_wgs84(ll[0], ll[1])
        x_m, y_m = georef.wgs84_to_local(w_lng, w_lat)
        pts_local.append((x_m, y_m))

    steps_raw = route_dict.get("steps") or []
    steps: list[MacroStep] = []
    for idx, s in enumerate(steps_raw):
        wt_code, facility = map_walk_type(s.get("walk_type") or "0")
        i0 = min(idx, len(pts_local) - 1)
        i1 = min(idx + 1, len(pts_local) - 1)
        steps.append(
            MacroStep(
                index=idx,
                instruction=str(s.get("instruction") or ""),
                orientation="",
                road_name=str(s.get("road_name") or ""),
                step_distance_m=float(s.get("distance_m") or 0.0),
                duration_s=float(s.get("duration_s") or 0.0),
                action="",
                assistant_action="",
                walk_type_code=wt_code,
                facility=facility,
                polyline_lnglat=(pts_ll[i0], pts_ll[i1]),
                polyline_xy=(pts_local[i0], pts_local[i1]),
            )
        )

    plan = MacroRoute(
        route_index=0,
        origin_lnglat=pts_ll[0],
        destination_lnglat=pts_ll[-1],
        distance_m=float(route_dict.get("distance_m") or 0.0),
        duration_s=float(route_dict.get("duration_s") or 0.0),
        steps=tuple(steps),
        polyline_xy=tuple(pts_local),
    )
    png_bytes = render_route_map_png(
        plan,
        robot_xy=pts_local[0],
        robot_yaw_rad=math.atan2(pts_local[1][1] - pts_local[0][1], pts_local[1][0] - pts_local[0][0]),
        dest_name=dest_name or "DEST",
    )
    return encode_png_data_url(png_bytes)


def create_app() -> FastAPI:
    app = FastAPI(title="LingTu Amap Workbench", docs_url=None, redoc_url=None)

    @app.get("/", response_class=HTMLResponse)
    async def index():
        return HTMLResponse(_HTML_PATH.read_text(encoding="utf-8"), headers={"Cache-Control": "no-store"})

    @app.get("/api/v1/geography/location")
    async def get_location():
        return JSONResponse(await asyncio.to_thread(geographic_location), headers={"Cache-Control": "no-store"})

    @app.get("/api/v1/geography/map-config")
    async def get_map_config():
        return JSONResponse(await asyncio.to_thread(load_amap_config), headers={"Cache-Control": "no-store"})

    @app.put("/api/v1/geography/map-config")
    async def put_map_config(body: dict[str, Any]):
        try:
            data = await asyncio.to_thread(
                save_amap_config,
                key=body.get("key"),
                security_code=body.get("security_code"),
                web_key=body.get("web_key"),
            )
        except ValueError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        return JSONResponse(data, headers={"Cache-Control": "no-store"})

    @app.post("/api/v1/geography/verify")
    async def post_verify(body: dict[str, Any] | None = None):
        explicit = str(body.get("web_key") or "").strip() if isinstance(body, dict) else ""
        return JSONResponse(
            await asyncio.to_thread(verify_amap_web_key, explicit or None),
            headers={"Cache-Control": "no-store"},
        )

    @app.post("/api/v1/geography/poi-search")
    async def post_poi_search(body: dict[str, Any]):
        keywords = str(body.get("keywords") or "").strip()
        if not keywords:
            raise HTTPException(status_code=422, detail="keywords are required")
        loc_raw = body.get("location")
        loc: tuple[float, float] | None = None
        if isinstance(loc_raw, dict) and loc_raw.get("longitude") is not None and loc_raw.get("latitude") is not None:
            try:
                lng_v, lat_v = float(loc_raw["longitude"]), float(loc_raw["latitude"])
                if math.isfinite(lng_v) and math.isfinite(lat_v):
                    loc = (lng_v, lat_v)
            except (TypeError, ValueError):
                loc = None
        bounds_raw = body.get("bounds_gcj02")
        bounds: tuple[float, float, float, float] | None = None
        if isinstance(bounds_raw, list) and len(bounds_raw) == 4:
            try:
                vals = tuple(float(v) for v in bounds_raw)
                if all(math.isfinite(v) for v in vals):
                    bounds = vals  # type: ignore[assignment]
            except (TypeError, ValueError):
                bounds = None
        result = await asyncio.to_thread(
            search_geographic_pois,
            keywords=keywords,
            city=str(body.get("city") or ""),
            location_gcj02=loc,
            bounds_gcj02=bounds,
            limit=int(body.get("limit") or 8),
        )
        return JSONResponse(result, status_code=200 if result.get("ok") else 503, headers={"Cache-Control": "no-store"})

    @app.post("/api/v1/geography/route")
    async def post_route(body: dict[str, Any]):
        origin = body.get("origin") if isinstance(body.get("origin"), dict) else {}
        dest = body.get("destination") if isinstance(body.get("destination"), dict) else {}
        try:
            dest_lng = float(dest["longitude"])
            dest_lat = float(dest["latitude"])
            origin_lng = float(origin["longitude"]) if origin.get("longitude") is not None else None
            origin_lat = float(origin["latitude"]) if origin.get("latitude") is not None else None
        except (KeyError, TypeError, ValueError) as exc:
            raise HTTPException(status_code=422, detail="valid coordinates are required") from exc
        result = await asyncio.to_thread(
            plan_geographic_route,
            origin_lng=origin_lng,
            origin_lat=origin_lat,
            dest_lng=dest_lng,
            dest_lat=dest_lat,
            origin_datum=str(origin.get("datum") or "GCJ02"),
            dest_datum=str(dest.get("datum") or "GCJ02"),
        )
        return JSONResponse(result, status_code=200 if result.get("ok") else 503, headers={"Cache-Control": "no-store"})

    @app.post("/api/v1/geography/route-preview")
    async def post_route_preview(body: dict[str, Any]):
        route_dict = body.get("route")
        if not isinstance(route_dict, dict):
            raise HTTPException(status_code=422, detail="route object is required")
        try:
            url = await asyncio.to_thread(_build_route_preview_png, route_dict, str(body.get("dest_name") or ""))
        except ValueError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        return JSONResponse({"ok": True, "image_data_url": url}, headers={"Cache-Control": "no-store"})

    @app.get("/_AMapService/{path:path}")
    async def proxy_amap(path: str, request: Request):
        status_code, content, media_type = await asyncio.to_thread(proxy_amap_service, path, request.url.query)
        return Response(content=content, status_code=status_code, media_type=media_type, headers={"Cache-Control": "no-store"})

    return app


def main() -> None:
    parser = argparse.ArgumentParser(description="LingTu local interactive Amap setup & route workbench")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default loopback only)")
    parser.add_argument("--port", type=int, default=5055, help="Bind port (default 5055)")
    args = parser.parse_args()

    import uvicorn

    uvicorn.run(create_app(), host=args.host, port=args.port, log_level="warning")


if __name__ == "__main__":
    main()

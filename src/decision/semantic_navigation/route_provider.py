"""Amap (AutoNavi) Web Service v3 compatible route client and drift-tolerant follower.

Targets real ``https://restapi.amap.com`` endpoints (``/v3/place/text``,
``/v3/direction/walking``, ``/v3/geocode/regeo``) and seamlessly switches to a
local simulation mirror via ``AMAP_BASE_URL`` with zero caller changes.

Coordinate boundary:
- Real GNSS hardware (including LingTu ``lingtu_gnss_dds``) emits WGS-84.
- Amap Web APIs accept and return GCJ-02 (``"lng,lat"``).
- Local robot planning/avoidance runs in right-handed ENU meters.
"""

from __future__ import annotations

import json
import math
import os
import sys
import urllib.parse
import urllib.request
from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum
from itertools import pairwise
from pathlib import Path
from typing import Any

_EARTH_A = 6_378_245.0
_EARTH_EE = 0.00669342162296594323
_WGS84_A = 6_378_137.0
_WGS84_F = 1.0 / 298.257223563
_WGS84_E2 = _WGS84_F * (2.0 - _WGS84_F)


def _out_of_china(lng: float, lat: float) -> bool:
    return not (72.004 <= lng <= 137.8347 and 0.8293 <= lat <= 55.8271)


def _gcj_delta(lng: float, lat: float) -> tuple[float, float]:
    x = lng - 105.0
    y = lat - 35.0
    dlat = (
        -100.0
        + 2.0 * x
        + 3.0 * y
        + 0.2 * y * y
        + 0.1 * x * y
        + 0.2 * math.sqrt(abs(x))
        + (20.0 * math.sin(6.0 * x * math.pi) + 20.0 * math.sin(2.0 * x * math.pi)) * 2.0 / 3.0
        + (20.0 * math.sin(y * math.pi) + 40.0 * math.sin(y / 3.0 * math.pi)) * 2.0 / 3.0
        + (160.0 * math.sin(y / 12.0 * math.pi) + 320.0 * math.sin(y * math.pi / 30.0)) * 2.0 / 3.0
    )
    dlng = (
        300.0
        + x
        + 2.0 * y
        + 0.1 * x * x
        + 0.1 * x * y
        + 0.1 * math.sqrt(abs(x))
        + (20.0 * math.sin(6.0 * x * math.pi) + 20.0 * math.sin(2.0 * x * math.pi)) * 2.0 / 3.0
        + (20.0 * math.sin(x * math.pi) + 40.0 * math.sin(x / 3.0 * math.pi)) * 2.0 / 3.0
        + (150.0 * math.sin(x / 12.0 * math.pi) + 300.0 * math.sin(x / 30.0 * math.pi)) * 2.0 / 3.0
    )
    rad_lat = math.radians(lat)
    magic = math.sin(rad_lat)
    magic = 1.0 - _EARTH_EE * magic * magic
    sqrt_magic = math.sqrt(magic)
    dlat = (dlat * 180.0) / ((_EARTH_A * (1.0 - _EARTH_EE)) / (magic * sqrt_magic) * math.pi)
    dlng = (dlng * 180.0) / (_EARTH_A / sqrt_magic * math.cos(rad_lat) * math.pi)
    return dlng, dlat


def wgs84_to_gcj02(lng: float, lat: float) -> tuple[float, float]:
    """Convert WGS-84 (lng, lat) degrees to GCJ-02 (lng, lat) degrees."""
    if _out_of_china(lng, lat):
        return (float(lng), float(lat))
    dlng, dlat = _gcj_delta(lng, lat)
    return (float(lng + dlng), float(lat + dlat))


def gcj02_to_wgs84(lng: float, lat: float) -> tuple[float, float]:
    """Invert GCJ-02 (lng, lat) to WGS-84 (< 0.05 m residual via fixed-point iteration)."""
    if _out_of_china(lng, lat):
        return (float(lng), float(lat))
    w_lng, w_lat = float(lng), float(lat)
    for _ in range(4):
        g_lng, g_lat = wgs84_to_gcj02(w_lng, w_lat)
        w_lng += lng - g_lng
        w_lat += lat - g_lat
    return (w_lng, w_lat)


@dataclass(frozen=True)
class GeoReference:
    """Explicit local-world <-> WGS-84 <-> GCJ-02 georeference matching GnssConfig."""

    origin_lat_deg: float
    origin_lng_deg: float
    origin_alt_m: float = 0.0
    world_to_enu_yaw_deg: float = 0.0
    gcj02_enabled: bool = True

    def __post_init__(self) -> None:
        if not (-90.0 <= self.origin_lat_deg <= 90.0 and -180.0 <= self.origin_lng_deg <= 180.0):
            raise ValueError("origin lat/lng out of bounds")
        if not math.isfinite(self.world_to_enu_yaw_deg):
            raise ValueError("world_to_enu_yaw_deg must be finite")

    def _meters_per_deg(self) -> tuple[float, float]:
        lat_rad = math.radians(self.origin_lat_deg)
        sin_lat = math.sin(lat_rad)
        denom = math.sqrt(1.0 - _WGS84_E2 * sin_lat * sin_lat)
        n_rad = _WGS84_A / denom
        m_rad = _WGS84_A * (1.0 - _WGS84_E2) / (denom**3)
        m_per_deg_lat = math.radians(1.0) * m_rad
        m_per_deg_lng = math.radians(1.0) * n_rad * math.cos(lat_rad)
        return m_per_deg_lng, m_per_deg_lat

    def local_to_wgs84(self, x_m: float, y_m: float) -> tuple[float, float]:
        """Convert local world (x, y) meters to WGS-84 (lng, lat)."""
        yaw = math.radians(self.world_to_enu_yaw_deg)
        east = math.cos(yaw) * x_m - math.sin(yaw) * y_m
        north = math.sin(yaw) * x_m + math.cos(yaw) * y_m
        m_lng, m_lat = self._meters_per_deg()
        return (self.origin_lng_deg + east / m_lng, self.origin_lat_deg + north / m_lat)

    def wgs84_to_local(self, lng: float, lat: float) -> tuple[float, float]:
        """Convert WGS-84 (lng, lat) to local world (x, y) meters."""
        m_lng, m_lat = self._meters_per_deg()
        east = (lng - self.origin_lng_deg) * m_lng
        north = (lat - self.origin_lat_deg) * m_lat
        yaw = math.radians(self.world_to_enu_yaw_deg)
        x_m = math.cos(yaw) * east + math.sin(yaw) * north
        y_m = -math.sin(yaw) * east + math.cos(yaw) * north
        return (float(x_m), float(y_m))

    def local_to_amap(self, x_m: float, y_m: float) -> tuple[float, float]:
        """Convert local (x, y) meters to Amap API (lng, lat) in GCJ-02 (when enabled)."""
        w_lng, w_lat = self.local_to_wgs84(x_m, y_m)
        return wgs84_to_gcj02(w_lng, w_lat) if self.gcj02_enabled else (w_lng, w_lat)

    def amap_to_local(self, lng: float, lat: float) -> tuple[float, float]:
        """Convert Amap API (lng, lat) to local world (x, y) meters."""
        w_lng, w_lat = gcj02_to_wgs84(lng, lat) if self.gcj02_enabled else (lng, lat)
        return self.wgs84_to_local(w_lng, w_lat)


def format_lnglat(lng: float, lat: float) -> str:
    """Format (lng, lat) respecting Amap's <= 6 decimal places rule."""
    return f"{float(lng):.6f},{float(lat):.6f}"


def parse_lnglat(raw: str) -> tuple[float, float]:
    parts = str(raw).strip().split(",")
    if len(parts) != 2:
        raise ValueError(f"invalid lng,lat string: {raw!r}")
    lng, lat = float(parts[0]), float(parts[1])
    if not (math.isfinite(lng) and math.isfinite(lat)):
        raise ValueError(f"non-finite lng,lat: {raw!r}")
    return (lng, lat)


def parse_polyline(raw: str) -> tuple[tuple[float, float], ...]:
    """Parse Amap semicolon-delimited ``'lng,lat;lng,lat'`` string."""
    if not raw:
        return ()
    out: list[tuple[float, float]] = []
    for token in str(raw).split(";"):
        tok = token.strip()
        if not tok:
            continue
        out.append(parse_lnglat(tok))
    return tuple(out)


class WalkFacility(str, Enum):
    """Normalized walking facility mapped from Amap ``walk_type`` codes."""

    ROAD = "road"
    CROSSWALK = "crosswalk"
    UNDERPASS = "underpass"
    OVERPASS = "overpass"
    SUBWAY_PASSAGE = "subway_passage"
    PARK_PLAZA = "park_plaza"
    ESCALATOR = "escalator"
    ELEVATOR = "elevator"
    BUILDING_GATE = "building_gate"
    STAIRS = "stairs"
    OTHER = "other"


_WALK_TYPE_MAP: dict[str, WalkFacility] = {
    "0": WalkFacility.ROAD,
    "1": WalkFacility.CROSSWALK,
    "3": WalkFacility.UNDERPASS,
    "4": WalkFacility.OVERPASS,
    "5": WalkFacility.SUBWAY_PASSAGE,
    "6": WalkFacility.PARK_PLAZA,
    "7": WalkFacility.PARK_PLAZA,
    "8": WalkFacility.ESCALATOR,
    "9": WalkFacility.ELEVATOR,
    "11": WalkFacility.OVERPASS,
    "12": WalkFacility.BUILDING_GATE,
    "20": WalkFacility.STAIRS,
    "21": WalkFacility.STAIRS,
}


def map_walk_type(code: Any) -> tuple[str, WalkFacility]:
    s = str(code if code is not None else "0").strip() or "0"
    return s, _WALK_TYPE_MAP.get(s, WalkFacility.OTHER)


def _as_float(val: Any, default: float = 0.0) -> float:
    if val is None or val == "" or isinstance(val, bool):
        return default
    try:
        out = float(val)
        return out if math.isfinite(out) else default
    except (TypeError, ValueError):
        return default


def _as_str(val: Any) -> str:
    if val is None or isinstance(val, (list, dict)):
        return ""
    return str(val).strip()


@dataclass(frozen=True)
class AmapPOI:
    poi_id: str
    name: str
    address: str
    lnglat: tuple[float, float]
    local_xy: tuple[float, float]
    type_name: str = ""
    typecode: str = ""


@dataclass(frozen=True)
class RegeoInfo:
    formatted_address: str
    roads: tuple[dict[str, Any], ...] = ()
    roadinters: tuple[dict[str, Any], ...] = ()


@dataclass(frozen=True)
class MacroStep:
    index: int
    instruction: str
    orientation: str
    road_name: str
    step_distance_m: float
    duration_s: float
    action: str
    assistant_action: str
    walk_type_code: str
    facility: WalkFacility
    polyline_lnglat: tuple[tuple[float, float], ...]
    polyline_xy: tuple[tuple[float, float], ...]


@dataclass(frozen=True)
class MacroRoute:
    route_index: int
    origin_lnglat: tuple[float, float]
    destination_lnglat: tuple[float, float]
    distance_m: float
    duration_s: float
    steps: tuple[MacroStep, ...]
    polyline_xy: tuple[tuple[float, float], ...]
    contains_forbidden_facility: bool = False


class AmapAPIError(RuntimeError):
    """Raised when an Amap-compatible REST call fails or returns non-OK status."""


def _read_amap_disk_config() -> dict[str, str]:
    """Fallback lookup for ``amap.json`` (supports direct ``web_key`` or cloud ``proxy_url``/``proxy_token``)."""
    override = os.environ.get("LINGTU_AMAP_CONFIG", "").strip()
    if override:
        path = Path(override).expanduser()
    elif sys.platform == "win32":
        base = os.environ.get("LOCALAPPDATA", "").strip()
        path = (Path(base) if base else Path.home()) / "LingTu" / "amap.json"
    else:
        path = Path("/etc/lingtu/amap.json")
    try:
        data = json.loads(path.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError):
        return {}
    if not isinstance(data, dict):
        return {}
    return {k: v.strip() for k, v in data.items() if isinstance(v, str) and v.strip()}


class AmapRouteClient:
    """Drop-in Amap Web Service v3 HTTP client (real Amap, cloud Geo Gateway, or local sim mirror)."""

    def __init__(
        self,
        *,
        base_url: str | None = None,
        api_key: str | None = None,
        proxy_token: str | None = None,
        georef: GeoReference,
        timeout_s: float = 5.0,
    ) -> None:
        disk = _read_amap_disk_config()
        raw_url = (
            base_url
            or os.environ.get("AMAP_BASE_URL")
            or os.environ.get("LINGTU_GEO_PROXY_URL")
            or disk.get("proxy_url")
            or "https://restapi.amap.com"
        )
        self.base_url = raw_url.strip().rstrip("/")
        self.proxy_token = (
            proxy_token
            if proxy_token is not None
            else (os.environ.get("LINGTU_GEO_PROXY_TOKEN", "").strip() or disk.get("proxy_token", ""))
        )
        using_cloud_proxy = bool(api_key is None and self.proxy_token and self.base_url != "https://restapi.amap.com")
        self.api_key = (
            ""
            if using_cloud_proxy
            else (
                api_key
                if api_key is not None
                else (
                    os.environ.get("AMAP_WEB_KEY", "").strip()
                    or os.environ.get("AMAP_API_KEY", "").strip()
                    or disk.get("web_key", "")
                )
            )
        )
        self.georef = georef
        self.timeout_s = max(0.5, float(timeout_s))

        parsed = urllib.parse.urlparse(self.base_url)
        host = (parsed.hostname or "").lower()
        is_local = host in {"127.0.0.1", "localhost", "::1"}
        self._opener = (
            urllib.request.build_opener(urllib.request.ProxyHandler({}))
            if is_local
            else urllib.request.build_opener()
        )

    def _get_json(self, path: str, params: dict[str, Any]) -> dict[str, Any]:
        query_items = {k: str(v) for k, v in params.items() if v is not None and v != ""}
        if self.api_key:
            query_items.setdefault("key", self.api_key)
        query_items.setdefault("output", "json")
        url = f"{self.base_url}{path}?{urllib.parse.urlencode(query_items)}"
        headers = {"Accept": "application/json"}
        if self.proxy_token and self.base_url != "https://restapi.amap.com":
            headers["Authorization"] = f"Bearer {self.proxy_token}"
        req = urllib.request.Request(url, headers=headers)
        try:
            with self._opener.open(req, timeout=self.timeout_s) as resp:
                data = json.loads(resp.read().decode("utf-8"))
        except Exception as exc:
            raise AmapAPIError(f"Amap request failed ({path}): {exc}") from exc

        status = str(data.get("status", ""))
        infocode = str(data.get("infocode", ""))
        if status != "1" or (infocode and infocode != "10000"):
            raise AmapAPIError(
                f"Amap error on {path}: status={status!r} infocode={infocode!r} info={data.get('info')!r}"
            )
        return data

    def search_poi(
        self,
        keywords: str,
        *,
        region: str | None = None,
        city_limit: bool = False,
        types: str | None = None,
        page_size: int = 5,
    ) -> list[AmapPOI]:
        """Query ``GET /v3/place/text`` and project each POI into local ENU meters."""
        data = self._get_json(
            "/v3/place/text",
            {
                "keywords": keywords,
                "types": types,
                "city": region,
                "citylimit": "true" if city_limit else "false",
                "offset": max(1, min(25, int(page_size))),
                "page": 1,
                "extensions": "base",
            },
        )
        pois: list[AmapPOI] = []
        for row in data.get("pois") or ():
            loc_raw = _as_str(row.get("location"))
            if not loc_raw:
                continue
            lng, lat = parse_lnglat(loc_raw)
            pois.append(
                AmapPOI(
                    poi_id=_as_str(row.get("id")),
                    name=_as_str(row.get("name")),
                    address=_as_str(row.get("address")),
                    lnglat=(lng, lat),
                    local_xy=self.georef.amap_to_local(lng, lat),
                    type_name=_as_str(row.get("type")),
                    typecode=_as_str(row.get("typecode")),
                )
            )
        return pois

    def plan_walking(
        self,
        origin_xy: tuple[float, float],
        dest_xy: tuple[float, float],
        *,
        origin_is_lnglat: bool = False,
        dest_is_lnglat: bool = False,
        origin_id: str | None = None,
        destination_id: str | None = None,
        alternative_route: int = 3,
        isindoor: int = 0,
        reject_escalator: bool = True,
    ) -> list[MacroRoute]:
        """Query ``GET /v3/direction/walking`` and decode steps + ENU polylines."""
        o_lng, o_lat = (
            (float(origin_xy[0]), float(origin_xy[1]))
            if origin_is_lnglat
            else self.georef.local_to_amap(origin_xy[0], origin_xy[1])
        )
        d_lng, d_lat = (
            (float(dest_xy[0]), float(dest_xy[1]))
            if dest_is_lnglat
            else self.georef.local_to_amap(dest_xy[0], dest_xy[1])
        )
        data = self._get_json(
            "/v3/direction/walking",
            {
                "origin": format_lnglat(o_lng, o_lat),
                "destination": format_lnglat(d_lng, d_lat),
                "origin_id": origin_id,
                "destination_id": destination_id,
                "alternative_route": max(1, min(3, int(alternative_route))),
                "isindoor": int(isindoor),
            },
        )
        return parse_walking_response(data, self.georef, reject_escalator=reject_escalator)

    def regeo(
        self,
        pos_xy: tuple[float, float],
        *,
        is_lnglat: bool = False,
        extensions: str = "all",
    ) -> RegeoInfo:
        """Query ``GET /v3/geocode/regeo`` for nearby road and intersection context."""
        lng, lat = (
            (float(pos_xy[0]), float(pos_xy[1]))
            if is_lnglat
            else self.georef.local_to_amap(pos_xy[0], pos_xy[1])
        )
        data = self._get_json(
            "/v3/geocode/regeo",
            {"location": format_lnglat(lng, lat), "extensions": extensions},
        )
        regeo = data.get("regeocode") or {}
        return RegeoInfo(
            formatted_address=_as_str(regeo.get("formatted_address")),
            roads=tuple(r for r in (regeo.get("roads") or ()) if isinstance(r, dict)),
            roadinters=tuple(r for r in (regeo.get("roadinters") or ()) if isinstance(r, dict)),
        )


def parse_walking_response(
    data: dict[str, Any],
    georef: GeoReference,
    *,
    reject_escalator: bool = True,
) -> list[MacroRoute]:
    """Parse Amap ``/v5/direction/walking`` JSON (supports both flat and nested navi/polyline)."""
    route = data.get("route") or {}
    origin_ll = parse_lnglat(route["origin"]) if route.get("origin") else (0.0, 0.0)
    dest_ll = parse_lnglat(route["destination"]) if route.get("destination") else (0.0, 0.0)

    parsed_routes: list[MacroRoute] = []
    for p_idx, path_obj in enumerate(route.get("paths") or ()):
        path_cost = path_obj.get("cost") if isinstance(path_obj.get("cost"), dict) else {}
        total_dist = _as_float(path_obj.get("distance"), 0.0)
        total_dur = _as_float(path_cost.get("duration", path_obj.get("duration")), 0.0)

        steps: list[MacroStep] = []
        full_xy: list[tuple[float, float]] = []
        has_forbidden = False

        for s_idx, step_obj in enumerate(path_obj.get("steps") or ()):
            step_cost = step_obj.get("cost") if isinstance(step_obj.get("cost"), dict) else {}
            # Accept official flat step["navi"]/step["polyline"] and third-party cost.navi nesting.
            navi = step_obj.get("navi") if isinstance(step_obj.get("navi"), dict) else None
            if navi is None and isinstance(step_cost.get("navi"), dict):
                navi = step_cost["navi"]
            navi = navi or {}

            poly_raw = _as_str(step_obj.get("polyline")) or _as_str(navi.get("polyline"))
            poly_ll = parse_polyline(poly_raw)
            poly_xy = tuple(georef.amap_to_local(lng, lat) for lng, lat in poly_ll)

            wt_code, facility = map_walk_type(
                navi.get("walk_type", step_obj.get("walk_type", "0"))
            )
            if facility == WalkFacility.ESCALATOR:
                has_forbidden = True

            step_dist = _as_float(step_obj.get("step_distance", step_obj.get("distance")), 0.0)
            step_dur = _as_float(step_cost.get("duration", step_obj.get("duration")), 0.0)
            steps.append(
                MacroStep(
                    index=s_idx,
                    instruction=_as_str(step_obj.get("instruction")),
                    orientation=_as_str(step_obj.get("orientation")),
                    road_name=_as_str(step_obj.get("road_name")) or _as_str(step_obj.get("road")),
                    step_distance_m=step_dist,
                    duration_s=step_dur,
                    action=_as_str(navi.get("action", step_obj.get("action"))),
                    assistant_action=_as_str(
                        navi.get("assistant_action", step_obj.get("assistant_action"))
                    ),
                    walk_type_code=wt_code,
                    facility=facility,
                    polyline_lnglat=poly_ll,
                    polyline_xy=poly_xy,
                )
            )
            for pt in poly_xy:
                if not full_xy or math.hypot(pt[0] - full_xy[-1][0], pt[1] - full_xy[-1][1]) > 0.05:
                    full_xy.append(pt)

        parsed_routes.append(
            MacroRoute(
                route_index=p_idx,
                origin_lnglat=origin_ll,
                destination_lnglat=dest_ll,
                distance_m=total_dist,
                duration_s=total_dur,
                steps=tuple(steps),
                polyline_xy=tuple(full_xy),
                contains_forbidden_facility=has_forbidden,
            )
        )

    if reject_escalator:
        safe = [r for r in parsed_routes if not r.contains_forbidden_facility]
        if safe:
            return safe
    return parsed_routes


@dataclass(frozen=True)
class GuidanceTarget:
    """Rolling macro guidance emitted to mid-level decision and 3D obstacle avoidance."""

    subgoal_xy: tuple[float, float]
    active_step_idx: int
    instruction: str
    road_name: str
    facility: WalkFacility
    action: str
    assistant_action: str
    cross_track_error_m: float
    step_remaining_m: float
    route_remaining_m: float
    off_route: bool
    reached_destination: bool
    active_route_index: int


def _project_point_on_polyline(
    xy: tuple[float, float], pts: Sequence[tuple[float, float]]
) -> tuple[int, float, float, tuple[float, float]]:
    """Return (seg_idx, seg_t, min_dist_m, closest_xy) along a 2D polyline."""
    if len(pts) == 1:
        d = math.hypot(xy[0] - pts[0][0], xy[1] - pts[0][1])
        return (0, 0.0, d, pts[0])
    best_i = 0
    best_t = 0.0
    best_d = float("inf")
    best_pt = pts[0]
    px, py = xy
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        vx, vy = bx - ax, by - ay
        v2 = vx * vx + vy * vy
        t = 0.0 if v2 < 1e-12 else max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / v2))
        cx, cy = ax + t * vx, ay + t * vy
        d = math.hypot(px - cx, py - cy)
        if d < best_d:
            best_d = d
            best_i = i
            best_t = t
            best_pt = (cx, cy)
    return (best_i, best_t, best_d, best_pt)


def _advance_along_polyline(
    pts: Sequence[tuple[float, float]], seg_idx: int, seg_t: float, lookahead_m: float
) -> tuple[tuple[float, float], float]:
    """Walk lookahead_m forward from (seg_idx, seg_t) and return (target_xy, remaining_m)."""
    if len(pts) == 1:
        return (pts[0], 0.0)
    ax, ay = pts[seg_idx]
    bx, by = pts[seg_idx + 1]
    cur = (ax + seg_t * (bx - ax), ay + seg_t * (by - ay))

    rem_total = math.hypot(bx - cur[0], by - cur[1])
    for j in range(seg_idx + 1, len(pts) - 1):
        rem_total += math.hypot(pts[j + 1][0] - pts[j][0], pts[j + 1][1] - pts[j][1])

    need = max(0.0, float(lookahead_m))
    p0 = cur
    for j in range(seg_idx, len(pts) - 1):
        p1 = pts[j + 1]
        seg_len = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        if seg_len >= need and seg_len > 1e-9:
            frac = need / seg_len
            return ((p0[0] + frac * (p1[0] - p0[0]), p0[1] + frac * (p1[1] - p0[1])), rem_total)
        need -= seg_len
        p0 = p1
    return (pts[-1], rem_total)


class RouteFollower:
    """GPS-style macro route tracker with lookahead projection and blocked-route failover."""

    def __init__(
        self,
        routes: Sequence[MacroRoute],
        *,
        lookahead_m: float = 8.0,
        step_advance_radius_m: float = 2.2,
        goal_radius_m: float = 1.8,
        reroute_threshold_m: float = 12.0,
    ) -> None:
        if not routes:
            raise ValueError("RouteFollower requires at least one MacroRoute")
        self._routes = list(routes)
        self._active_route_pos = 0
        self._step_idx = 0
        self._blocked_zones: list[tuple[float, float, float]] = []
        self.lookahead_m = float(lookahead_m)
        self.step_advance_radius_m = float(step_advance_radius_m)
        self.goal_radius_m = float(goal_radius_m)
        self.reroute_threshold_m = float(reroute_threshold_m)

    @property
    def active_route(self) -> MacroRoute:
        return self._routes[self._active_route_pos]

    @property
    def active_step(self) -> MacroStep:
        steps = self.active_route.steps
        return steps[min(self._step_idx, len(steps) - 1)]

    def set_routes(self, routes: Sequence[MacroRoute]) -> None:
        if not routes:
            raise ValueError("routes must be non-empty")
        self._routes = list(routes)
        self._active_route_pos = 0
        self._step_idx = 0

    def _route_hits_blocked(self, route: MacroRoute) -> bool:
        if not route.polyline_xy:
            return False
        for bx, by, brad in self._blocked_zones:
            _, _, dist, _ = _project_point_on_polyline((bx, by), route.polyline_xy)
            if dist <= brad:
                return True
        return False

    def mark_blocked(self, xy: tuple[float, float], radius_m: float = 2.5) -> bool:
        """Record a blocked corridor point and switch to an unblocked Amap alternative if available."""
        self._blocked_zones.append((float(xy[0]), float(xy[1]), max(0.5, float(radius_m))))
        old_steps = self.active_route.steps
        for idx, route in enumerate(self._routes):
            if idx == self._active_route_pos:
                continue
            if not self._route_hits_blocked(route):
                # Enter the alternative at the first step that diverges from the blocked route
                # so the robot returns to the split junction instead of cutting across curbs/walls.
                div_idx = 0
                while (
                    div_idx < len(old_steps)
                    and div_idx < len(route.steps)
                    and div_idx < self._step_idx
                    and old_steps[div_idx].polyline_xy == route.steps[div_idx].polyline_xy
                ):
                    div_idx += 1
                self._active_route_pos = idx
                self._step_idx = min(div_idx, max(0, len(route.steps) - 1))
                return True
        return False

    def update(self, robot_xy: tuple[float, float]) -> GuidanceTarget:
        """Advance step state and emit rolling ENU subgoal + active facility metadata."""
        route = self.active_route
        steps = route.steps
        if not steps:
            dest_xy = route.polyline_xy[-1] if route.polyline_xy else robot_xy
            dist = math.hypot(dest_xy[0] - robot_xy[0], dest_xy[1] - robot_xy[1])
            return GuidanceTarget(
                subgoal_xy=dest_xy,
                active_step_idx=0,
                instruction="",
                road_name="",
                facility=WalkFacility.ROAD,
                action="",
                assistant_action="",
                cross_track_error_m=dist,
                step_remaining_m=dist,
                route_remaining_m=dist,
                off_route=dist > self.reroute_threshold_m,
                reached_destination=dist <= self.goal_radius_m,
                active_route_index=route.route_index,
            )

        # Advance monotonically when robot reaches current step endpoint.
        while self._step_idx < len(steps) - 1:
            cur_poly = steps[self._step_idx].polyline_xy
            if not cur_poly:
                self._step_idx += 1
                continue
            end_pt = cur_poly[-1]
            if math.hypot(robot_xy[0] - end_pt[0], robot_xy[1] - end_pt[1]) <= self.step_advance_radius_m:
                self._step_idx += 1
            else:
                break

        step = steps[self._step_idx]
        step_poly = step.polyline_xy or route.polyline_xy or (robot_xy,)
        seg_i, seg_t, cte_m, _ = _project_point_on_polyline(robot_xy, step_poly)
        subgoal_xy, step_rem = _advance_along_polyline(step_poly, seg_i, seg_t, self.lookahead_m)

        # If remaining length in current step is shorter than lookahead, blend into next step only on gentle turns.
        if step_rem < self.lookahead_m and self._step_idx + 1 < len(steps):
            next_poly = steps[self._step_idx + 1].polyline_xy
            if next_poly and len(step_poly) >= 2 and len(next_poly) >= 2:
                v0x = step_poly[-1][0] - step_poly[-2][0]
                v0y = step_poly[-1][1] - step_poly[-2][1]
                v1x = next_poly[1][0] - next_poly[0][0]
                v1y = next_poly[1][1] - next_poly[0][1]
                n0, n1 = math.hypot(v0x, v0y), math.hypot(v1x, v1y)
                cos_turn = (v0x * v1x + v0y * v1y) / (n0 * n1) if n0 > 1e-6 and n1 > 1e-6 else -1.0
                rem_look = self.lookahead_m - step_rem
                # Only look past gentle transitions, never across sharp corners, crosswalks, or gates.
                if cos_turn > 0.82 and steps[self._step_idx + 1].facility not in (
                    WalkFacility.CROSSWALK,
                    WalkFacility.BUILDING_GATE,
                ):
                    subgoal_xy, _ = _advance_along_polyline(next_poly, 0, 0.0, rem_look)

        full_poly = route.polyline_xy or step_poly
        _, _, f_cte, _ = _project_point_on_polyline(robot_xy, full_poly)
        # Sum remaining distance monotonically from the active step forward so backtracks
        # toward a split junction never project onto parallel corridors across curbs/walls.
        tail_rem = 0.0
        for later in steps[self._step_idx + 1 :]:
            for a, b in pairwise(later.polyline_xy):
                tail_rem += math.hypot(b[0] - a[0], b[1] - a[1])
        route_rem = cte_m + step_rem + tail_rem
        dest_xy = full_poly[-1]
        dest_dist = math.hypot(dest_xy[0] - robot_xy[0], dest_xy[1] - robot_xy[1])

        return GuidanceTarget(
            subgoal_xy=subgoal_xy,
            active_step_idx=self._step_idx,
            instruction=step.instruction,
            road_name=step.road_name,
            facility=step.facility,
            action=step.action,
            assistant_action=step.assistant_action,
            cross_track_error_m=min(cte_m, f_cte),
            step_remaining_m=step_rem,
            route_remaining_m=route_rem,
            off_route=min(cte_m, f_cte) > self.reroute_threshold_m,
            reached_destination=(self._step_idx == len(steps) - 1 and dest_dist <= self.goal_radius_m),
            active_route_index=route.route_index,
        )

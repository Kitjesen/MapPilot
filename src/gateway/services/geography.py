"""Read GNSS snapshot and manage Amap Web/JS configuration, search, routing, and security proxy."""

import json
import math
import os
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Any

_EARTH_A = 6_378_245.0
_EARTH_EE = 0.00669342162296594323

_AMAP_INFO_LABELS: dict[str, str] = {
    "INVALID_USER_KEY": "Key 无效",
    "USERKEY_PLAT_NOMATCH": "Key 类型不对，请填 Web服务 Key",
    "INVALID_USER_SCODE": "安全密钥不匹配",
    "INVALID_USER_DOMAIN": "域名白名单限制",
    "INVALID_USER_IP": "IP 白名单限制",
    "DAILY_QUERY_OVER_LIMIT": "今日额度已用完",
    "USER_DAILY_QUERY_OVER_LIMIT": "今日额度已用完",
    "INSUFFICIENT_PRIVILEGES": "权限不足",
    "ACCESS_TOO_FREQUENT": "请求过于频繁",
}

_AMAP_FALLBACK_CODES = {
    "DAILY_QUERY_OVER_LIMIT",
    "USER_DAILY_QUERY_OVER_LIMIT",
    "INSUFFICIENT_PRIVILEGES",
    "CUQPS_HAS_EXCEEDED_THE_LIMIT",
    "ACCESS_TOO_FREQUENT",
}


def amap_config_path() -> Path:
    """Resolve the persistent local Amap config file matching ``lingtu_gateway``."""
    override = os.environ.get("LINGTU_AMAP_CONFIG", "").strip()
    if override:
        return Path(override).expanduser()
    if sys.platform == "win32":
        base = os.environ.get("LOCALAPPDATA", "").strip()
        root = Path(base) if base else Path.home()
        return root / "LingTu" / "amap.json"
    return Path("/etc/lingtu/amap.json")


def _read_amap_file() -> tuple[str, dict[str, str]]:
    path = amap_config_path()
    try:
        raw = path.read_text(encoding="utf-8-sig")
    except FileNotFoundError:
        return ("missing", {})
    except OSError:
        return ("invalid", {})
    try:
        data = json.loads(raw)
    except ValueError:
        return ("invalid", {})
    if not isinstance(data, dict):
        return ("invalid", {})
    out: dict[str, str] = {}
    for field in ("key", "security_code", "web_key", "proxy_url", "proxy_token", "service_host"):
        val = data.get(field)
        if isinstance(val, str):
            out[field] = val.strip()
    return ("ok", out)


def read_amap_secrets() -> dict[str, str]:
    """Return effective Amap credentials (env overrides local ``amap.json``)."""
    file_status, file_data = _read_amap_file()
    key = os.environ.get("LINGTU_AMAP_KEY", "").strip() or file_data.get("key", "")
    code = os.environ.get("LINGTU_AMAP_SECURITY_CODE", "").strip() or file_data.get("security_code", "")
    web_key = (
        os.environ.get("AMAP_WEB_KEY", "").strip()
        or os.environ.get("AMAP_API_KEY", "").strip()
        or file_data.get("web_key", "")
    )
    proxy_url = (
        os.environ.get("AMAP_BASE_URL", "").strip()
        or os.environ.get("LINGTU_GEO_PROXY_URL", "").strip()
        or file_data.get("proxy_url", "")
    ).rstrip("/")
    proxy_token = os.environ.get("LINGTU_GEO_PROXY_TOKEN", "").strip() or file_data.get("proxy_token", "")
    service_host = (
        os.environ.get("LINGTU_AMAP_SERVICE_HOST", "").strip() or file_data.get("service_host", "")
    ).rstrip("/")
    return {
        "file_status": file_status,
        "key": key,
        "security_code": code,
        "web_key": web_key,
        "proxy_url": proxy_url,
        "proxy_token": proxy_token,
        "service_host": service_host,
    }


def _effective_service_host(secrets: dict[str, str]) -> str:
    if secrets.get("service_host"):
        return secrets["service_host"]
    proxy_url = secrets.get("proxy_url", "")
    if not secrets.get("security_code") and proxy_url and proxy_url != "https://restapi.amap.com":
        return f"{proxy_url.rstrip('/')}/_AMapService"
    return "/_AMapService"


def load_amap_config() -> dict[str, Any]:
    """Return browser-safe Amap status without exposing ``security_code`` or ``web_key``."""
    secrets = read_amap_secrets()
    key = secrets["key"]
    code = secrets["security_code"]
    web_key = secrets["web_key"]
    proxy_url = secrets["proxy_url"]
    proxy_token = secrets["proxy_token"]
    service_host = _effective_service_host(secrets)
    external_js_proxy = service_host.startswith(("http://", "https://"))
    has_rest_auth = bool(web_key or (proxy_token and proxy_url and proxy_url != "https://restapi.amap.com"))
    if key and (code or external_js_proxy):
        state = "configured"
    elif key or code or has_rest_auth:
        state = "incomplete"
    elif secrets["file_status"] == "invalid":
        state = "invalid"
    else:
        state = "missing"
    return {
        "state": state,
        "key": key if state == "configured" else None,
        "has_key": bool(key),
        "has_security_code": bool(code or external_js_proxy),
        "has_web_key": has_rest_auth,
        "service_host": service_host,
    }


def save_amap_config(
    *,
    key: str | None = None,
    security_code: str | None = None,
    web_key: str | None = None,
) -> dict[str, Any]:
    """Persist Amap credentials to the local ``amap.json`` file (partial updates preserve unset fields)."""
    _, existing = _read_amap_file()
    merged = {
        "key": existing.get("key", ""),
        "security_code": existing.get("security_code", ""),
        "web_key": existing.get("web_key", ""),
    }
    for extra in ("proxy_url", "proxy_token", "service_host"):
        if existing.get(extra):
            merged[extra] = existing[extra]
    for name, val in (("key", key), ("security_code", security_code), ("web_key", web_key)):
        if val is None:
            continue
        cleaned = str(val).strip()
        if any(ch in cleaned for ch in ("\r", "\n", "\0")):
            raise ValueError(f"invalid characters in {name}")
        if cleaned:
            merged[name] = cleaned

    path = amap_config_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(merged, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)
    return load_amap_config()


def _amap_base_and_key(explicit_web_key: str | None = None) -> tuple[str, str, str, bool]:
    secrets = read_amap_secrets()
    base_url = secrets["proxy_url"] or "https://restapi.amap.com"
    explicit = (explicit_web_key or "").strip()
    using_cloud_proxy = bool(
        not explicit and secrets["proxy_token"] and base_url != "https://restapi.amap.com"
    )
    api_key = "" if using_cloud_proxy else (explicit or secrets["web_key"])
    proxy_token = secrets["proxy_token"] if using_cloud_proxy else ""
    parsed = urllib.parse.urlparse(base_url)
    is_local = (parsed.hostname or "").lower() in {"127.0.0.1", "localhost", "::1"}
    return base_url, api_key, proxy_token, is_local


def _open_url(
    url: str,
    *,
    is_local: bool,
    timeout_s: float,
    bearer_token: str = "",
) -> tuple[int, bytes, str]:
    opener = (
        urllib.request.build_opener(urllib.request.ProxyHandler({}))
        if is_local
        else urllib.request.build_opener()
    )
    headers = {
        "Accept": "application/json, */*",
        "User-Agent": "LingTuNav/1.0 (+https://github.com/lingtu)",
    }
    if bearer_token:
        headers["Authorization"] = f"Bearer {bearer_token}"
    req = urllib.request.Request(url, headers=headers)
    try:
        with opener.open(req, timeout=max(0.5, float(timeout_s))) as resp:
            content_type = resp.headers.get("Content-Type") or "application/octet-stream"
            return (int(getattr(resp, "status", 200)), resp.read(), content_type)
    except urllib.error.HTTPError as exc:
        content_type = exc.headers.get("Content-Type") if exc.headers else "application/json"
        return (int(exc.code), exc.read(), content_type or "application/json")


def _friendly_amap_error(info: str) -> str:
    code = (info or "").strip().upper()
    return _AMAP_INFO_LABELS.get(code, info or "高德接口返回异常")


def _amap_str(value: Any) -> str:
    """Amap v3 uses `[]` for empty optional string fields like `address` or `road`."""
    return value if isinstance(value, str) else ""


def verify_amap_web_key(web_key: str | None = None, *, timeout_s: float = 5.0) -> dict[str, Any]:
    """Verify the Web Service Key (or cloud Geo Gateway token) with a lightweight Amap v3 place search."""
    base_url, api_key, proxy_token, is_local = _amap_base_and_key(web_key)
    if not api_key and not proxy_token and not is_local:
        return {"ok": False, "error": "未配置算路 Key"}
    params: dict[str, str] = {
        "keywords": "咖啡",
        "city": "上海",
        "offset": "1",
        "output": "json",
    }
    if api_key:
        params["key"] = api_key
    url = f"{base_url}/v3/place/text?{urllib.parse.urlencode(params)}"
    try:
        status, body, _ = _open_url(url, is_local=is_local, timeout_s=timeout_s, bearer_token=proxy_token)
        data = json.loads(body.decode("utf-8"))
    except Exception as exc:
        return {"ok": False, "error": f"网络请求失败：{exc}"}
    if status >= 400 or str(data.get("status", "")) != "1":
        raw_info = str(data.get("info") or f"HTTP {status}")
        return {"ok": False, "error": _friendly_amap_error(raw_info), "code": raw_info}
    pois = data.get("pois") or []
    return {"ok": True, "sample_count": len(pois)}


def _search_osm_pois(
    *,
    keywords: str,
    city: str = "",
    bounds_gcj02: tuple[float, float, float, float] | None = None,
    limit: int = 8,
    timeout_s: float = 6.0,
) -> dict[str, Any]:
    """Zero-key OpenStreetMap Nominatim fallback returning GCJ-02 coordinates for Chinese tiles."""
    base = (os.environ.get("OSM_NOMINATIM_URL") or "https://nominatim.openstreetmap.org").strip().rstrip("/")
    parsed = urllib.parse.urlparse(base)
    is_local = (parsed.hostname or "").lower() in {"127.0.0.1", "localhost", "::1"}

    def _query(q_text: str, use_box: bool) -> list[dict[str, Any]]:
        params: dict[str, str] = {
            "q": q_text,
            "format": "jsonv2",
            "limit": str(max(1, min(15, int(limit)))),
            "accept-language": "zh-CN",
            "countrycodes": "cn",
            "addressdetails": "1",
        }
        if use_box and bounds_gcj02 is not None:
            min_lng, min_lat, max_lng, max_lat = bounds_gcj02
            w_min_lng, w_min_lat = gcj02_to_wgs84(min_lng, min_lat)
            w_max_lng, w_max_lat = gcj02_to_wgs84(max_lng, max_lat)
            params["viewbox"] = f"{w_min_lng:.6f},{w_max_lat:.6f},{w_max_lng:.6f},{w_min_lat:.6f}"
            params["bounded"] = "1"
        url = f"{base}/search?{urllib.parse.urlencode(params)}"
        status, body, _ = _open_url(url, is_local=is_local, timeout_s=timeout_s)
        if status >= 400:
            return []
        raw = json.loads(body.decode("utf-8"))
        return raw if isinstance(raw, list) else []

    try:
        items = _query(keywords, use_box=bounds_gcj02 is not None)
        if not items and city.strip():
            items = _query(f"{keywords} {city.strip()}", use_box=False)
        if not items:
            items = _query(keywords, use_box=False)
    except Exception as exc:
        return {"ok": False, "error": f"搜索失败：{exc}", "pois": []}

    pois_out: list[dict[str, Any]] = []
    for item in items:
        try:
            w_lng = float(item["lon"])
            w_lat = float(item["lat"])
        except (KeyError, TypeError, ValueError):
            continue
        g_lng, g_lat = wgs84_to_gcj02(w_lng, w_lat)
        addr_obj = item.get("address") if isinstance(item.get("address"), dict) else {}
        road = str(addr_obj.get("road") or addr_obj.get("suburb") or "")
        district = str(addr_obj.get("city_district") or addr_obj.get("county") or "")
        city_name = str(addr_obj.get("city") or addr_obj.get("state") or city)
        display = str(item.get("display_name") or "")
        short_addr = " ".join(part for part in (district, road) if part) or display
        pois_out.append(
            {
                "poi_id": str(item.get("osm_id") or item.get("place_id") or ""),
                "name": str(item.get("name") or display.split(",")[0]).strip(),
                "address": short_addr,
                "cityname": city_name,
                "adname": district,
                "longitude": g_lng,
                "latitude": g_lat,
                "datum": "GCJ02",
            }
        )
    return {"ok": True, "source": "osm", "pois": pois_out}


def search_geographic_pois(
    *,
    keywords: str,
    city: str = "",
    location_gcj02: tuple[float, float] | None = None,
    bounds_gcj02: tuple[float, float, float, float] | None = None,
    limit: int = 8,
    timeout_s: float = 5.0,
) -> dict[str, Any]:
    """Search Amap v3 POIs with automatic zero-key OSM Nominatim fallback when quota is exhausted."""
    q = keywords.strip()
    if not q:
        return {"ok": False, "error": "请输入搜索关键词", "pois": []}
    base_url, api_key, proxy_token, is_local = _amap_base_and_key()
    if not api_key and not proxy_token and not is_local:
        return _search_osm_pois(keywords=q, city=city, bounds_gcj02=bounds_gcj02, limit=limit, timeout_s=timeout_s)

    params: dict[str, str] = {
        "keywords": q,
        "offset": str(max(1, min(20, int(limit)))),
        "extensions": "base",
        "output": "json",
    }
    if city.strip():
        params["city"] = city.strip()
    if api_key:
        params["key"] = api_key

    url = f"{base_url}/v3/place/text?{urllib.parse.urlencode(params)}"
    try:
        status, body, _ = _open_url(url, is_local=is_local, timeout_s=timeout_s, bearer_token=proxy_token)
        data = json.loads(body.decode("utf-8"))
    except Exception as exc:
        if not is_local:
            return _search_osm_pois(keywords=q, city=city, bounds_gcj02=bounds_gcj02, limit=limit, timeout_s=timeout_s)
        return {"ok": False, "error": f"搜索失败：{exc}", "pois": []}
    if status >= 400 or str(data.get("status", "")) != "1":
        raw_info = str(data.get("info") or f"HTTP {status}").strip().upper()
        if not is_local and raw_info in _AMAP_FALLBACK_CODES:
            return _search_osm_pois(keywords=q, city=city, bounds_gcj02=bounds_gcj02, limit=limit, timeout_s=timeout_s)
        return {"ok": False, "error": _friendly_amap_error(raw_info), "pois": []}

    pois_out: list[dict[str, Any]] = []
    for item in data.get("pois") or ():
        loc_str = str(item.get("location") or "")
        if "," not in loc_str:
            continue
        ls, bs = loc_str.split(",", 1)
        try:
            lng, lat = float(ls), float(bs)
        except ValueError:
            continue
        pois_out.append(
            {
                "poi_id": _amap_str(item.get("id")),
                "name": _amap_str(item.get("name")),
                "address": _amap_str(item.get("address")),
                "cityname": _amap_str(item.get("cityname")),
                "adname": _amap_str(item.get("adname")),
                "longitude": lng,
                "latitude": lat,
                "datum": "GCJ02",
            }
        )
    return {"ok": True, "source": "amap", "pois": pois_out}


def proxy_amap_service(path_tail: str, query_string: str, *, timeout_s: float = 8.0) -> tuple[int, bytes, str]:
    """Forward Amap JS API 2.0 ``/_AMapService/*`` requests while injecting ``jscode`` server-side."""
    clean = path_tail.lstrip("/")
    if not clean or ".." in clean.split("/") or "\\" in clean or "\0" in clean:
        return (400, b'{"status":"0","info":"INVALID_PATH"}', "application/json")

    secrets = read_amap_secrets()
    security_code = secrets["security_code"]
    proxy_url = secrets["proxy_url"]
    if security_code:
        if clean.startswith("v4/map/styles"):
            host = "https://webapi.amap.com"
        elif clean.startswith("v3/vectormap"):
            host = "https://fmap01.amap.com"
        else:
            host = "https://restapi.amap.com"
        q_items = urllib.parse.parse_qsl(query_string, keep_blank_values=True)
        q_items = [(k, v) for k, v in q_items if k != "jscode"]
        q_items.append(("jscode", security_code))
        upstream = f"{host}/{clean}?{urllib.parse.urlencode(q_items)}"
    elif proxy_url and proxy_url != "https://restapi.amap.com":
        upstream = f"{proxy_url.rstrip('/')}/_AMapService/{clean}" + (f"?{query_string}" if query_string else "")
    else:
        return (503, b'{"status":"0","info":"AMAP_SECURITY_CODE_UNCONFIGURED"}', "application/json")
    try:
        return _open_url(upstream, is_local=False, timeout_s=timeout_s)
    except Exception as exc:
        payload = json.dumps({"status": "0", "info": f"PROXY_ERROR:{exc}"}).encode("utf-8")
        return (502, payload, "application/json")


def _out_of_china(lng: float, lat: float) -> bool:
    return not (72.004 <= lng <= 137.8347 and 0.8293 <= lat <= 55.8271)


def wgs84_to_gcj02(lng: float, lat: float) -> tuple[float, float]:
    """Convert WGS-84 (lng, lat) to GCJ-02 for Amap REST APIs."""
    if _out_of_china(lng, lat):
        return (float(lng), float(lat))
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
    magic = 1.0 - _EARTH_EE * math.sin(rad_lat) ** 2
    sqrt_magic = math.sqrt(magic)
    dlat = (dlat * 180.0) / ((_EARTH_A * (1.0 - _EARTH_EE)) / (magic * sqrt_magic) * math.pi)
    dlng = (dlng * 180.0) / (_EARTH_A / sqrt_magic * math.cos(rad_lat) * math.pi)
    return (float(lng + dlng), float(lat + dlat))


def gcj02_to_wgs84(lng: float, lat: float) -> tuple[float, float]:
    """Invert GCJ-02 (lng, lat) to WGS-84 (< 0.05 m residual)."""
    if _out_of_china(lng, lat):
        return (float(lng), float(lat))
    w_lng, w_lat = float(lng), float(lat)
    for _ in range(4):
        g_lng, g_lat = wgs84_to_gcj02(w_lng, w_lat)
        w_lng += lng - g_lng
        w_lat += lat - g_lat
    return (w_lng, w_lat)


def _format_osrm_step_zh(step: dict[str, Any]) -> str:
    maneuver = step.get("maneuver") if isinstance(step.get("maneuver"), dict) else {}
    m_type = str(maneuver.get("type") or "")
    mod = str(maneuver.get("modifier") or "")
    road = str(step.get("name") or "").strip()
    mod_zh = {
        "left": "左转",
        "slight left": "向左前方",
        "sharp left": "向左后方",
        "right": "右转",
        "slight right": "向右前方",
        "sharp right": "向右后方",
        "uturn": "掉头",
        "straight": "直行",
    }.get(mod, "")
    if m_type == "arrive":
        return "到达目的地"
    if m_type == "depart":
        return f"沿{road}出发" if road else "沿当前道路出发"
    if road and mod_zh:
        return f"{mod_zh}进入{road}"
    if road:
        return f"沿{road}步行"
    return mod_zh or "沿道路前行"


def _plan_osm_walking_route(
    *,
    o_lng_gcj: float,
    o_lat_gcj: float,
    d_lng_gcj: float,
    d_lat_gcj: float,
    timeout_s: float = 8.0,
) -> dict[str, Any]:
    """Zero-key OSRM pedestrian fallback (local ``OSM_ROUTER_URL`` or public OSM foot router)."""
    wo_lng, wo_lat = gcj02_to_wgs84(o_lng_gcj, o_lat_gcj)
    wd_lng, wd_lat = gcj02_to_wgs84(d_lng_gcj, d_lat_gcj)
    router = (os.environ.get("OSM_ROUTER_URL") or "https://routing.openstreetmap.de/routed-foot").strip().rstrip("/")
    parsed = urllib.parse.urlparse(router)
    is_local = (parsed.hostname or "").lower() in {"127.0.0.1", "localhost", "::1"}
    url = (
        f"{router}/route/v1/foot/{wo_lng:.6f},{wo_lat:.6f};{wd_lng:.6f},{wd_lat:.6f}"
        "?overview=full&geometries=geojson&steps=true"
    )
    try:
        status, body, _ = _open_url(url, is_local=is_local, timeout_s=timeout_s)
        data = json.loads(body.decode("utf-8"))
    except Exception as exc:
        return {"ok": False, "error": f"路线请求失败：{exc}"}
    if status >= 400 or str(data.get("code") or "") != "Ok":
        return {"ok": False, "error": "未找到可行步行路线"}

    routes = data.get("routes") or []
    if not routes:
        return {"ok": False, "error": "未找到可行步行路线"}
    r0 = routes[0]
    coords = ((r0.get("geometry") or {}).get("coordinates")) or []
    polyline_gcj02: list[list[float]] = []
    for pt in coords:
        if not isinstance(pt, (list, tuple)) or len(pt) < 2:
            continue
        glng, glat = wgs84_to_gcj02(float(pt[0]), float(pt[1]))
        cand = [glng, glat]
        if not polyline_gcj02 or polyline_gcj02[-1] != cand:
            polyline_gcj02.append(cand)

    steps_out: list[dict[str, Any]] = []
    for leg in r0.get("legs") or ():
        for st in leg.get("steps") or ():
            dist_m = float(st.get("distance") or 0.0)
            dur_s = float(st.get("duration") or 0.0)
            if dist_m <= 0.5 and (st.get("maneuver") or {}).get("type") != "arrive":
                continue
            steps_out.append(
                {
                    "instruction": _format_osrm_step_zh(st),
                    "road_name": str(st.get("name") or ""),
                    "distance_m": dist_m,
                    "duration_s": dur_s,
                    "walk_type": "0",
                }
            )
    return {
        "ok": True,
        "source": "osm",
        "distance_m": float(r0.get("distance") or 0.0),
        "duration_s": float(r0.get("duration") or 0.0),
        "origin_gcj02": [o_lng_gcj, o_lat_gcj],
        "destination_gcj02": [d_lng_gcj, d_lat_gcj],
        "polyline_gcj02": polyline_gcj02,
        "steps": steps_out,
    }


def plan_geographic_route(
    *,
    origin_lng: float | None,
    origin_lat: float | None,
    dest_lng: float,
    dest_lat: float,
    origin_datum: str = "GCJ02",
    dest_datum: str = "GCJ02",
    timeout_s: float = 5.0,
) -> dict[str, Any]:
    """Query Amap v5 walking directions (or local ``AMAP_BASE_URL`` mirror) for Web/Gateway."""
    if origin_lng is None or origin_lat is None:
        loc_snap = geographic_location()
        loc = loc_snap.get("location") if loc_snap.get("state") == "ready" else None
        if not isinstance(loc, dict):
            return {"ok": False, "error": "origin_unavailable"}
        origin_lng = float(loc["longitude"])
        origin_lat = float(loc["latitude"])
        origin_datum = "WGS84"

    for v in (origin_lng, origin_lat, dest_lng, dest_lat):
        if not isinstance(v, (int, float)) or isinstance(v, bool) or not math.isfinite(v):
            return {"ok": False, "error": "invalid_coordinates"}

    o_lng, o_lat = (
        wgs84_to_gcj02(float(origin_lng), float(origin_lat))
        if str(origin_datum).upper() == "WGS84"
        else (float(origin_lng), float(origin_lat))
    )
    d_lng, d_lat = (
        wgs84_to_gcj02(float(dest_lng), float(dest_lat))
        if str(dest_datum).upper() == "WGS84"
        else (float(dest_lng), float(dest_lat))
    )

    base_url, api_key, proxy_token, is_local = _amap_base_and_key()
    if not api_key and not proxy_token and not is_local:
        return _plan_osm_walking_route(
            o_lng_gcj=o_lng,
            o_lat_gcj=o_lat,
            d_lng_gcj=d_lng,
            d_lat_gcj=d_lat,
            timeout_s=timeout_s,
        )

    params = {
        "origin": f"{o_lng:.6f},{o_lat:.6f}",
        "destination": f"{d_lng:.6f},{d_lat:.6f}",
        "output": "json",
    }
    if api_key:
        params["key"] = api_key
    url = f"{base_url}/v3/direction/walking?{urllib.parse.urlencode(params)}"
    try:
        status, body, _ = _open_url(url, is_local=is_local, timeout_s=timeout_s, bearer_token=proxy_token)
        data = json.loads(body.decode("utf-8"))
    except Exception as exc:
        if not is_local:
            return _plan_osm_walking_route(
                o_lng_gcj=o_lng,
                o_lat_gcj=o_lat,
                d_lng_gcj=d_lng,
                d_lat_gcj=d_lat,
                timeout_s=timeout_s,
            )
        return {"ok": False, "error": f"route_request_failed:{exc}"}

    if status >= 400 or str(data.get("status", "")) != "1":
        raw_info = str(data.get("info") or f"HTTP {status}").strip().upper()
        if not is_local and raw_info in _AMAP_FALLBACK_CODES:
            return _plan_osm_walking_route(
                o_lng_gcj=o_lng,
                o_lat_gcj=o_lat,
                d_lng_gcj=d_lng,
                d_lat_gcj=d_lat,
                timeout_s=timeout_s,
            )
        return {"ok": False, "error": _friendly_amap_error(raw_info), "code": raw_info}

    paths = ((data.get("route") or {}).get("paths")) or []
    if not paths:
        return {"ok": False, "error": "no_route_found"}

    path0 = paths[0]
    polyline_gcj02: list[list[float]] = []
    steps_out: list[dict[str, Any]] = []
    for step in path0.get("steps") or ():
        raw_poly = str(step.get("polyline") or "")
        for tok in raw_poly.split(";"):
            tok = tok.strip()
            if "," not in tok:
                continue
            ls, bs = tok.split(",", 1)
            try:
                pt = [float(ls), float(bs)]
            except ValueError:
                continue
            if not polyline_gcj02 or polyline_gcj02[-1] != pt:
                polyline_gcj02.append(pt)
        cost = step.get("cost") if isinstance(step.get("cost"), dict) else {}
        steps_out.append(
            {
                "instruction": _amap_str(step.get("instruction")),
                "road_name": _amap_str(step.get("road_name")) or _amap_str(step.get("road")),
                "distance_m": float(step.get("distance") or step.get("step_distance") or 0.0),
                "duration_s": float(step.get("duration") or cost.get("duration") or 0.0),
                "walk_type": str(step.get("walk_type") or "0"),
            }
        )

    cost0 = path0.get("cost") if isinstance(path0.get("cost"), dict) else {}
    return {
        "ok": True,
        "source": "amap",
        "distance_m": float(path0.get("distance") or 0.0),
        "duration_s": float(cost0.get("duration") or path0.get("duration") or 0.0),
        "origin_gcj02": [o_lng, o_lat],
        "destination_gcj02": [d_lng, d_lat],
        "polyline_gcj02": polyline_gcj02,
        "steps": steps_out,
    }


def geographic_location() -> dict:
    path = Path(os.environ.get("LINGTU_GNSS_STATUS_FILE", "/dev/shm/lingtu/gnss_status.json"))
    result = {"state": "unavailable", "location": None, "datum": "WGS84", "age_s": None}
    try:
        snapshot = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return result
    except (OSError, ValueError):
        return {**result, "state": "invalid"}
    if not isinstance(snapshot, dict):
        return {**result, "state": "invalid"}
    location = snapshot.get("location")
    if location is None:
        return {**result, "state": "no_fix"}
    if not isinstance(location, dict):
        return {**result, "state": "invalid"}
    for field, limit in (("lat", 90), ("lon", 180), ("ts", None)):
        value = location.get(field)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            return {**result, "state": "invalid"}
        if limit is not None and abs(value) > limit:
            return {**result, "state": "invalid"}
    fix = location.get("fix_type")
    if type(fix) is not int or fix not in range(1, 9):
        return {**result, "state": "no_fix"}
    age = time.time() - location["ts"]
    if age < -1:
        return {**result, "state": "invalid"}
    result["age_s"] = max(0, age)
    if age > 3:
        return {**result, "state": "stale"}
    accuracy = location.get("accuracy_m")
    if isinstance(accuracy, bool) or not isinstance(accuracy, (int, float)) or not math.isfinite(accuracy) or accuracy < 0:
        accuracy = None
    return {**result, "state": "ready", "location": {
        "latitude": location["lat"], "longitude": location["lon"], "fix_type": fix,
        "timestamp": location["ts"], "accuracy_m": accuracy,
    }}

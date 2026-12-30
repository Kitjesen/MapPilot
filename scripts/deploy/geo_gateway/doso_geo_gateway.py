#!/usr/bin/env python3
"""DOSO Cloud Geo Gateway — central Amap REST + JS API 2.0 proxy for robot fleets.

Keeps company Amap Web Service Key and JS API 2.0 security code (`jscode`) strictly
on the cloud server while robots authenticate with revocable Bearer tokens.

Endpoints:
  GET /health                    — health and cache/auth counters (no secrets)
  GET /v3/<subpath>              — authenticated Amap v3 REST proxy with TTL cache
  GET /geo/v3/<subpath>          — alias for /v3/<subpath>
  GET /api/v1/map-config         — browser-safe JS API 2.0 config (public JS key + service_host)
  GET /_AMapService/<tail>       — official Amap JS API 2.0 security proxy (injects jscode)
"""

from __future__ import annotations

from collections import OrderedDict, deque
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import re
import signal
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

USER_AGENT = "DosoGeoGateway/1.0 (+https://dosorobotics.com)"

# Strict REST path allowlist -> cache TTL seconds (only HTTP 200 with Amap status=="1" cached).
REST_ALLOWLIST_TTL_S: dict[str, int] = {
    "direction/walking": 1800,
    "direction/bicycling": 1800,
    "direction/driving": 600,
    "place/text": 3600,
    "place/around": 1800,
    "geocode/regeo": 3600,
    "geocode/geo": 3600,
    "assistant/coordinate/convert": 86400,
    "config/district": 86400,
}

# Allowed prefixes for Amap JS API 2.0 `/_AMapService/*` security proxy.
JS_PROXY_PREFIXES = ("v3/", "v4/", "v5/")

DEFAULT_ALLOWED_ORIGIN_PATTERNS = (
    r"^https://([a-z0-9-]+\.)*dosorobotics\.com(:\d+)?$",
    r"^https://([a-z0-9-]+\.)*inovxio\.com(:\d+)?$",
    r"^https?://(localhost|127\.0\.0\.1)(:\d+)?$",
    r"^http://192\.168\.\d{1,3}\.\d{1,3}(:\d+)?$",
    r"^http://10\.\d{1,3}\.\d{1,3}\.\d{1,3}(:\d+)?$",
    r"^http://172\.(1[6-9]|2\d|3[01])\.\d{1,3}\.\d{1,3}(:\d+)?$",
)


def _env_int(name: str, default: int) -> int:
    raw = os.environ.get(name, "").strip()
    if not raw:
        return default
    try:
        return max(1, int(raw))
    except ValueError:
        return default


class TokenRegistry:
    """Hot-reloading Bearer token store with per-token sliding-window RPM rate limits."""

    def __init__(self, tokens_file: str, env_tokens: str, default_rpm: int = 120) -> None:
        self._file = Path(tokens_file) if tokens_file else None
        self._env_tokens = [t.strip() for t in env_tokens.split(",") if t.strip()]
        self._default_rpm = max(1, default_rpm)
        self._lock = threading.Lock()
        self._mtime_ns: int = -1
        self._tokens: dict[str, tuple[str, int]] = {}  # token -> (device_label, rpm)
        self._windows: dict[str, deque[float]] = {}
        self.reload(force=True)

    def reload(self, *, force: bool = False) -> None:
        if self._file is not None:
            try:
                st = self._file.stat()
                if not force and st.st_mtime_ns == self._mtime_ns:
                    return
                raw = json.loads(self._file.read_text(encoding="utf-8"))
                parsed: dict[str, tuple[str, int]] = {}
                if isinstance(raw, dict):
                    entries = raw.get("tokens", raw)
                    if isinstance(entries, dict):
                        for tok, meta in entries.items():
                            t = str(tok).strip()
                            if not t:
                                continue
                            if isinstance(meta, dict):
                                if meta.get("enabled", True) is False:
                                    continue
                                dev = str(meta.get("device") or "device")
                                rpm = max(1, int(meta.get("rpm", self._default_rpm)))
                                parsed[t] = (dev, rpm)
                            elif meta:
                                parsed[t] = (str(meta), self._default_rpm)
                    elif isinstance(entries, list):
                        for item in entries:
                            if isinstance(item, str) and item.strip():
                                parsed[item.strip()] = ("device", self._default_rpm)
                            elif isinstance(item, dict) and item.get("enabled", True) is not False:
                                t = str(item.get("token", "")).strip()
                                if t:
                                    dev = str(item.get("device") or "device")
                                    rpm = max(1, int(item.get("rpm", self._default_rpm)))
                                    parsed[t] = (dev, rpm)
                with self._lock:
                    self._tokens = parsed
                    self._mtime_ns = st.st_mtime_ns
                return
            except FileNotFoundError:
                pass
            except Exception as exc:
                print(f"[geo-gateway] WARN: failed loading tokens file {self._file}: {exc}", file=sys.stderr, flush=True)
                return

        if force:
            with self._lock:
                self._tokens = {t: (f"env-{i + 1}", self._default_rpm) for i, t in enumerate(self._env_tokens)}

    def count(self) -> int:
        self.reload()
        with self._lock:
            return len(self._tokens)

    def authenticate_and_limit(self, candidate: str) -> tuple[bool, bool, str]:
        """Return (authenticated, allowed_by_rate_limit, device_label)."""
        self.reload()
        cand = candidate.strip()
        if not cand:
            return (False, False, "")
        now = time.monotonic()
        with self._lock:
            matched_token = ""
            matched_meta: tuple[str, int] | None = None
            for tok, meta in self._tokens.items():
                if hmac.compare_digest(tok, cand):
                    matched_token = tok
                    matched_meta = meta
            if matched_meta is None:
                return (False, False, "")
            device, rpm = matched_meta
            win = self._windows.setdefault(matched_token, deque())
            cutoff = now - 60.0
            while win and win[0] < cutoff:
                win.popleft()
            if len(win) >= rpm:
                return (True, False, device)
            win.append(now)
            return (True, True, device)


class TtlLruCache:
    """Thread-safe bounded LRU cache with per-entry expiration."""

    def __init__(self, max_entries: int = 4096) -> None:
        self._max = max(64, max_entries)
        self._lock = threading.Lock()
        self._store: OrderedDict[str, tuple[float, int, bytes, str]] = OrderedDict()

    def get(self, key: str) -> tuple[int, bytes, str] | None:
        now = time.monotonic()
        with self._lock:
            entry = self._store.get(key)
            if entry is None:
                return None
            expires_at, status, body, content_type = entry
            if now >= expires_at:
                del self._store[key]
                return None
            self._store.move_to_end(key)
            return (status, body, content_type)

    def put(self, key: str, ttl_s: int, status: int, body: bytes, content_type: str) -> None:
        expires_at = time.monotonic() + ttl_s
        with self._lock:
            self._store[key] = (expires_at, status, body, content_type)
            self._store.move_to_end(key)
            while len(self._store) > self._max:
                self._store.popitem(last=False)

    def size(self) -> int:
        with self._lock:
            return len(self._store)


class GeoGatewayConfig:
    def __init__(self) -> None:
        self.host = os.environ.get("DOSO_GEO_HOST", "127.0.0.1").strip() or "127.0.0.1"
        self.port = _env_int("DOSO_GEO_PORT", 8160)
        self.public_base_url = (
            os.environ.get("DOSO_GEO_PUBLIC_BASE_URL", "https://geo.dosorobotics.com").strip().rstrip("/")
        )
        self.amap_rest_base = (
            os.environ.get("DOSO_GEO_UPSTREAM_REST", "https://restapi.amap.com").strip().rstrip("/")
        )
        self.amap_webapi_base = (
            os.environ.get("DOSO_GEO_UPSTREAM_WEBAPI", "https://webapi.amap.com").strip().rstrip("/")
        )
        self.amap_vector_base = (
            os.environ.get("DOSO_GEO_UPSTREAM_VECTOR", "https://fmap01.amap.com").strip().rstrip("/")
        )
        self.web_key = os.environ.get("AMAP_WEB_KEY", "").strip()
        self.js_key = os.environ.get("AMAP_JS_KEY", "").strip()
        self.js_security_code = os.environ.get("AMAP_JS_SECURITY_CODE", "").strip()
        self.upstream_timeout_s = float(os.environ.get("DOSO_GEO_TIMEOUT_S", "8.0"))
        self.tokens = TokenRegistry(
            tokens_file=os.environ.get("DOSO_GEO_TOKENS_FILE", "").strip(),
            env_tokens=os.environ.get("DOSO_GEO_TOKENS", "").strip(),
            default_rpm=_env_int("DOSO_GEO_DEFAULT_RPM", 120),
        )
        self.cache = TtlLruCache(max_entries=_env_int("DOSO_GEO_CACHE_MAX", 4096))
        extra_origins = [
            o.strip() for o in os.environ.get("DOSO_GEO_ALLOWED_ORIGINS", "").split(",") if o.strip()
        ]
        self.allow_any_origin = "*" in extra_origins
        self.exact_origins = {o.rstrip("/") for o in extra_origins if o != "*"}
        self.origin_regexes = [re.compile(p, re.IGNORECASE) for p in DEFAULT_ALLOWED_ORIGIN_PATTERNS]
        self.started_at = time.monotonic()
        self._stats_lock = threading.Lock()
        self.stats = {
            "rest_ok": 0,
            "rest_cache_hit": 0,
            "rest_cache_miss": 0,
            "js_proxy_ok": 0,
            "auth_rejected": 0,
            "rate_limited": 0,
            "upstream_errors": 0,
        }

    def bump(self, key: str) -> None:
        with self._stats_lock:
            self.stats[key] = self.stats.get(key, 0) + 1

    def snapshot_stats(self) -> dict[str, int]:
        with self._stats_lock:
            return dict(self.stats)

    def origin_allowed(self, origin: str) -> bool:
        clean = origin.strip().rstrip("/")
        if not clean:
            return True
        if self.allow_any_origin or clean in self.exact_origins:
            return True
        return any(rx.match(clean) for rx in self.origin_regexes)


def _fetch_upstream(url: str, timeout_s: float) -> tuple[int, bytes, str]:
    req = urllib.request.Request(
        url,
        headers={
            "Accept": "application/json, */*",
            "User-Agent": USER_AGENT,
        },
    )
    try:
        with urllib.request.urlopen(req, timeout=max(0.5, timeout_s)) as resp:
            ct = resp.headers.get("Content-Type") or "application/octet-stream"
            return (int(getattr(resp, "status", 200)), resp.read(), ct)
    except urllib.error.HTTPError as exc:
        ct = (exc.headers.get("Content-Type") if exc.headers else None) or "application/json"
        return (int(exc.code), exc.read(), ct)


def make_handler(cfg: GeoGatewayConfig) -> type[BaseHTTPRequestHandler]:
    class GeoHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt: str, *args: object) -> None:
            # Never log raw query strings or Authorization headers.
            return

        def _cors_headers(self) -> dict[str, str]:
            origin = self.headers.get("Origin", "").strip()
            if origin and cfg.origin_allowed(origin):
                return {
                    "Access-Control-Allow-Origin": origin,
                    "Vary": "Origin",
                    "Access-Control-Allow-Methods": "GET, OPTIONS",
                    "Access-Control-Allow-Headers": "Authorization, X-Geo-Token, Content-Type",
                }
            return {}

        def _send(
            self,
            status: int,
            body: bytes,
            content_type: str = "application/json; charset=utf-8",
            extra_headers: dict[str, str] | None = None,
        ) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("X-Content-Type-Options", "nosniff")
            for k, v in self._cors_headers().items():
                self.send_header(k, v)
            if extra_headers:
                for k, v in extra_headers.items():
                    self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def _send_json(self, status: int, payload: dict[str, object], extra_headers: dict[str, str] | None = None) -> None:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self._send(status, body, "application/json; charset=utf-8", extra_headers)

        def _extract_token(self) -> str:
            auth = self.headers.get("Authorization", "").strip()
            if auth.lower().startswith("bearer "):
                return auth[7:].strip()
            return self.headers.get("X-Geo-Token", "").strip()

        def do_OPTIONS(self) -> None:  # noqa: N802
            origin = self.headers.get("Origin", "").strip()
            if origin and not cfg.origin_allowed(origin):
                self._send_json(403, {"status": "0", "info": "ORIGIN_NOT_ALLOWED"})
                return
            self._send(204, b"", "text/plain", {"Access-Control-Max-Age": "600"})

        def do_GET(self) -> None:  # noqa: N802
            parsed = urllib.parse.urlsplit(self.path)
            path = parsed.path

            if path == "/health":
                self._send_json(
                    200,
                    {
                        "ok": True,
                        "service": "doso-geo-gateway",
                        "web_key_configured": bool(cfg.web_key),
                        "js_configured": bool(cfg.js_key and cfg.js_security_code),
                        "tokens_loaded": cfg.tokens.count(),
                        "cache_entries": cfg.cache.size(),
                        "uptime_s": round(time.monotonic() - cfg.started_at, 1),
                        "stats": cfg.snapshot_stats(),
                    },
                    {"Cache-Control": "no-store"},
                )
                return

            if path == "/api/v1/map-config":
                self._handle_map_config()
                return

            if path.startswith("/_AMapService/"):
                self._handle_js_proxy(path[len("/_AMapService/") :], parsed.query)
                return

            if path.startswith("/v3/"):
                self._handle_rest_proxy(path[len("/v3/") :], parsed.query)
                return

            if path.startswith("/geo/v3/"):
                self._handle_rest_proxy(path[len("/geo/v3/") :], parsed.query)
                return

            self._send_json(404, {"status": "0", "info": "NOT_FOUND"})

        def _handle_map_config(self) -> None:
            origin = self.headers.get("Origin", "").strip()
            if origin and not cfg.origin_allowed(origin):
                self._send_json(403, {"status": "0", "info": "ORIGIN_NOT_ALLOWED"})
                return
            configured = bool(cfg.js_key and cfg.js_security_code)
            self._send_json(
                200,
                {
                    "state": "configured" if configured else "missing",
                    "key": cfg.js_key if configured else None,
                    "service_host": f"{cfg.public_base_url}/_AMapService",
                },
                {"Cache-Control": "no-store"},
            )

        def _handle_rest_proxy(self, subpath: str, query_string: str) -> None:
            clean = subpath.strip("/")
            if clean not in REST_ALLOWLIST_TTL_S:
                self._send_json(403, {"status": "0", "info": "PATH_NOT_ALLOWED"})
                return

            authed, allowed, _device = cfg.tokens.authenticate_and_limit(self._extract_token())
            if not authed:
                cfg.bump("auth_rejected")
                self._send_json(401, {"status": "0", "info": "UNAUTHORIZED"})
                return
            if not allowed:
                cfg.bump("rate_limited")
                self._send_json(429, {"status": "0", "info": "RATE_LIMITED"}, {"Retry-After": "10"})
                return
            if not cfg.web_key:
                self._send_json(503, {"status": "0", "info": "AMAP_WEB_KEY_UNCONFIGURED"})
                return

            # Strip any client-supplied secret query params before caching & forwarding.
            q_items = [
                (k, v)
                for k, v in urllib.parse.parse_qsl(query_string, keep_blank_values=True)
                if k.lower() not in {"key", "jscode", "sig"}
            ]
            canonical_key = f"v3/{clean}?{urllib.parse.urlencode(sorted(q_items))}"
            cached = cfg.cache.get(canonical_key)
            if cached is not None:
                status, body, ct = cached
                cfg.bump("rest_cache_hit")
                cfg.bump("rest_ok")
                self._send(status, body, ct, {"X-Geo-Cache": "HIT", "Cache-Control": "no-store"})
                return

            cfg.bump("rest_cache_miss")
            upstream_items = list(q_items) + [("key", cfg.web_key)]
            upstream_url = f"{cfg.amap_rest_base}/v3/{clean}?{urllib.parse.urlencode(upstream_items)}"
            try:
                status, body, ct = _fetch_upstream(upstream_url, cfg.upstream_timeout_s)
            except Exception as exc:
                cfg.bump("upstream_errors")
                self._send_json(502, {"status": "0", "info": f"UPSTREAM_ERROR:{exc}"})
                return

            # Cache only confirmed successful Amap responses (`status == "1"`).
            if status == 200:
                try:
                    parsed_body = json.loads(body.decode("utf-8"))
                    if isinstance(parsed_body, dict) and str(parsed_body.get("status", "")) == "1":
                        cfg.cache.put(canonical_key, REST_ALLOWLIST_TTL_S[clean], status, body, ct)
                except Exception:
                    pass
                cfg.bump("rest_ok")

            self._send(status, body, ct, {"X-Geo-Cache": "MISS", "Cache-Control": "no-store"})

        def _handle_js_proxy(self, tail: str, query_string: str) -> None:
            origin = self.headers.get("Origin", "").strip()
            referer = self.headers.get("Referer", "").strip()
            check_origin = origin
            if not check_origin and referer:
                rp = urllib.parse.urlsplit(referer)
                if rp.scheme and rp.netloc:
                    check_origin = f"{rp.scheme}://{rp.netloc}"
            if check_origin and not cfg.origin_allowed(check_origin):
                self._send_json(403, {"status": "0", "info": "ORIGIN_NOT_ALLOWED"})
                return

            clean = tail.lstrip("/")
            if (
                not clean
                or "\\" in clean
                or "\0" in clean
                or ".." in clean.split("/")
                or not clean.startswith(JS_PROXY_PREFIXES)
            ):
                self._send_json(400, {"status": "0", "info": "INVALID_PATH"})
                return

            if not cfg.js_security_code:
                self._send_json(503, {"status": "0", "info": "AMAP_SECURITY_CODE_UNCONFIGURED"})
                return

            if clean.startswith("v4/map/styles"):
                host = cfg.amap_webapi_base
            elif clean.startswith("v3/vectormap"):
                host = cfg.amap_vector_base
            else:
                host = cfg.amap_rest_base

            q_items = [
                (k, v)
                for k, v in urllib.parse.parse_qsl(query_string, keep_blank_values=True)
                if k.lower() != "jscode"
            ]
            q_items.append(("jscode", cfg.js_security_code))
            upstream_url = f"{host}/{clean}?{urllib.parse.urlencode(q_items)}"
            try:
                status, body, ct = _fetch_upstream(upstream_url, cfg.upstream_timeout_s)
            except Exception as exc:
                cfg.bump("upstream_errors")
                self._send_json(502, {"status": "0", "info": f"PROXY_ERROR:{exc}"})
                return

            cfg.bump("js_proxy_ok")
            extra = {"Cache-Control": "public, max-age=300"} if clean.startswith(("v4/map/styles", "v3/vectormap")) else {"Cache-Control": "no-store"}
            self._send(status, body, ct, extra)

    return GeoHandler


def run_server(cfg: GeoGatewayConfig | None = None) -> None:
    config = cfg or GeoGatewayConfig()
    server = ThreadingHTTPServer((config.host, config.port), make_handler(config))
    server.daemon_threads = True

    def _shutdown(_signum: int, _frame: object) -> None:
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _shutdown)
    signal.signal(signal.SIGINT, _shutdown)
    print(
        f"[geo-gateway] listening on {config.host}:{config.port} "
        f"(web_key={'yes' if config.web_key else 'no'}, "
        f"js={'yes' if (config.js_key and config.js_security_code) else 'no'}, "
        f"tokens={config.tokens.count()})",
        flush=True,
    )
    server.serve_forever()


if __name__ == "__main__":
    run_server()

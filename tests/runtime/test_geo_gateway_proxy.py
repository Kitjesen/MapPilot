"""Unit tests for scripts/deploy/geo_gateway/doso_geo_gateway.py."""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import importlib.util
import json
from pathlib import Path
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
GATEWAY_PATH = REPO_ROOT / "scripts" / "deploy" / "geo_gateway" / "doso_geo_gateway.py"


def _load_module():
    spec = importlib.util.spec_from_file_location("doso_geo_gateway", GATEWAY_PATH)
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _start_mock_upstream():
    recorded: list[tuple[str, str]] = []

    class Upstream(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args: object) -> None:
            return

        def do_GET(self) -> None:  # noqa: N802
            parsed = urllib.parse.urlsplit(self.path)
            recorded.append((parsed.path, parsed.query))
            qs = urllib.parse.parse_qs(parsed.query)
            if parsed.path == "/v3/place/text" and qs.get("keywords") == ["fail"]:
                body = json.dumps({"status": "0", "info": "TEMPORARY_ERROR"}).encode()
            elif parsed.path.startswith("/v4/map/styles"):
                body = json.dumps({"upstream": "webapi", "jscode": qs.get("jscode", [""])[0]}).encode()
            elif parsed.path.startswith("/v3/vectormap"):
                body = json.dumps({"upstream": "vector", "jscode": qs.get("jscode", [""])[0]}).encode()
            else:
                body = json.dumps({
                    "status": "1",
                    "path": parsed.path,
                    "key": qs.get("key", [""])[0],
                    "jscode": qs.get("jscode", [""])[0],
                }).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    srv = ThreadingHTTPServer(("127.0.0.1", 0), Upstream)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    return srv, recorded


def _http_get(url: str, headers: dict[str, str] | None = None) -> tuple[int, dict[str, str], dict]:
    req = urllib.request.Request(url, headers=headers or {})
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        with opener.open(req, timeout=5.0) as resp:
            return resp.status, dict(resp.headers.items()), json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        return exc.code, dict(exc.headers.items()), json.loads(exc.read().decode("utf-8"))


def test_geo_gateway_auth_cache_ratelimit_and_js_proxy(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    mod = _load_module()
    upstream, recorded = _start_mock_upstream()
    base = f"http://127.0.0.1:{upstream.server_address[1]}"

    tokens_file = tmp_path / "tokens.json"
    tokens_file.write_text(
        json.dumps({"tokens": {"tok-ok": {"device": "thunder4", "enabled": True, "rpm": 3}}}),
        encoding="utf-8",
    )

    monkeypatch.setenv("DOSO_GEO_HOST", "127.0.0.1")
    monkeypatch.setenv("DOSO_GEO_PORT", "0")
    monkeypatch.setenv("DOSO_GEO_PUBLIC_BASE_URL", "https://geo.dosorobotics.com")
    monkeypatch.setenv("DOSO_GEO_UPSTREAM_REST", base)
    monkeypatch.setenv("DOSO_GEO_UPSTREAM_WEBAPI", base)
    monkeypatch.setenv("DOSO_GEO_UPSTREAM_VECTOR", base)
    monkeypatch.setenv("DOSO_GEO_TOKENS_FILE", str(tokens_file))
    monkeypatch.setenv("AMAP_WEB_KEY", "SECRET_WEB_KEY_123")
    monkeypatch.setenv("AMAP_JS_KEY", "PUBLIC_JS_KEY_456")
    monkeypatch.setenv("AMAP_JS_SECURITY_CODE", "SECRET_JSCODE_789")

    cfg = mod.GeoGatewayConfig()
    srv = ThreadingHTTPServer(("127.0.0.1", 0), mod.make_handler(cfg))
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    gw = f"http://127.0.0.1:{srv.server_address[1]}"

    try:
        # 1. Health never leaks secrets.
        code, _, health = _http_get(f"{gw}/health")
        assert code == 200 and health["ok"] is True
        raw_health = json.dumps(health)
        for secret in ("SECRET_WEB_KEY_123", "SECRET_JSCODE_789", "tok-ok"):
            assert secret not in raw_health

        # 2. Unauthorized and disallowed REST paths rejected.
        code, _, body = _http_get(f"{gw}/v3/place/text?keywords=coffee")
        assert code == 401 and body["info"] == "UNAUTHORIZED"

        code, _, body = _http_get(f"{gw}/v3/ip", {"Authorization": "Bearer tok-ok"})
        assert code == 403 and body["info"] == "PATH_NOT_ALLOWED"

        # 3. Authenticated REST strips client key, injects server web key, and caches HIT on 2nd call.
        code1, hdr1, data1 = _http_get(
            f"{gw}/v3/place/text?keywords=coffee&key=CLIENT_FAKE",
            {"Authorization": "Bearer tok-ok"},
        )
        assert code1 == 200
        assert hdr1.get("X-Geo-Cache") == "MISS"
        assert data1["key"] == "SECRET_WEB_KEY_123"
        assert len(recorded) == 1

        code2, hdr2, data2 = _http_get(
            f"{gw}/geo/v3/place/text?keywords=coffee",
            {"X-Geo-Token": "tok-ok"},
        )
        assert code2 == 200
        assert hdr2.get("X-Geo-Cache") == "HIT"
        assert data2["key"] == "SECRET_WEB_KEY_123"
        assert len(recorded) == 1  # served from cache

        # 4. Amap error (`status == "0"`) is NOT cached, and 4th request hits RPM=3 limit.
        code3, hdr3, data3 = _http_get(
            f"{gw}/v3/place/text?keywords=fail",
            {"Authorization": "Bearer tok-ok"},
        )
        assert code3 == 200 and hdr3.get("X-Geo-Cache") == "MISS" and data3["status"] == "0"

        code4, _, data4 = _http_get(
            f"{gw}/v3/place/text?keywords=coffee",
            {"Authorization": "Bearer tok-ok"},
        )
        assert code4 == 429 and data4["info"] == "RATE_LIMITED"

        # 5. Hot-reload token revocation without restart.
        time.sleep(0.02)
        tokens_file.write_text(
            json.dumps({"tokens": {"tok-ok": {"device": "thunder4", "enabled": False}}}),
            encoding="utf-8",
        )
        code5, _, data5 = _http_get(
            f"{gw}/v3/place/text?keywords=coffee",
            {"Authorization": "Bearer tok-ok"},
        )
        assert code5 == 401 and data5["info"] == "UNAUTHORIZED"

        # 6. Public map-config exposes JS key + service_host only, never jscode or web_key.
        code, hdrs, mcfg = _http_get(
            f"{gw}/api/v1/map-config",
            {"Origin": "http://192.168.0.46:5050"},
        )
        assert code == 200
        assert mcfg == {
            "state": "configured",
            "key": "PUBLIC_JS_KEY_456",
            "service_host": "https://geo.dosorobotics.com/_AMapService",
        }
        assert hdrs.get("Access-Control-Allow-Origin") == "http://192.168.0.46:5050"

        # 7. JS API 2.0 /_AMapService injects server jscode and blocks evil origins & traversal.
        code, _, js1 = _http_get(
            f"{gw}/_AMapService/v4/map/styles?jscode=WRONG&key=PUBLIC_JS_KEY_456",
            {"Origin": "https://api.dosorobotics.com"},
        )
        assert code == 200 and js1 == {"upstream": "webapi", "jscode": "SECRET_JSCODE_789"}

        code, _, js2 = _http_get(
            f"{gw}/_AMapService/v3/vectormap?key=PUBLIC_JS_KEY_456",
            {"Origin": "https://api.dosorobotics.com"},
        )
        assert code == 200 and js2 == {"upstream": "vector", "jscode": "SECRET_JSCODE_789"}

        code, _, bad_origin = _http_get(
            f"{gw}/_AMapService/v3/vectormap",
            {"Origin": "https://evil.example.com"},
        )
        assert code == 403 and bad_origin["info"] == "ORIGIN_NOT_ALLOWED"

        code, _, bad_path = _http_get(f"{gw}/_AMapService/v3/../etc/passwd")
        assert code == 400 and bad_path["info"] == "INVALID_PATH"
    finally:
        srv.shutdown()
        upstream.shutdown()


def test_python_geography_client_reads_cloud_proxy_amap_json(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    cfg_file = tmp_path / "amap.json"
    cfg_file.write_text(
        json.dumps({
            "proxy_url": "https://geo.dosorobotics.com",
            "proxy_token": "ltgeo_test_token",
            "key": "PUBLIC_JS_KEY",
            "service_host": "https://geo.dosorobotics.com/_AMapService",
        }),
        encoding="utf-8",
    )
    monkeypatch.setenv("LINGTU_AMAP_CONFIG", str(cfg_file))
    for k in ("AMAP_WEB_KEY", "AMAP_API_KEY", "LINGTU_AMAP_KEY", "LINGTU_AMAP_SECURITY_CODE", "AMAP_BASE_URL", "LINGTU_GEO_PROXY_TOKEN", "LINGTU_AMAP_SERVICE_HOST"):
        monkeypatch.delenv(k, raising=False)

    from gateway.services.geography import _amap_base_and_key, load_amap_config

    pub = load_amap_config()
    assert pub["state"] == "configured"
    assert pub["key"] == "PUBLIC_JS_KEY"
    assert pub["service_host"] == "https://geo.dosorobotics.com/_AMapService"
    assert pub["has_web_key"] is True
    assert pub["has_security_code"] is True

    base, api_key, proxy_token, is_local = _amap_base_and_key()
    assert base == "https://geo.dosorobotics.com"
    assert api_key == ""
    assert proxy_token == "ltgeo_test_token"
    assert is_local is False

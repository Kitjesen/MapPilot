"""Verify pre-compressed asset negotiation and cache headers in Gateway."""

from __future__ import annotations

import gzip
from pathlib import Path

from fastapi import FastAPI
from fastapi.testclient import TestClient

from gateway.routes import assets


# Valid RFC 7932 Brotli streams matching the test payloads below so tests pass
# whether or not httpx has optional brotli auto-decompression installed.
_JS_RAW = b"console.log(1);" * 80
_JS_BR = bytes.fromhex("1baf04f8c563ec5d8eb2cde12855886f25002f5e5b682fcc00")
_GLB_RAW = b"glTF" + b"\x00" * 2048
_GLB_BR = bytes.fromhex("1b0308f88f94aced91ea8c2d018ca8c2b54020770f")


def _build_dist(root: Path) -> Path:
    assets_dir = root / "assets"
    fonts_dir = assets_dir / "fonts"
    robots_dir = assets_dir / "robots"
    fonts_dir.mkdir(parents=True)
    robots_dir.mkdir(parents=True)

    (root / "index.html").write_text("<html><body>LingTu</body></html>", encoding="utf-8")

    (assets_dir / "app-Ab12Cd34.js").write_bytes(_JS_RAW)
    (assets_dir / "app-Ab12Cd34.js.br").write_bytes(_JS_BR)
    (assets_dir / "app-Ab12Cd34.js.gz").write_bytes(gzip.compress(_JS_RAW))

    css_raw = b"body{color:#111;}" * 80
    (assets_dir / "app-Ef56Gh78.css").write_bytes(css_raw)
    (assets_dir / "app-Ef56Gh78.css.gz").write_bytes(gzip.compress(css_raw))

    (robots_dir / "go2.glb").write_bytes(_GLB_RAW)
    (robots_dir / "go2.glb.br").write_bytes(_GLB_BR)

    (fonts_dir / "InterVariable-latin.woff2").write_bytes(b"wOF2" + b"\x00" * 1024)
    return root


def _client(dist: Path, monkeypatch) -> TestClient:
    monkeypatch.setenv("LINGTU_WEB_DIST", str(dist))
    app = FastAPI()
    assets.mount_dashboard_assets(app)
    return TestClient(app)


def test_prefers_brotli_sidecar_with_original_mime_and_immutable_cache(tmp_path, monkeypatch):
    dist = _build_dist(tmp_path / "dist")
    with _client(dist, monkeypatch) as client:
        # Read raw wire bytes via raw header negotiation; disable auto-decode check via stream/headers.
        resp = client.get(
            "/assets/app-Ab12Cd34.js",
            headers={"Accept-Encoding": "gzip, deflate, br"},
        )
        assert resp.status_code == 200
        assert resp.headers["content-encoding"] == "br"
        assert resp.headers["vary"] == "Accept-Encoding"
        assert resp.headers["content-type"].startswith("application/javascript")
        assert resp.headers["cache-control"] == "public, max-age=31536000, immutable"
        assert int(resp.headers["content-length"]) == len(_JS_BR)
        assert resp.content in (_JS_BR, _JS_RAW)


def test_falls_back_to_gzip_when_br_not_accepted_or_absent(tmp_path, monkeypatch):
    dist = _build_dist(tmp_path / "dist")
    with _client(dist, monkeypatch) as client:
        js_resp = client.get(
            "/assets/app-Ab12Cd34.js",
            headers={"Accept-Encoding": "gzip, deflate"},
        )
        assert js_resp.status_code == 200
        assert js_resp.headers["content-encoding"] == "gzip"
        assert js_resp.headers["vary"] == "Accept-Encoding"
        assert js_resp.headers["content-type"].startswith("application/javascript")
        assert js_resp.headers["cache-control"] == "public, max-age=31536000, immutable"
        assert js_resp.content == _JS_RAW

        # CSS only has .gz sidecar even when client accepts br.
        css_resp = client.get(
            "/assets/app-Ef56Gh78.css",
            headers={"Accept-Encoding": "br, gzip"},
        )
        assert css_resp.status_code == 200
        assert css_resp.headers["content-encoding"] == "gzip"
        assert css_resp.headers["vary"] == "Accept-Encoding"
        assert css_resp.headers["content-type"].startswith("text/css")
        assert css_resp.headers["cache-control"] == "public, max-age=31536000, immutable"


def test_identity_fallback_preserves_vary_and_respects_zero_quality(tmp_path, monkeypatch):
    dist = _build_dist(tmp_path / "dist")
    with _client(dist, monkeypatch) as client:
        resp = client.get(
            "/assets/app-Ab12Cd34.js",
            headers={"Accept-Encoding": "identity"},
        )
        assert resp.status_code == 200
        assert "content-encoding" not in resp.headers
        assert resp.headers["vary"] == "Accept-Encoding"
        assert resp.headers["cache-control"] == "public, max-age=31536000, immutable"
        assert resp.content == _JS_RAW

        zero_br = client.get(
            "/assets/app-Ab12Cd34.js",
            headers={"Accept-Encoding": "br;q=0, gzip;q=0.8"},
        )
        assert zero_br.status_code == 200
        assert zero_br.headers["content-encoding"] == "gzip"


def test_font_glb_immutable_and_html_no_cache(tmp_path, monkeypatch):
    dist = _build_dist(tmp_path / "dist")
    with _client(dist, monkeypatch) as client:
        html = client.get("/", headers={"Accept-Encoding": "br, gzip"})
        assert html.status_code == 200
        assert html.headers["cache-control"] == "no-cache, no-store, must-revalidate"
        assert "content-encoding" not in html.headers

        glb = client.get("/assets/robots/go2.glb", headers={"Accept-Encoding": "br, gzip"})
        assert glb.status_code == 200
        assert glb.headers["content-encoding"] == "br"
        assert glb.headers["content-type"] == "model/gltf-binary"
        assert glb.headers["cache-control"] == "public, max-age=31536000, immutable"

        font = client.get("/assets/fonts/InterVariable-latin.woff2", headers={"Accept-Encoding": "br, gzip"})
        assert font.status_code == 200
        assert font.headers["cache-control"] == "public, max-age=31536000, immutable"
        assert "content-encoding" not in font.headers


def test_head_and_path_traversal_rejection(tmp_path, monkeypatch):
    dist = _build_dist(tmp_path / "dist")
    secret = tmp_path / "secret.txt"
    secret.write_text("top-secret", encoding="utf-8")
    (tmp_path / "secret.txt.br").write_bytes(b"SECRET_BR")

    with _client(dist, monkeypatch) as client:
        head = client.head("/assets/app-Ab12Cd34.js", headers={"Accept-Encoding": "br"})
        assert head.status_code == 200
        assert head.headers["content-encoding"] == "br"
        assert head.content == b""

        escaped = client.get("/assets/..%2F..%2Fsecret.txt", headers={"Accept-Encoding": "br"})
        assert escaped.status_code == 404

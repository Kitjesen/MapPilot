"""Tests for unified DOSO cloud AI gateway LLM client in LingTu."""

from __future__ import annotations

import asyncio
import email.utils
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

import pytest

from decision.llm.client import (
    LLMConfig,
    available_llm_backends,
    create_llm_client,
    resolve_llm_backend,
)
from decision.llm.doso_gateway import (
    DosoGatewayClient,
    GatewayTokenCache,
    normalize_gateway_openai_base_url,
)


def test_doso_gateway_registry_and_url_normalization() -> None:
    for alias in ("doso_gateway", "doso-gateway", "doso", "gateway"):
        assert resolve_llm_backend(alias) == "doso_gateway"
        assert alias in available_llm_backends()

    assert (
        normalize_gateway_openai_base_url("https://api.dosorobotics.com/voice")
        == "https://api.dosorobotics.com/voice/v1"
    )
    assert (
        normalize_gateway_openai_base_url("https://api.dosorobotics.com/voice/v1/")
        == "https://api.dosorobotics.com/voice/v1"
    )
    assert (
        normalize_gateway_openai_base_url("https://api.dosorobotics.com/voice/v1/chat/completions")
        == "https://api.dosorobotics.com/voice/v1"
    )


def test_doso_gateway_client_streams_with_purpose_and_zero_vendor_keys(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    captured: list[dict[str, Any]] = []

    class _MockGateway(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args: object) -> None:
            return

        def do_POST(self) -> None:
            n = int(self.headers.get("Content-Length") or "0")
            raw = self.rfile.read(n).decode("utf-8")
            captured.append(
                {
                    "path": self.path,
                    "auth": self.headers.get("Authorization"),
                    "device_id": self.headers.get("X-Device-Id"),
                    "purpose": self.headers.get("X-Voice-Purpose"),
                    "body": json.loads(raw),
                }
            )
            sse = (
                b'data: {"id":"cmpl-1","object":"chat.completion.chunk","choices":[{"index":0,"delta":{"role":"assistant","content":"{\\"action\\":\\"navigate\\"}"}}]}\n\n'
                b'data: {"id":"cmpl-1","object":"chat.completion.chunk","choices":[{"index":0,"delta":{},"finish_reason":"stop"}]}\n\n'
                b"data: [DONE]\n\n"
            )
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Content-Length", str(len(sse)))
            self.end_headers()
            self.wfile.write(sse)

    httpd = ThreadingHTTPServer(("127.0.0.1", 0), _MockGateway)
    port = httpd.server_address[1]
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    try:
        for k in ("OPENAI_API_KEY", "MOONSHOT_API_KEY", "DASHSCOPE_API_KEY", "ANTHROPIC_API_KEY", "DOSO_VOICE_TOKEN_URL"):
            monkeypatch.delenv(k, raising=False)
        monkeypatch.setenv("DOSO_VOICE_GATEWAY_URL", f"http://127.0.0.1:{port}/voice")
        monkeypatch.setenv("DOSO_VOICE_GATEWAY_TOKEN", "doso1.navpayload.sig123")
        monkeypatch.setenv("DOSO_DEVICE_ID", "thunder-003")
        monkeypatch.delenv("DOSO_NAV_LLM_PURPOSE", raising=False)

        client = create_llm_client(LLMConfig(backend="doso_gateway"))
        assert isinstance(client, DosoGatewayClient)
        assert client.is_available() is True
        assert client.supports_vision is True

        async def _run() -> str:
            try:
                return await client.chat([{"role": "user", "content": "去三楼会议室"}])
            finally:
                await client.close()

        reply = asyncio.run(_run())
        assert reply == '{"action":"navigate"}'
        assert len(captured) == 1
        assert captured[0]["path"] == "/voice/v1/chat/completions"
        assert captured[0]["auth"] == "Bearer doso1.navpayload.sig123"
        assert captured[0]["device_id"] == "thunder-003"
        assert captured[0]["purpose"] == "nav_plan"
        assert captured[0]["body"]["model"] == "nav_plan"
    finally:
        httpd.shutdown()
        httpd.server_close()


def test_gateway_token_cache_exchanges_and_recovers_clock_skew(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    skew_sec = 600
    seen_ts: list[int] = []

    class _SkewIssuer(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args: object) -> None:
            return

        def date_time_string(self, timestamp: float | None = None) -> str:
            return email.utils.formatdate(int(time.time()) + skew_sec, usegmt=True)

        def do_POST(self) -> None:
            n = int(self.headers.get("Content-Length") or "0")
            body = json.loads(self.rfile.read(n).decode("utf-8"))
            ts_ms = int(body.get("ts_ms") or 0)
            seen_ts.append(ts_ms)
            server_now = int(time.time()) + skew_sec
            if abs(server_now * 1000 - ts_ms) > 300_000:
                out = b'{"ok":false,"code":"challenge_expired"}'
                self.send_response(401)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(out)))
                self.end_headers()
                self.wfile.write(out)
                return
            out = json.dumps(
                {"ok": True, "token": "doso1.exchanged.sig", "expires_at": server_now + 3600}
            ).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(out)))
            self.end_headers()
            self.wfile.write(out)

    httpd = ThreadingHTTPServer(("127.0.0.1", 0), _SkewIssuer)
    port = httpd.server_address[1]
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    try:
        monkeypatch.delenv("DOSO_VOICE_GATEWAY_TOKEN", raising=False)
        monkeypatch.delenv("DOSO_DEVICE_TOKEN", raising=False)
        monkeypatch.delenv("DOSO_DEVICE_SIGNING_KEY_PATH", raising=False)
        monkeypatch.setenv("DOSO_VOICE_TOKEN_URL", f"http://127.0.0.1:{port}/functions/v1/voice-token")

        cache = GatewayTokenCache()
        tok1 = cache.get_token(device_id="thunder-003")
        tok2 = cache.get_token(device_id="thunder-003")
        assert tok1 == "doso1.exchanged.sig"
        assert tok2 == "doso1.exchanged.sig"
        assert len(seen_ts) == 2  # 1st expired due to skew, 2nd succeeded and cached
    finally:
        httpd.shutdown()
        httpd.server_close()

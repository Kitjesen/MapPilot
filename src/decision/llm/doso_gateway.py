"""Unified DOSO cloud AI gateway LLM client for LingTu semantic navigation.

Routes LingTu's heavy semantic/planning LLM & VLM calls through the fleet's
single ``doso-voice-gateway`` (OpenAI-compatible ``/v1/chat/completions``)
with ``X-Voice-Purpose: nav_plan`` and per-device ``doso1.*`` short-lived
tokens, eliminating third-party vendor API keys on the robot.
"""

from __future__ import annotations

import asyncio
import base64
import copy
import email.utils
import http.client
import json
import logging
import os
import secrets
import socket
import ssl
import subprocess
import tempfile
import threading
import time
import urllib.parse
from pathlib import Path
from typing import Any

from decision.llm.client import LLMConfig, LLMError, OpenAIClient

logger = logging.getLogger(__name__)

DEFAULT_NAV_PURPOSE = "nav_plan"
DEFAULT_GATEWAY_MODEL = "nav_plan"


def _env_str(*names: str, default: str = "") -> str:
    for name in names:
        val = (os.environ.get(name) or "").strip()
        if val:
            return val
    return default


def normalize_gateway_openai_base_url(raw_url: str) -> str:
    """Normalize a DOSO gateway URL to an OpenAI SDK ``base_url`` ending in ``/v1``.

    Examples::
        https://api.dosorobotics.com/voice -> https://api.dosorobotics.com/voice/v1
        https://api.dosorobotics.com/voice/v1 -> https://api.dosorobotics.com/voice/v1
        https://api.dosorobotics.com/voice/v1/chat/completions -> https://api.dosorobotics.com/voice/v1
    """
    clean = (raw_url or "").strip().rstrip("/")
    if not clean:
        return ""
    if clean.endswith("/chat/completions"):
        clean = clean[: -len("/chat/completions")].rstrip("/")
    if not clean.endswith("/v1"):
        clean = f"{clean}/v1"
    return clean


def canonical_challenge_json(device_id: str, ts_ms: int, nonce: str) -> str:
    """Canonical sorted-key JSON matching Supabase ``voice-token`` Ed25519 verifier."""
    return json.dumps(
        {"device_id": device_id, "nonce": nonce, "ts_ms": int(ts_ms)},
        separators=(",", ":"),
        sort_keys=True,
        ensure_ascii=False,
    )


def decode_signed_token_exp(token: str) -> float:
    """Extract Unix expiry timestamp (``exp``) from ``doso1.<b64url(json)>.<sig>``."""
    raw = (token or "").strip()
    if not raw.startswith("doso1."):
        return 0.0
    parts = raw.split(".")
    if len(parts) != 3:
        return 0.0
    try:
        b64 = parts[1] + "=" * ((4 - len(parts[1]) % 4) % 4)
        payload = json.loads(base64.urlsafe_b64decode(b64).decode("utf-8"))
        return float(payload.get("exp") or 0.0)
    except Exception:
        return 0.0


def sign_ed25519_pem(private_key_pem_path: str | Path, payload_bytes: bytes) -> str:
    """Sign ``payload_bytes`` with an Ed25519 PEM private key (cryptography or openssl)."""
    key_path = Path(private_key_pem_path)
    if not key_path.is_file():
        raise FileNotFoundError(f"device Ed25519 key not found: {key_path}")

    try:
        from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
        from cryptography.hazmat.primitives.serialization import load_pem_private_key

        key = load_pem_private_key(key_path.read_bytes(), password=None)
        if not isinstance(key, Ed25519PrivateKey):
            raise ValueError("private key is not Ed25519")
        return base64.urlsafe_b64encode(key.sign(payload_bytes)).rstrip(b"=").decode("ascii")
    except ImportError:
        pass

    with tempfile.NamedTemporaryFile(delete=False) as tf_in:
        tf_in.write(payload_bytes)
        in_path = tf_in.name
    try:
        proc = subprocess.run(
            ["openssl", "pkeyutl", "-sign", "-inkey", str(key_path), "-rawin", "-in", in_path],
            capture_output=True,
            check=True,
            timeout=5.0,
        )
        return base64.urlsafe_b64encode(proc.stdout).rstrip(b"=").decode("ascii")
    finally:
        try:
            os.unlink(in_path)
        except OSError:
            pass


class GatewayTokenCache:
    """Thread-safe short-lived ``doso1.*`` token cache with Ed25519 exchange & clock-skew sync."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._token = ""
        self._issued_at = 0.0
        self._expires_at = 0.0
        self._fail_until = 0.0
        self._clock_offset_ms = 0

    def clear(self) -> None:
        with self._lock:
            self._token = ""
            self._issued_at = 0.0
            self._expires_at = 0.0
            self._fail_until = 0.0
            self._clock_offset_ms = 0

    def get_token(self, *, device_id: str, timeout: float = 10.0) -> str:
        static_tok = _env_str("DOSO_VOICE_GATEWAY_TOKEN", "DOSO_DEVICE_TOKEN")
        if static_tok:
            return static_tok

        token_url = _env_str("DOSO_VOICE_TOKEN_URL")
        if not token_url:
            return ""

        now = time.time()
        with self._lock:
            if self._token and self._expires_at > now + 30.0:
                ttl = max(60.0, self._expires_at - self._issued_at)
                if (now - self._issued_at) < ttl * 0.75:
                    return self._token
            if now < self._fail_until:
                return self._token if (self._token and self._expires_at > now + 5.0) else ""

        fresh, exp = self._exchange_token(token_url=token_url, device_id=device_id, timeout=timeout)
        with self._lock:
            if fresh:
                self._token = fresh
                self._issued_at = now
                self._expires_at = exp if exp > now else (now + 3600.0)
                self._fail_until = 0.0
                return self._token
            self._fail_until = now + 10.0
            return self._token if (self._token and self._expires_at > now + 5.0) else ""

    def _signing_key_path(self) -> str:
        explicit = _env_str("DOSO_DEVICE_SIGNING_KEY_PATH", "DOSO_VOICE_SIGNING_KEY_PATH")
        if explicit:
            return explicit
        for cand in ("/etc/doso/device-signing-key.pem", "/etc/doso/robot-cloud/device.key"):
            if Path(cand).is_file():
                return cand
        return ""

    def _exchange_token(self, *, token_url: str, device_id: str, timeout: float) -> tuple[str, float]:
        parsed = urllib.parse.urlparse(token_url)
        if parsed.scheme not in {"http", "https"} or not parsed.hostname:
            return "", 0.0

        key_path = self._signing_key_path()
        apikey = _env_str("DOSO_VOICE_TOKEN_APIKEY", "SUPABASE_ANON_KEY")

        for attempt in range(2):
            with self._lock:
                offset_ms = self._clock_offset_ms
            ts_ms = int(time.time() * 1000) + offset_ms
            nonce = secrets.token_hex(12)
            body_obj: dict[str, Any] = {
                "device_id": device_id,
                "ts_ms": ts_ms,
                "nonce": nonce,
            }
            if key_path:
                try:
                    canonical = canonical_challenge_json(device_id, ts_ms, nonce).encode("utf-8")
                    body_obj["signature"] = sign_ed25519_pem(key_path, canonical)
                except Exception as exc:
                    logger.warning("DosoGatewayClient Ed25519 sign failed: %s", exc)
                    return "", 0.0

            payload = json.dumps(body_obj, separators=(",", ":")).encode("utf-8")
            headers = {"Content-Type": "application/json", "X-Device-Id": device_id}
            if apikey:
                headers["apikey"] = apikey
                headers["Authorization"] = f"Bearer {apikey}"

            port = parsed.port or (443 if parsed.scheme == "https" else 80)
            path = parsed.path or "/"
            if parsed.query:
                path = f"{path}?{parsed.query}"

            conn: http.client.HTTPConnection | None = None
            try:
                if parsed.scheme == "https":
                    conn = http.client.HTTPSConnection(
                        parsed.hostname, port, timeout=timeout, context=ssl.create_default_context()
                    )
                else:
                    conn = http.client.HTTPConnection(parsed.hostname, port, timeout=timeout)
                conn.request("POST", path, body=payload, headers=headers)
                resp = conn.getresponse()
                raw = resp.read()
                date_hdr = resp.getheader("Date") or ""
                if resp.status == 401 and attempt == 0 and date_hdr:
                    try:
                        server_ts = email.utils.parsedate_to_datetime(date_hdr).timestamp()
                        skew_ms = int((server_ts - time.time()) * 1000)
                        if abs(skew_ms) > 30_000:
                            with self._lock:
                                self._clock_offset_ms = skew_ms
                            continue
                    except Exception:
                        pass
                if 200 <= resp.status < 300:
                    data = json.loads(raw.decode("utf-8"))
                    tok = str(data.get("token") or "").strip()
                    if tok:
                        exp = float(data.get("expires_at") or 0.0) or decode_signed_token_exp(tok)
                        return tok, exp
                logger.warning("DosoGatewayClient token exchange failed: HTTP %d", resp.status)
                return "", 0.0
            except Exception as exc:
                logger.warning("DosoGatewayClient token exchange error: %s", exc)
                return "", 0.0
            finally:
                if conn is not None:
                    try:
                        conn.close()
                    except Exception:
                        pass
        return "", 0.0


class DosoGatewayClient(OpenAIClient):
    """OpenAI-compatible client routing LingTu planning/vision through ``doso-voice-gateway``."""

    supports_vision = True

    def __init__(self, config: LLMConfig, *, purpose: str | None = None):
        cfg = copy.copy(config)
        raw_base = cfg.base_url or _env_str("DOSO_VOICE_GATEWAY_URL")
        cfg.base_url = normalize_gateway_openai_base_url(raw_base)
        if not cfg.model or cfg.model in ("gpt-4o-mini", "gpt-4o"):
            cfg.model = _env_str("DOSO_NAV_LLM_MODEL", default=DEFAULT_GATEWAY_MODEL)
        cfg.api_key_env = ""
        super().__init__(cfg)
        self._purpose = (purpose or _env_str("DOSO_NAV_LLM_PURPOSE", default=DEFAULT_NAV_PURPOSE)).strip()
        self._device_id = _env_str("DOSO_DEVICE_ID", "DOSO_ROBOT_ID", "ASKME_DEVICE_ID") or socket.gethostname()
        self._token_cache = GatewayTokenCache()
        self._active_token = ""

    @property
    def purpose(self) -> str:
        return self._purpose

    @property
    def device_id(self) -> str:
        return self._device_id

    def _resolve_token(self) -> str:
        return self._token_cache.get_token(device_id=self._device_id, timeout=min(10.0, self.config.timeout_sec))

    def _apply_token(self, token: str) -> None:
        if not token:
            raise LLMError(
                "No DOSO gateway token available (set DOSO_VOICE_GATEWAY_TOKEN or DOSO_VOICE_TOKEN_URL)"
            )
        if self._client is None:
            try:
                from openai import AsyncOpenAI
            except ImportError:
                raise LLMError("openai package not installed. Run: pip install openai") from None

            self._active_token = token
            self._client = AsyncOpenAI(
                api_key=token,
                base_url=self.config.base_url,
                timeout=self.config.timeout_sec,
                max_retries=0,
                default_headers={
                    "X-Device-Id": self._device_id,
                    "X-Voice-Purpose": self._purpose,
                },
            )
        elif token != self._active_token:
            # Seamlessly rotate short-lived doso1.* token without rebuilding HTTP pool.
            self._active_token = token
            self._client.api_key = token

    def _ensure_client(self):
        if not self.config.base_url:
            raise LLMError("DOSO_VOICE_GATEWAY_URL is not configured for doso_gateway backend")
        self._apply_token(self._resolve_token())

    async def _ensure_client_async(self):
        if not self.config.base_url:
            raise LLMError("DOSO_VOICE_GATEWAY_URL is not configured for doso_gateway backend")
        token = await asyncio.to_thread(self._resolve_token)
        self._apply_token(token)

    def _on_http_error(self, exc: Exception) -> bool:
        status_code = getattr(exc, "status_code", None) or getattr(exc, "code", None)
        if status_code == 401 or "401" in str(exc):
            logger.warning("DosoGatewayClient received HTTP 401; clearing cached token for refresh")
            self._token_cache.clear()
            self._active_token = ""
            return True
        return False

    def is_available(self) -> bool:
        if not self.config.base_url:
            return False
        if _env_str("DOSO_VOICE_GATEWAY_TOKEN", "DOSO_DEVICE_TOKEN"):
            return True
        if _env_str("DOSO_VOICE_TOKEN_URL"):
            return time.time() >= self._token_cache._fail_until
        return False

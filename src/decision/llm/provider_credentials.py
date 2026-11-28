"""Local operator-owned storage for conversation model API keys and default model.

Secrets are written with owner-only permissions and applied to the Host process
environment for provider lookups; raw key values are never returned to callers.
"""

from __future__ import annotations

import json
import os
import secrets
import threading
from pathlib import Path

from decision.llm.acp import ACP_AGENTS
from decision.llm.client import resolve_llm_backend
from decision.llm.codex import MODELS as CODEX_MODELS
from decision.llm.conversation_models import KIMI_MODELS, PROVIDERS

_LOCK = threading.RLock()
_ORIGINAL_ENV: dict[str, str | None] = {}


def _store_path() -> Path:
    override = os.environ.get("LINGTU_MODEL_CONNECTIONS_PATH", "").strip()
    if override:
        return Path(override).expanduser()
    return Path.home() / ".lingtu" / "model_connections.json"


def _normalize_provider(provider: str) -> str:
    canonical = resolve_llm_backend((provider or "").strip())
    if canonical not in PROVIDERS:
        raise ValueError("unsupported_provider")
    return canonical


def _validate_api_key(api_key: str) -> str:
    cleaned = (api_key or "").strip()
    if not cleaned:
        raise ValueError("api_key_empty")
    if len(cleaned) > 512 or any(ord(ch) < 0x20 or ord(ch) == 0x7F for ch in cleaned):
        raise ValueError("api_key_invalid")
    return cleaned


def _known_models() -> set[str]:
    known = set(KIMI_MODELS) | set(CODEX_MODELS) | set(ACP_AGENTS)
    for _, _, models in PROVIDERS.values():
        known.update(models)
    return known


def _read_raw() -> dict:
    path = _store_path()
    if not path.is_file():
        return {"api_keys": {}, "default_model": None}
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {"api_keys": {}, "default_model": None}
    if not isinstance(payload, dict):
        return {"api_keys": {}, "default_model": None}
    raw_keys = payload.get("api_keys")
    api_keys = {
        k: v for k, v in raw_keys.items()
        if isinstance(k, str) and k in PROVIDERS and isinstance(v, str) and v.strip()
    } if isinstance(raw_keys, dict) else {}
    default_model = payload.get("default_model")
    if not isinstance(default_model, str) or not default_model.strip():
        default_model = None
    return {"api_keys": api_keys, "default_model": default_model}


def _write_raw(payload: dict) -> None:
    path = _store_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.{secrets.token_hex(8)}.tmp")
    data = json.dumps(payload, ensure_ascii=False, indent=2) + "\n"
    try:
        fd = os.open(str(tmp), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        try:
            os.write(fd, data.encode("utf-8"))
        finally:
            os.close(fd)
        os.replace(tmp, path)
        if os.name != "nt":
            os.chmod(path, 0o600)
    finally:
        if tmp.exists():
            try:
                tmp.unlink()
            except OSError:
                pass


def _remember_original_env(key_env: str) -> None:
    if key_env not in _ORIGINAL_ENV:
        _ORIGINAL_ENV[key_env] = os.environ.get(key_env)


def apply_saved_credentials() -> dict:
    """Apply persisted provider API keys into the current Host environment."""
    with _LOCK:
        payload = _read_raw()
        for provider, api_key in payload["api_keys"].items():
            _, key_env, _ = PROVIDERS[provider]
            _remember_original_env(key_env)
            os.environ[key_env] = api_key
        return payload


def saved_default_model() -> str | None:
    with _LOCK:
        return _read_raw()["default_model"]


def provider_credentials_status() -> dict:
    """Return configured/saved flags without ever returning key material."""
    with _LOCK:
        payload = apply_saved_credentials()
        saved_keys = payload["api_keys"]
        providers = {}
        for provider, (_, key_env, _) in PROVIDERS.items():
            providers[provider] = {
                "configured": bool(os.environ.get(key_env)),
                "saved": provider in saved_keys,
            }
        return {
            "providers": providers,
            "default_model": payload["default_model"],
        }


def save_provider_key(provider: str, api_key: str) -> dict:
    canonical = _normalize_provider(provider)
    cleaned = _validate_api_key(api_key)
    _, key_env, _ = PROVIDERS[canonical]
    with _LOCK:
        payload = _read_raw()
        _remember_original_env(key_env)
        payload["api_keys"][canonical] = cleaned
        _write_raw(payload)
        os.environ[key_env] = cleaned
        return {
            "provider": canonical,
            "configured": True,
            "saved": True,
        }


def delete_provider_key(provider: str) -> dict:
    canonical = _normalize_provider(provider)
    _, key_env, _ = PROVIDERS[canonical]
    with _LOCK:
        payload = _read_raw()
        payload["api_keys"].pop(canonical, None)
        _write_raw(payload)
        original = _ORIGINAL_ENV.get(key_env)
        if original:
            os.environ[key_env] = original
        elif key_env in _ORIGINAL_ENV:
            os.environ.pop(key_env, None)
        return {
            "provider": canonical,
            "configured": bool(os.environ.get(key_env)),
            "saved": False,
        }


def save_default_model(model: str) -> dict:
    cleaned = (model or "").strip()
    if cleaned and cleaned not in _known_models():
        raise ValueError("unknown_model")
    with _LOCK:
        payload = _read_raw()
        payload["default_model"] = cleaned or None
        _write_raw(payload)
        return {"default_model": payload["default_model"]}

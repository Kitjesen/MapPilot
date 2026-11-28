"""Unit tests for operator-owned provider API key and default model storage."""

from __future__ import annotations

import json
import os
from dataclasses import replace

import pytest

from decision.llm import provider_credentials as creds
from decision.llm.client import LLMConfig
from decision.tasks.conversation_inputs import get_conversation_options


def _reset_env_cache():
    creds._ORIGINAL_ENV.clear()


def test_save_and_delete_provider_key_restores_env(tmp_path, monkeypatch):
    store = tmp_path / "model_connections.json"
    monkeypatch.setenv("LINGTU_MODEL_CONNECTIONS_PATH", str(store))
    monkeypatch.setenv("OPENAI_API_KEY", "sk-original-shell-key")
    monkeypatch.delenv("ANTHROPIC_API_KEY", raising=False)
    _reset_env_cache()

    saved = creds.save_provider_key("openai", "  sk-ui-override-key  ")
    assert saved == {"provider": "openai", "configured": True, "saved": True}
    assert os.environ["OPENAI_API_KEY"] == "sk-ui-override-key"
    assert "sk-ui-override-key" not in json.dumps(saved)

    status = creds.provider_credentials_status()
    assert status["providers"]["openai"] == {"configured": True, "saved": True}
    assert status["providers"]["claude"] == {"configured": False, "saved": False}
    assert "sk-ui-override-key" not in json.dumps(status)

    cleared = creds.delete_provider_key("openai")
    assert cleared == {"provider": "openai", "configured": True, "saved": False}
    assert os.environ["OPENAI_API_KEY"] == "sk-original-shell-key"

    creds.save_provider_key("claude", "sk-ant-ui-key")
    assert os.environ["ANTHROPIC_API_KEY"] == "sk-ant-ui-key"
    cleared_claude = creds.delete_provider_key("claude")
    assert cleared_claude == {"provider": "claude", "configured": False, "saved": False}
    assert "ANTHROPIC_API_KEY" not in os.environ


def test_save_provider_key_rejects_invalid_inputs(tmp_path, monkeypatch):
    monkeypatch.setenv("LINGTU_MODEL_CONNECTIONS_PATH", str(tmp_path / "creds.json"))
    _reset_env_cache()

    with pytest.raises(ValueError, match="unsupported_provider"):
        creds.save_provider_key("unknown_vendor", "sk-123456")
    with pytest.raises(ValueError, match="api_key_empty"):
        creds.save_provider_key("openai", "   ")
    with pytest.raises(ValueError, match="api_key_invalid"):
        creds.save_provider_key("openai", "sk-bad\nkey")


def test_saved_default_model_applies_to_conversation_options(tmp_path, monkeypatch):
    monkeypatch.setenv("LINGTU_MODEL_CONNECTIONS_PATH", str(tmp_path / "creds.json"))
    monkeypatch.delenv("OPENAI_API_KEY", raising=False)
    monkeypatch.delenv("ANTHROPIC_API_KEY", raising=False)
    _reset_env_cache()

    creds.save_provider_key("claude", "sk-ant-test-key")
    assert creds.save_default_model("claude-sonnet-5-5") == {"default_model": "claude-sonnet-5-5"}

    base = replace(LLMConfig(), backend="openai", model="gpt-6.2-sol", api_key_env="OPENAI_API_KEY")
    options = get_conversation_options(base)
    assert options["default_model"] == "claude-sonnet-5-5"
    claude_entry = next(item for item in options["models"] if item["id"] == "claude-sonnet-5-5")
    assert claude_entry["configured"] is True

    with pytest.raises(ValueError, match="unknown_model"):
        creds.save_default_model("nonexistent-model-xyz")


def test_agent_init_loads_saved_key(tmp_path, monkeypatch):
    from decision.modules.agent_planner import AgentPlannerModule

    store = tmp_path / "creds.json"
    store.write_text(
        json.dumps({"api_keys": {"moonshot": "sk-boot-persisted-key"}, "default_model": "kimi-k3.1-pro"}),
        encoding="utf-8",
    )
    monkeypatch.setenv("LINGTU_MODEL_CONNECTIONS_PATH", str(store))
    monkeypatch.delenv("MOONSHOT_API_KEY", raising=False)
    _reset_env_cache()

    planner = AgentPlannerModule(llm_backend="kimi", conversation_db_path=str(tmp_path / "chat.db"))
    planner._init_llm()
    try:
        assert os.environ["MOONSHOT_API_KEY"] == "sk-boot-persisted-key"
        assert planner._llm_client is not None
        assert planner._llm_client.is_available() is True
    finally:
        planner.stop()


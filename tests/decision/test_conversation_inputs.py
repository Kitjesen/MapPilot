"""Conversation selections and uploaded content reach the model protocol."""

import base64
from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("agents")
pytest.importorskip("openai")

from decision.llm.client import LLMConfig
from decision.tasks import conversation_inputs as inputs


@pytest.fixture(autouse=True)
def clear_models_cache(monkeypatch, tmp_path):
    monkeypatch.setenv("LINGTU_MODEL_CONNECTIONS_PATH", str(tmp_path / "model_connections.json"))
    inputs._models_cache.clear()
    yield
    inputs._models_cache.clear()


@pytest.fixture
def config():
    return LLMConfig(backend="kimi", model="kimi-k3.1-pro", api_key_env="MOONSHOT_API_KEY",
                     base_url="https://api.moonshot.cn/v1")


def test_qwen_connection_reasoning_and_attachment_contract(config, monkeypatch):
    from decision.llm.conversation_models import conversation_config, provider_choices
    monkeypatch.setenv("DASHSCOPE_API_KEY", "test-only")
    for model in ("qwen4-max", "qwen3.8-max", "qwen3.7-plus", "qwen3.8-flash"):
        selected = conversation_config(config, model)
        assert selected.backend == "qwen"
        assert selected.base_url == "https://dashscope.aliyuncs.com/compatible-mode/v1"
        assert selected.api_key_env == "DASHSCOPE_API_KEY"
        inputs.validate_conversation_selection(config, model, "default", [])
    inputs.validate_conversation_selection(config, "qwen4-max", "default", [{"mime_type": "image/png"}])
    for model in ("qwen3.7-plus", "qwen3.8-flash"):
        with pytest.raises(ValueError, match="不支持图片"):
            inputs.validate_conversation_selection(config, model, "default", [{"mime_type": "image/png"}])
    qwen = conversation_config(config, "qwen3.7-plus")
    assert inputs.conversation_model_settings(qwen, qwen.model, "on").extra_body == {"enable_thinking": True}
    assert inputs.conversation_model_settings(qwen, qwen.model, "default").extra_body == {"enable_thinking": False}
    monkeypatch.delenv("DASHSCOPE_API_KEY")
    assert all(not row[3] for row in provider_choices(config) if row[0].backend == "qwen")
    with pytest.raises(ValueError, match="DASHSCOPE_API_KEY"):
        inputs.validate_conversation_selection(config, "qwen3.7-plus", "default", [])


def test_options_use_account_models_and_each_models_supported_reasoning(config, monkeypatch):
    client = SimpleNamespace(models=SimpleNamespace(list=lambda: SimpleNamespace(data=[
        SimpleNamespace(id="kimi-k3.1-pro"),
        SimpleNamespace(id="kimi-k3.1-pro-highspeed"),
        SimpleNamespace(id="kimi-k3"),
        SimpleNamespace(id="kimi-k2.6"),
        SimpleNamespace(id="unsupported-model"),
    ])))
    monkeypatch.setattr(inputs, "_client", lambda _config: nullcontext(client))
    options = inputs.get_conversation_options(config)
    moonshot_models = [model for model in options["models"] if model["provider"] == "moonshot"]
    assert [model["id"] for model in moonshot_models] == [
        "kimi-k3.1-pro", "kimi-k3.1-pro-highspeed", "kimi-k3", "kimi-k2.6",
    ]
    assert all(model["configured"] is True for model in moonshot_models)
    assert [value["id"] for value in moonshot_models[0]["reasoning"]] == ["default", "low", "high", "max"]
    assert [value["id"] for value in moonshot_models[3]["reasoning"]] == ["default", "off", "on"]


@pytest.mark.parametrize("model,reasoning,expected", [
    ("kimi-k3.1-pro", "high", {"reasoning_effort": "high"}),
    ("kimi-k3.1-pro", "default", {"reasoning_effort": "max"}),
    ("kimi-k3", "low", {"reasoning_effort": "low"}),
    ("kimi-k2.6", "off", {"thinking": {"type": "disabled"}}),
    ("kimi-k2.6", "on", {"thinking": {"type": "enabled"}}),
    ("kimi-k2.6", "default", {"thinking": {"type": "enabled"}}),
])
def test_provider_settings_preserve_real_thinking_controls(config, model, reasoning, expected):
    pytest.importorskip("agents")
    inputs.validate_conversation_selection(config, model, reasoning, [])
    settings = inputs.conversation_model_settings(config, model, reasoning)
    assert settings.extra_body == expected
    assert settings.include_usage is True
    assert settings.temperature is None
    assert settings.parallel_tool_calls is False


def test_invalid_model_or_thinking_mode_is_rejected(config, monkeypatch):
    monkeypatch.setenv("OPENAI_API_KEY", "test-openai")
    for model, reasoning in [
        ("other-provider-model", "default"),
        ("kimi-k2.6", "max"),
        ("kimi-k3.1-pro", "off"),
        ("gpt-6-luna", "xhigh"),
    ]:
        with pytest.raises(ValueError):
            inputs.validate_conversation_selection(config, model, reasoning, [])


def test_text_attachment_is_available_in_model_input(config):
    data = "地图说明\n入口在南侧。".encode()
    attachment = inputs.prepare_attachment(config, "说明.md", "text/markdown", base64.b64encode(data).decode())
    assert attachment["data"] == data
    assert attachment["mime_type"] == "text/plain"
    content = inputs.conversation_user_input("入口在哪里？", [attachment])["content"]
    assert content[0]["text"] == "入口在哪里？"
    assert "入口在南侧" in content[1]["text"]
    assert inputs.conversation_user_input("hello") == {"role": "user", "content": "hello"}


def test_image_uses_native_vision_content(config):
    data = base64.b64encode(b"\x89PNG\r\n\x1a\nfixture").decode()
    attachment = inputs.prepare_attachment(config, "target.png", "application/octet-stream", data)
    part = inputs.conversation_user_input("", [attachment])["content"][-1]
    assert part["type"] == "input_image"
    assert part["image_url"] == f"data:image/png;base64,{data}"
    with pytest.raises(ValueError, match="不支持图片"):
        inputs.validate_conversation_selection(LLMConfig(), None, "default", [attachment])


def test_document_extraction_releases_the_temporary_provider_file(config, monkeypatch):
    files = SimpleNamespace(create=Mock(return_value=SimpleNamespace(id="temporary-file")),
                            content=Mock(return_value=SimpleNamespace(text="# Specification\n42")), delete=Mock())
    monkeypatch.setattr(inputs, "_client", lambda *_args, **_kwargs: nullcontext(SimpleNamespace(files=files)))
    attachment = inputs.prepare_attachment(config, "spec.pdf", "application/pdf", base64.b64encode(b"%PDF-fixture").decode())
    assert "42" in attachment["content"][0]["text"]
    assert files.create.call_args.kwargs["purpose"] == "file-extract"
    files.delete.assert_called_once_with("temporary-file")
    files.content.side_effect = RuntimeError("provider unavailable")
    with pytest.raises(RuntimeError):
        inputs.prepare_attachment(config, "spec.pdf", "application/pdf", base64.b64encode(b"%PDF-fixture").decode())
    assert files.delete.call_count == 2


@pytest.mark.parametrize("name,data", [("file.txt", "not-base64!"), ("file.exe", "eA=="), ("file.png", "eA=="), ("empty.txt", "")])
def test_invalid_attachments_are_rejected(config, name, data):
    with pytest.raises(ValueError):
        inputs.prepare_attachment(config, name, "application/octet-stream", data)


def test_other_providers_use_their_own_credentials_and_protocol_settings(config, monkeypatch):
    from decision.llm.conversation_models import conversation_config

    monkeypatch.setenv("OPENAI_API_KEY", "test-openai")
    monkeypatch.setenv("ANTHROPIC_API_KEY", "test-anthropic")
    gpt = conversation_config(config, "gpt-6.2-astra")
    assert gpt.backend == "openai" and gpt.api_key_env == "OPENAI_API_KEY"
    assert gpt.base_url == "https://api.openai.com/v1"
    inputs.validate_conversation_selection(config, gpt.model, "xhigh", [])
    assert inputs.conversation_model_settings(gpt, gpt.model, "xhigh").reasoning.effort == "xhigh"
    luna = conversation_config(config, "gpt-6-luna")
    inputs.validate_conversation_selection(config, luna.model, "high", [])
    assert inputs.conversation_model_settings(luna, luna.model, "high").reasoning.effort == "high"
    claude = conversation_config(config, "claude-sonnet-5-5")
    assert claude.base_url == "https://api.anthropic.com/v1/"
    assert claude.api_key_env == "ANTHROPIC_API_KEY"
    settings = inputs.conversation_model_settings(claude, claude.model, "default")
    assert settings.temperature is None and settings.reasoning is None and settings.max_tokens == 8192
    with pytest.raises(ValueError, match="不支持这个思考"):
        inputs.validate_conversation_selection(config, claude.model, "high", [])
    assert config.backend == "kimi" and config.api_key_env == "MOONSHOT_API_KEY"


def test_grok_and_acp_models_have_separate_connection_contracts(config, monkeypatch):
    from decision.llm.conversation_models import conversation_config

    monkeypatch.setenv("XAI_API_KEY", "test-xai")
    for model in ("grok-4.7", "grok-420-reasoning", "grok-4.6"):
        grok = conversation_config(config, model)
        assert grok.backend == "grok" and grok.base_url == "https://api.x.ai/v1"
        inputs.validate_conversation_selection(config, model, "default", [])
        assert inputs._model_option(grok, grok.model)["image_input"] is False
    inputs.validate_conversation_selection(config, "grok-4.7", "xhigh", [])
    monkeypatch.setenv("LINGTU_ACP_COMMAND", "python")
    acp = conversation_config(config, "acp:grok")
    assert acp.backend == "acp" and acp.model == "grok"
    assert inputs._model_option(acp, acp.model)["image_input"] is False


def test_kilo_uses_its_acp_command(config, monkeypatch):
    from decision.llm.conversation_models import conversation_config

    monkeypatch.setattr("decision.llm.acp.acp_command_available", lambda _config: True)
    kilo = conversation_config(config, "acp:kilo")
    assert kilo.backend == "acp" and kilo.model == "kilo"
    assert kilo.command == "kilo" and kilo.command_args == ("acp",)
    inputs.validate_conversation_selection(config, "acp:kilo", "default", [])


def test_missing_provider_credentials_are_visible_and_rejected(config, monkeypatch):
    from decision.llm.conversation_models import provider_choices

    monkeypatch.delenv("OPENAI_API_KEY", raising=False)
    assert next(item for item in provider_choices(config) if item[1] == "gpt-6.2-astra")[3] is False
    with pytest.raises(ValueError, match="OPENAI_API_KEY"):
        inputs.validate_conversation_selection(config, "gpt-6.2-astra", "default", [])


def test_codex_subscription_is_distinct_from_api_key_and_keeps_images(config, monkeypatch):
    from decision.llm.codex_app_server import app_server
    from decision.llm.conversation_models import conversation_config

    monkeypatch.setattr(app_server, "status", lambda: {"connected": False})
    with pytest.raises(ValueError, match="登录"):
        inputs.validate_conversation_selection(config, "codex:gpt-6.2-astra", "default", [])
    monkeypatch.setattr(app_server, "status", lambda: {"connected": True})
    inputs.validate_conversation_selection(config, "codex:gpt-6.2-astra", "high", [{"mime_type": "image/png"}])
    chosen = conversation_config(config, "codex:gpt-6.2-astra")
    assert chosen.backend == "codex" and chosen.model == "gpt-6.2-astra"
    assert chosen.api_key_env == ""
    assert inputs.conversation_model_settings(chosen, chosen.model, "high").store is False


@pytest.mark.parametrize("connected", [False, True])
def test_unavailable_default_does_not_block_codex_login(config, monkeypatch, connected):
    from decision.llm.codex_app_server import app_server

    monkeypatch.setattr(app_server, "status", lambda: {"connected": connected})
    monkeypatch.setattr(inputs, "_client", Mock(side_effect=ValueError("default unavailable")))
    options = inputs.get_conversation_options(config)
    assert options["models"][0]["configured"] is False
    assert next(row for row in options["models"] if row["provider"] == "codex")["configured"] is connected
    assert {row["provider"] for row in options["models"]} == {
        "moonshot", "gemini", "openai", "claude", "qwen", "grok", "acp", "codex",
    }


def test_custom_default_model_via_env_is_preserved_and_validated(monkeypatch):
    from decision.llm.conversation_models import conversation_config

    custom = LLMConfig(backend="kimi", model="kimi-custom-preview", api_key_env="MOONSHOT_API_KEY",
                       base_url="https://api.moonshot.cn/v1")
    assert conversation_config(custom, None) == custom
    assert conversation_config(custom, "kimi-custom-preview") == custom
    inputs.validate_conversation_selection(custom, "kimi-custom-preview", "default", [])
    settings = inputs.conversation_model_settings(custom, "kimi-custom-preview", "default")
    assert settings.temperature == custom.temperature
    client = SimpleNamespace(models=SimpleNamespace(list=lambda: SimpleNamespace(data=[
        SimpleNamespace(id="kimi-k3.1-pro"),
    ])))
    monkeypatch.setattr(inputs, "_client", lambda _config: nullcontext(client))
    options = inputs.get_conversation_options(custom)
    assert options["default_model"] == "kimi-custom-preview"
    assert [row["id"] for row in options["models"] if row["provider"] == "moonshot"] == [
        "kimi-custom-preview", "kimi-k3.1-pro",
    ]


def test_moonshot_models_list_is_cached_for_60s_and_supports_refresh(config, monkeypatch):
    now = [100.0]
    calls = []
    available_batches = [
        [SimpleNamespace(id="kimi-k3.1-pro")],
        [SimpleNamespace(id="kimi-k3.1-pro"), SimpleNamespace(id="kimi-k3")],
        [SimpleNamespace(id="kimi-k2.6")],
    ]

    def fake_client(_config):
        calls.append(1)
        batch = available_batches[len(calls) - 1]
        return nullcontext(SimpleNamespace(models=SimpleNamespace(list=lambda: SimpleNamespace(data=batch))))

    monkeypatch.setattr(inputs.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(inputs, "_client", fake_client)

    first = inputs.get_conversation_options(config)
    second = inputs.get_conversation_options(config)
    assert len(calls) == 1
    assert [m["id"] for m in first["models"] if m["provider"] == "moonshot"] == ["kimi-k3.1-pro"]
    assert [m["id"] for m in second["models"] if m["provider"] == "moonshot"] == ["kimi-k3.1-pro"]

    refreshed = inputs.get_conversation_options(config, refresh=True)
    assert len(calls) == 2
    assert [m["id"] for m in refreshed["models"] if m["provider"] == "moonshot"] == [
        "kimi-k3.1-pro", "kimi-k3",
    ]

    now[0] += 61.0
    expired = inputs.get_conversation_options(config)
    assert len(calls) == 3
    assert [m["id"] for m in expired["models"] if m["provider"] == "moonshot"] == [
        "kimi-k3.1-pro", "kimi-k2.6",
    ]


def test_provider_connection_checks_codex_acp_and_api_key_providers_without_leaking_keys(config, monkeypatch):
    import sys

    from decision.llm.codex_app_server import app_server

    monkeypatch.setattr(app_server, "status", lambda: {"connected": True, "inference_verified": False})
    codex_ok = inputs.test_provider_connection(config, "codex", "codex:gpt-6.2-astra")
    assert codex_ok["ok"] is True and codex_ok["provider"] == "codex"
    assert codex_ok["model"] == "codex:gpt-6.2-astra" and codex_ok["error"] is None
    assert codex_ok["latency_ms"] >= 0 and codex_ok["inference_verified"] is False

    monkeypatch.setattr(app_server, "status", lambda: {"connected": False, "error": "not logged in"})
    codex_fail = inputs.test_provider_connection(config, "codex")
    assert codex_fail["ok"] is False and "not logged in" in codex_fail["error"]

    monkeypatch.setenv("LINGTU_KILO_COMMAND", sys.executable)
    acp_ok = inputs.test_provider_connection(config, "acp", "acp:kilo")
    assert acp_ok["ok"] is True and acp_ok["provider"] == "acp" and acp_ok["model"] == "acp:kilo"
    assert acp_ok["inference_verified"] is False

    monkeypatch.setenv("LINGTU_KILO_COMMAND", "missing-kilo-binary-xyz")
    acp_fail = inputs.test_provider_connection(config, "acp:kilo")
    assert acp_fail["ok"] is False and acp_fail["provider"] == "acp" and acp_fail["error"]

    monkeypatch.delenv("OPENAI_API_KEY", raising=False)
    missing = inputs.test_provider_connection(config, "openai")
    assert missing["ok"] is False and "OPENAI_API_KEY" in missing["error"]

    secret = "sk-super-secret-value-12345"
    monkeypatch.setenv("OPENAI_API_KEY", secret)
    probed = []

    def ok_client(probe_config, timeout=20):
        probed.append((probe_config.base_url, timeout))
        return nullcontext(SimpleNamespace(models=SimpleNamespace(list=lambda: SimpleNamespace(data=[]))))

    monkeypatch.setattr(inputs, "_client", ok_client)
    openai_ok = inputs.test_provider_connection(config, "openai", "gpt-6.2-astra")
    assert openai_ok["ok"] is True and openai_ok["model"] == "gpt-6.2-astra"
    assert openai_ok["inference_verified"] is False and openai_ok["error"] is None
    assert probed == [("https://api.openai.com/v1", 10)]

    def leaking_client(_probe_config, timeout=20):
        raise RuntimeError(f"auth rejected for key {secret}")

    monkeypatch.setattr(inputs, "_client", leaking_client)
    openai_fail = inputs.test_provider_connection(config, "openai")
    assert openai_fail["ok"] is False
    assert secret not in openai_fail["error"]
    assert "[redacted]" in openai_fail["error"]


# Switching to Kimi from a non-Moonshot default backend must resolve, gate on MOONSHOT_API_KEY, and support K3/K2.6.
def test_moonshot_provider_from_non_kimi_default(monkeypatch):
    from decision.llm.conversation_models import conversation_config, provider_choices

    qwen_default = LLMConfig(backend="qwen", model="qwen-turbo", api_key_env="DASHSCOPE_API_KEY")
    monkeypatch.setenv("MOONSHOT_API_KEY", "test-moonshot")

    options = inputs.get_conversation_options(qwen_default)
    moonshot = {row["id"]: row for row in options["models"] if row["provider"] == "moonshot"}
    assert set(moonshot) == {
        "kimi-k3.2-flash", "kimi-k3.1-pro", "kimi-k3.1-pro-highspeed", "kimi-k3", "kimi-k2.6",
    }
    assert all(row["configured"] is True for row in moonshot.values())
    assert all(row["image_input"] is True for row in moonshot.values())
    assert [v["id"] for v in moonshot["kimi-k3.1-pro"]["reasoning"]] == ["default", "low", "high", "max"]
    assert [v["id"] for v in moonshot["kimi-k2.6"]["reasoning"]] == ["default", "off", "on"]

    resolved = conversation_config(qwen_default, "kimi-k3.1-pro")
    assert resolved.backend == "moonshot"
    assert resolved.base_url == "https://api.moonshot.cn/v1"
    assert resolved.api_key_env == "MOONSHOT_API_KEY"
    inputs.validate_conversation_selection(qwen_default, "kimi-k3.1-pro", "high", [{"mime_type": "image/png"}])
    assert inputs.conversation_model_settings(resolved, "kimi-k3.1-pro", "high").extra_body == {"reasoning_effort": "high"}
    assert inputs.conversation_model_settings(resolved, "kimi-k3.1-pro", "default").extra_body == {"reasoning_effort": "max"}

    monkeypatch.delenv("MOONSHOT_API_KEY", raising=False)
    assert all(not row[3] for row in provider_choices(qwen_default) if row[0].backend == "moonshot")
    with pytest.raises(ValueError, match="MOONSHOT_API_KEY"):
        inputs.validate_conversation_selection(qwen_default, "kimi-k3.1-pro", "default", [])

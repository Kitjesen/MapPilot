"""Provider options and attachment input for persistent robot conversations."""

from __future__ import annotations

import base64
import binascii
import os
import threading
import time
from dataclasses import replace
from pathlib import Path

from decision.llm.client import LLMConfig, resolve_llm_backend
from decision.llm.conversation_models import (
    ACP_MODELS,
    KIMI_MODELS,
    PROVIDERS,
    conversation_config,
    provider_choices,
)

MAX_ATTACHMENT_BYTES = 10 * 1024 * 1024
MAX_ATTACHMENTS = 4
MAX_DOCUMENT_CHARACTERS = 120_000
TEXT_EXTENSIONS = {".txt", ".md", ".csv", ".json", ".yaml", ".yml", ".log", ".py", ".cpp", ".h", ".ts", ".js"}
IMAGE_TYPES = {".png": "image/png", ".jpg": "image/jpeg", ".jpeg": "image/jpeg", ".webp": "image/webp"}
DOCUMENT_TYPES = {".pdf": "application/pdf", ".docx": "application/vnd.openxmlformats-officedocument.wordprocessingml.document", ".doc": "application/msword"}
KIMI_VISION_MODELS = {"kimi-k3.2-flash", "kimi-k3.1-pro", "kimi-k3.1-pro-highspeed", "kimi-k3", "kimi-k2.6", "kimi-k2.5"}
KIMI_EFFORT_MODELS = {"kimi-k3.1-pro", "kimi-k3.1-pro-highspeed", "kimi-k3"}
KIMI_THINKING_TOGGLE_MODELS = {"kimi-k3.2-flash", "kimi-k2.6", "kimi-k2.5"}
QWEN_VISION_MODELS = {"qwen4-max", "qwen3.8-max"}
QWEN_THINKING_MODELS = {"qwen4-max", "qwen3.8-max", "qwen3.7-plus", "qwen3.8-flash"}
OPENAI_XHIGH_MODELS = {"gpt-6.2-astra", "gpt-6.2-sol", "gpt-5.6-sol"}
OPENAI_HIGH_MODELS = {"gpt-6-luna"}

_MODELS_CACHE_TTL_SEC = 60.0
_models_cache_lock = threading.Lock()
_models_cache: dict[tuple[str, str], tuple[float, frozenset[str]]] = {}


def _moonshot(config: LLMConfig) -> bool:
    return resolve_llm_backend(config.backend) == "moonshot"


def _model_label(model: str) -> str:
    if model in KIMI_MODELS:
        return KIMI_MODELS[model]
    if model in ACP_MODELS:
        return ACP_MODELS[model]
    for _, _, models in PROVIDERS.values():
        if model in models:
            return models[model]
    return model


def _model_option(config: LLMConfig, model: str) -> dict:
    backend = resolve_llm_backend(config.backend)
    reasoning = [{"id": "default", "label": "默认"}]
    if backend == "qwen" and model in QWEN_THINKING_MODELS:
        reasoning += [{"id": "off", "label": "快速"}, {"id": "on", "label": "深度思考"}]
    elif _moonshot(config) and model in KIMI_EFFORT_MODELS:
        reasoning += [{"id": "low", "label": "低"}, {"id": "high", "label": "高"}, {"id": "max", "label": "最高"}]
    elif _moonshot(config) and model in KIMI_THINKING_TOGGLE_MODELS:
        reasoning += [{"id": "off", "label": "快速"}, {"id": "on", "label": "深度思考"}]
    elif config.backend == "codex":
        reasoning += [{"id": key, "label": label} for key, label in
                      [("low", "低"), ("medium", "中"), ("high", "高"), ("xhigh", "更高")]]
    elif config.backend == "acp":
        reasoning = [{"id": "default", "label": "默认"}]
    elif backend == "openai" and model in OPENAI_XHIGH_MODELS:
        reasoning += [{"id": key, "label": label} for key, label in
                      [("low", "低"), ("medium", "中"), ("high", "高"), ("xhigh", "更高")]]
    elif backend == "openai" and model in OPENAI_HIGH_MODELS:
        reasoning += [{"id": key, "label": label} for key, label in
                      [("low", "低"), ("medium", "中"), ("high", "高")]]
    elif backend == "grok" and model == "grok-4.7":
        reasoning += [{"id": key, "label": label} for key, label in
                      [("low", "低"), ("medium", "中"), ("high", "高"), ("xhigh", "更高")]]
    image_input = (
        config.backend == "codex"
        or (_moonshot(config) and model in KIMI_VISION_MODELS)
        or (backend == "qwen" and model in QWEN_VISION_MODELS)
        or any(model in entry[2] for provider, entry in PROVIDERS.items() if provider not in {"moonshot", "qwen", "grok"})
    )
    extensions = set(TEXT_EXTENSIONS)
    if image_input:
        extensions |= set(IMAGE_TYPES)
    if _moonshot(config):
        extensions |= set(DOCUMENT_TYPES)
    return {
        "attachment_accept": ",".join(sorted(extensions)),
        "id": model,
        "label": _model_label(model),
        "reasoning": reasoning,
        "provider": backend,
        "image_input": image_input,
    }


def _client(config: LLMConfig, timeout: float = 20):
    from openai import OpenAI

    key = os.environ.get(config.api_key_env)
    if not key:
        raise ValueError("模型密钥尚未配置。")
    return OpenAI(api_key=key, base_url=config.base_url or None, timeout=timeout, max_retries=0)


def _moonshot_available_models(config: LLMConfig, *, refresh: bool = False) -> set[str]:
    key = (config.base_url or "", config.api_key_env or "")
    now = time.monotonic()
    if not refresh:
        with _models_cache_lock:
            cached = _models_cache.get(key)
            if cached is not None and now - cached[0] < _MODELS_CACHE_TTL_SEC:
                return set(cached[1])
    try:
        with _client(config) as client:
            available = {model.id for model in client.models.list().data}
    except Exception:
        if refresh:
            with _models_cache_lock:
                _models_cache.pop(key, None)
        raise
    with _models_cache_lock:
        _models_cache[key] = (time.monotonic(), frozenset(available))
    return available


def invalidate_models_cache() -> None:
    with _models_cache_lock:
        _models_cache.clear()


def get_conversation_options(config: LLMConfig, *, refresh: bool = False) -> dict:
    from decision.llm.provider_credentials import apply_saved_credentials

    saved_creds = apply_saved_credentials()
    models = [config.model]
    default_error = ""
    if _moonshot(config):
        from openai import OpenAIError

        try:
            available = _moonshot_available_models(config, refresh=refresh)
            models = [model for model in KIMI_MODELS if model in available]
            if config.model not in models:
                models.insert(0, config.model)
        except (ValueError, OpenAIError):
            default_error = "默认模型连接不可用，请在模型连接中配置或登录其他提供商。"
    default_configured = (
        (not default_error) if _moonshot(config)
        else (not config.api_key_env or bool(os.environ.get(config.api_key_env)))
    )
    choices = [{**_model_option(config, model), "configured": default_configured,
                "key_env": config.api_key_env} for model in models]
    if default_error:
        for choice in choices:
            choice["connection_error"] = default_error
    for connection, model, label, configured in provider_choices(config):
        if _moonshot(config) and _moonshot(connection):
            continue
        if model not in models:
            choices.append({**_model_option(connection, model), "label": label,
                            "configured": configured, "key_env": connection.api_key_env})
    preferred_default = saved_creds.get("default_model")
    resolved_default = (
        preferred_default
        if preferred_default and any(item["id"] == preferred_default and item.get("configured") for item in choices)
        else config.model
    )
    extensions = set(TEXT_EXTENSIONS) | set(IMAGE_TYPES)
    if _moonshot(config):
        extensions.update(DOCUMENT_TYPES)
    return {
        "available": True,
        "provider": resolve_llm_backend(config.backend),
        "default_model": resolved_default,
        "default_reasoning": "default",
        "models": choices,
        "attachments": {"accept": ",".join(sorted(extensions)), "max_files": MAX_ATTACHMENTS,
                        "max_file_bytes": MAX_ATTACHMENT_BYTES},
    }


def _sanitize_error(exc: Exception, secret: str = "") -> str:
    text = str(exc).strip() or type(exc).__name__
    if secret and secret in text:
        text = text.replace(secret, "[redacted]")
    return text.splitlines()[0][:300]


def test_provider_connection(default: LLMConfig, provider: str, model: str | None = None) -> dict:
    """Verify provider availability or API endpoint reachability without exposing credentials."""
    from decision.llm.provider_credentials import apply_saved_credentials

    apply_saved_credentials()
    started = time.monotonic()
    raw = (provider or "").strip()
    if raw.startswith("acp:"):
        provider_name = "acp"
        target_model = model or raw
    else:
        provider_name = resolve_llm_backend(raw) if raw else ""
        target_model = model

    def reply(ok: bool, resolved_model: str | None, *, inference_verified: bool = False,
              endpoint_verified: bool = False, error: str | None = None) -> dict:
        return {
            "ok": ok,
            "provider": provider_name,
            "model": resolved_model,
            "latency_ms": round((time.monotonic() - started) * 1000),
            "inference_verified": inference_verified,
            "endpoint_verified": endpoint_verified,
            "error": error,
        }

    if provider_name == "codex":
        from decision.llm.codex_app_server import app_server

        try:
            status = app_server.status()
        except Exception as exc:
            return reply(False, target_model, error=_sanitize_error(exc))
        if status.get("connected"):
            return reply(True, target_model,
                         inference_verified=bool(status.get("inference_verified", False)),
                         endpoint_verified=True)
        return reply(False, target_model,
                     error=str(status.get("error") or "Codex App Server 尚未登录 ChatGPT。"))

    if provider_name == "acp":
        from decision.llm.acp import ACP_AGENTS, acp_agent_status, acp_provider_statuses

        if target_model:
            agent_id = target_model if target_model.startswith("acp:") else f"acp:{target_model}"
            if agent_id not in ACP_AGENTS:
                return reply(False, target_model, error=f"未知 ACP Agent：{target_model}")
            status = acp_agent_status(default, agent_id)
            if status["available"]:
                return reply(True, agent_id, inference_verified=False, endpoint_verified=True)
            missing = status["command"] or status["command_env"]
            return reply(False, agent_id, error=f"ACP 命令不可用：{missing}")
        statuses = acp_provider_statuses(default)
        first = next((item for item in statuses if item["available"]), None)
        if first is not None:
            return reply(True, first["id"], inference_verified=False, endpoint_verified=True)
        return reply(False, None, error="未检测到可用的 ACP Agent 命令。")

    if provider_name == "moonshot":
        base_url = default.base_url or "https://api.moonshot.cn/v1" if _moonshot(default) else "https://api.moonshot.cn/v1"
        api_key_env = default.api_key_env or "MOONSHOT_API_KEY" if _moonshot(default) else "MOONSHOT_API_KEY"
        resolved_model = target_model or (default.model if _moonshot(default) else next(iter(KIMI_MODELS)))
    elif provider_name in PROVIDERS:
        url, key_env, models_map = PROVIDERS[provider_name]
        same_default = (resolve_llm_backend(default.backend) == provider_name
                        and (not target_model or target_model == default.model))
        base_url = (default.base_url or url) if same_default else url
        api_key_env = (default.api_key_env or key_env) if same_default else key_env
        resolved_model = target_model or next(iter(models_map))
    else:
        return reply(False, target_model, error=f"不支持的提供商：{provider}")

    api_key = os.environ.get(api_key_env, "")
    if not api_key:
        return reply(False, resolved_model, error=f"未配置环境变量 {api_key_env}。")

    probe_config = replace(default, backend=provider_name, model=resolved_model,
                           base_url=base_url, api_key_env=api_key_env, timeout_sec=10.0, max_retries=0)
    try:
        with _client(probe_config, timeout=10) as client:
            listed = client.models.list()
        if provider_name == "moonshot":
            available = frozenset(item.id for item in getattr(listed, "data", []) or [] if getattr(item, "id", None))
            with _models_cache_lock:
                _models_cache[(base_url, api_key_env)] = (time.monotonic(), available)
        return reply(True, resolved_model, inference_verified=False, endpoint_verified=True)
    except Exception as exc:
        return reply(False, resolved_model, error=_sanitize_error(exc, api_key))


def validate_conversation_selection(config: LLMConfig, model: str | None, reasoning: str,
                                    attachments: list[dict]) -> None:
    default = config
    selected = model or config.model
    config = conversation_config(config, selected)
    if config.backend == "codex":
        from decision.llm.codex_app_server import app_server

        try:
            connected = app_server.status()["connected"]
        except Exception:
            connected = False
        if not connected:
            raise ValueError("请先在 Codex App Server 中登录 ChatGPT。")
    elif selected != config.model and not (_moonshot(config) and selected in KIMI_MODELS) and selected not in ACP_MODELS:
        raise ValueError("当前服务未配置这个模型。")
    if config.backend == "acp":
        from decision.llm.acp import acp_command_available

        if not acp_command_available(config):
            raise ValueError("请先配置可用的 ACP Agent 命令。")
    default_backend = resolve_llm_backend(default.backend)
    if any(
        backend != default_backend and selected in entry[2]
        for backend, entry in PROVIDERS.items()
    ) and not os.environ.get(config.api_key_env):
        raise ValueError(f"请在服务端配置 {config.api_key_env} 后使用这个模型。")
    option = _model_option(config, selected)
    if reasoning not in {choice["id"] for choice in option["reasoning"]}:
        raise ValueError("所选模型不支持这个思考选项。")
    if len(attachments) > MAX_ATTACHMENTS:
        raise ValueError("每条消息最多附加 4 个文件。")
    if not option["image_input"] and any(item["mime_type"].startswith("image/") for item in attachments):
        raise ValueError("所选模型不支持图片，请更换模型或移除图片。")


def prepare_attachment(config: LLMConfig, name: str, mime_type: str, data_base64: str) -> dict:
    if not name or len(name) > 255:
        raise ValueError("附件名称为空或过长。")
    if len(data_base64) > ((MAX_ATTACHMENT_BYTES + 2) // 3) * 4:
        raise ValueError("单个附件最大 10 MB。")
    try:
        data = base64.b64decode(data_base64, validate=True)
    except (binascii.Error, ValueError) as exc:
        raise ValueError("附件编码无效。") from exc
    if not data or len(data) > MAX_ATTACHMENT_BYTES:
        raise ValueError("附件不能为空，单个附件最大 10 MB。")
    extension = Path(name).suffix.lower()
    if extension in IMAGE_TYPES:
        mime_type = IMAGE_TYPES[extension]
        signatures = {
            "image/png": data.startswith(b"\x89PNG\r\n\x1a\n"),
            "image/jpeg": data.startswith(b"\xff\xd8\xff"),
            "image/webp": data.startswith(b"RIFF") and data[8:12] == b"WEBP",
        }
        if not signatures[mime_type]:
            raise ValueError("图片格式与文件扩展名不匹配。")
        content = [{"type": "input_text", "text": f"附件图片 {name}"},
                   {"type": "input_image", "image_url": f"data:{mime_type};base64,{data_base64}", "detail": "auto"}]
    else:
        if extension in TEXT_EXTENSIONS:
            mime_type = "text/plain"
            try:
                document = data.decode("utf-8-sig")
            except UnicodeDecodeError as exc:
                raise ValueError("文本附件需要 UTF-8 编码。") from exc
        elif extension in DOCUMENT_TYPES and _moonshot(config):
            mime_type = DOCUMENT_TYPES[extension]
            with _client(config, timeout=60) as client:
                uploaded = client.files.create(file=(name, data, mime_type), purpose="file-extract")
                try:
                    document = client.files.content(uploaded.id).text
                finally:
                    client.files.delete(uploaded.id)
        else:
            raise ValueError("当前服务不支持这个附件格式。")
        if len(document) > MAX_DOCUMENT_CHARACTERS:
            raise ValueError("文档提取文本超过 12 万字符，请拆分后上传。")
        if not document.strip():
            raise ValueError("附件中没有提取到可读取的文字。")
        content = [{"type": "input_text", "text": f"附件文档 {name}\n\n{document}"}]
    return {"name": name, "mime_type": mime_type, "size": len(data), "data": data, "content": content}


def conversation_model_settings(config: LLMConfig, model: str, reasoning: str):
    from agents import ModelSettings

    if config.backend == "codex":
        from openai.types.shared import Reasoning

        effort = "medium" if reasoning == "default" else reasoning
        return ModelSettings(store=False, parallel_tool_calls=False,
                             reasoning=Reasoning.model_construct(effort=effort))

    if resolve_llm_backend(config.backend) == "qwen" and model in QWEN_THINKING_MODELS:
        return ModelSettings(parallel_tool_calls=False, extra_body={"enable_thinking": reasoning == "on"})

    if resolve_llm_backend(config.backend) == "claude":
        return ModelSettings(parallel_tool_calls=False, max_tokens=8192)
    if resolve_llm_backend(config.backend) == "openai" and model in PROVIDERS["openai"][2]:
        from openai.types.shared import Reasoning

        effort = "medium" if reasoning == "default" else reasoning
        return ModelSettings(parallel_tool_calls=False,
                             reasoning=Reasoning.model_construct(effort=effort))
    if resolve_llm_backend(config.backend) == "grok" and model == "grok-4.7":
        extra = {"reasoning_effort": "high" if reasoning == "default" else reasoning}
        return ModelSettings(parallel_tool_calls=False, extra_body=extra)
    if _moonshot(config) and model in KIMI_EFFORT_MODELS:
        extra = {"reasoning_effort": "max" if reasoning == "default" else reasoning}
        return ModelSettings(parallel_tool_calls=False, include_usage=True, extra_body=extra)
    if _moonshot(config) and model in KIMI_THINKING_TOGGLE_MODELS:
        thinking = {"type": "disabled"} if reasoning == "off" else {"type": "enabled"}
        return ModelSettings(parallel_tool_calls=False, include_usage=True, extra_body={"thinking": thinking})
    return ModelSettings(temperature=config.temperature, parallel_tool_calls=False)


def conversation_user_input(text: str, attachments: list[dict] | None = None) -> dict:
    if not attachments:
        return {"role": "user", "content": text}
    content = [{"type": "input_text", "text": text}] if text else []
    for attachment in attachments:
        content.extend(attachment["content"])
    return {"role": "user", "content": content}

"""Conversation-only provider choices; each turn owns its resolved connection."""

import os
from dataclasses import replace

from decision.llm.acp import ACP_AGENTS
from decision.llm.client import LLMConfig, resolve_llm_backend

KIMI_MODELS = {
    "kimi-k3.2-flash": "Kimi K3.2 Flash",
    "kimi-k3.1-pro": "Kimi K3.1 Pro",
    "kimi-k3.1-pro-highspeed": "Kimi K3.1 Pro Fast",
    "kimi-k3": "Kimi K3",
    "kimi-k2.6": "Kimi K2.6",
}

CODEX_BASE_URL = "https://chatgpt.com/backend-api/codex"
CODEX_MODELS = {
    "codex:gpt-6.2-astra": "GPT-6.2 Astra · Codex",
    "codex:gpt-6.2-sol": "GPT-6.2 Sol · Codex",
    "codex:gpt-5.6-sol": "GPT-5.6 Sol · Codex",
}

PROVIDERS = {
    "moonshot": ("https://api.moonshot.cn/v1", "MOONSHOT_API_KEY", KIMI_MODELS),
    "gemini": ("https://generativelanguage.googleapis.com/v1beta/openai/", "GEMINI_API_KEY", {
        "gemini-2.5-flash": "Gemini 2.5 Flash",
        "gemini-2.5-pro": "Gemini 2.5 Pro",
    }),
    "qwen": ("https://dashscope.aliyuncs.com/compatible-mode/v1", "DASHSCOPE_API_KEY", {
        "qwen4-max": "Qwen4 Max",
        "qwen3.8-max": "Qwen3.8 Max",
        "qwen3.7-plus": "Qwen3.7 Plus",
        "qwen3.8-flash": "Qwen3.8 Flash",
    }),
    "openai": ("https://api.openai.com/v1", "OPENAI_API_KEY", {
        "gpt-6.2-astra": "GPT-6.2 Astra",
        "gpt-6.2-sol": "GPT-6.2 Sol",
        "gpt-6-luna": "GPT-6 Luna",
        "gpt-5.6-sol": "GPT-5.6 Sol",
    }),
    "claude": ("https://api.anthropic.com/v1/", "ANTHROPIC_API_KEY", {
        "claude-opus-5-5": "Claude Opus 5.5",
        "claude-sonnet-5-5": "Claude Sonnet 5.5",
        "claude-haiku-5-5": "Claude Haiku 5.5",
        "claude-fable-5-2": "Claude Fable 5.2",
    }),
    "grok": ("https://api.x.ai/v1", "XAI_API_KEY", {
        "grok-4.7": "Grok 4.7 · xAI",
        "grok-420-reasoning": "Grok 4.20 · xAI",
        "grok-4.6": "Grok 4.6 · xAI",
    }),
}

ACP_MODELS = {model: spec["label"] for model, spec in ACP_AGENTS.items()}


def conversation_config(default: LLMConfig, model: str | None) -> LLMConfig:
    from decision.llm.acp import acp_agent_config

    if model in CODEX_MODELS:
        return replace(default, backend="codex", model=model.removeprefix("codex:"), base_url=CODEX_BASE_URL,
                       api_key_env="", timeout_sec=120, max_retries=0)
    if model in ACP_AGENTS:
        return acp_agent_config(default, model)
    if not model or model == default.model:
        return default
    if resolve_llm_backend(default.backend) == "moonshot" and model in KIMI_MODELS:
        return replace(default, model=model)
    for backend, (url, key, models) in PROVIDERS.items():
        if model in models:
            return replace(default, backend=backend, model=model, base_url=url,
                           api_key_env=key, timeout_sec=120, max_retries=0)
    return default


def provider_choices(default: LLMConfig):
    for _, _, models in PROVIDERS.values():
        for model, label in models.items():
            config = conversation_config(default, model)
            yield config, model, label, bool(os.environ.get(config.api_key_env))
    from decision.llm.acp import acp_agent_choices
    from decision.llm.codex_app_server import app_server

    try:
        connected = app_server.status()["connected"]
    except Exception:
        connected = False
    for model, label in CODEX_MODELS.items():
        yield conversation_config(default, model), model, label, connected
    yield from acp_agent_choices(default)

"""Decision module."""

import asyncio
import json
import logging
import os
import random
from abc import ABC, abstractmethod
from dataclasses import dataclass

from runtime.registry import get, list_plugins, register

logger = logging.getLogger(__name__)


@dataclass
class LLMConfig:
    """L L M Config."""

    backend: str = "openai"
    model: str = "gpt-4o-mini"
    api_key_env: str = "OPENAI_API_KEY"
    timeout_sec: float = 10.0
    max_retries: int = 2
    temperature: float = 0.2
    base_url: str = ""
    command: str = ""
    command_args: tuple[str, ...] = ()
    cwd: str = ""
    thinking_mode: str = "disabled"
    max_tokens: int = 4096


class LLMClientBase(ABC):
    """L L M Client Base."""

    supports_vision = False
    supports_reasoning_effort = False
    supports_parallel_tool_calls = True
    strict_tool_finish_reason = True

    def __init__(self, config: LLMConfig):
        self.config = config
        self.last_usage: dict[str, int] = {}
        self._api_key = os.environ.get(config.api_key_env, "")
        if not self._api_key and resolve_llm_backend(config.backend) not in {"acp", "doso_gateway"}:
            logger.warning(
                "API key not found in env var '%s'. Set it before making LLM calls.",
                config.api_key_env,
            )
        elif len(self._api_key) < 10:
            logger.warning(
                "%s appears invalid (too short: %d chars), %s backend may fail",
                config.api_key_env,
                len(self._api_key),
                config.backend,
            )

    @abstractmethod
    async def chat(
        self,
        messages: list[dict[str, str]],
        temperature: float | None = None,
    ) -> str:
        """Chat."""
        ...

    async def chat_with_tools(
        self,
        messages: list[dict],
        tools: list[dict],
        *,
        temperature: float | None = None,
        reasoning_effort: str = "",
        thinking_mode: str = "",
    ) -> dict:
        """Return one native assistant message for tool-calling agents."""
        raise LLMError(f"Backend '{self.config.backend}' does not support native chat_with_tools")

    @abstractmethod
    def is_available(self) -> bool:
        """Is available."""
        ...

    async def close(self):
        """Close underlying HTTP resources. Override in subclasses that hold clients."""
        return None


class LLMError(Exception):
    """L L M Error."""

    pass


# ================================================================

# ================================================================


class OpenAIClient(LLMClientBase):
    """Open A I Client."""

    supports_vision = True

    def __init__(self, config: LLMConfig):
        super().__init__(config)
        self._client = None

    def _ensure_client(self):
        if self._client is None:
            try:
                from openai import AsyncOpenAI

                kwargs = {
                    "api_key": self._api_key,
                    "timeout": self.config.timeout_sec,
                    "max_retries": 0,
                }

                if hasattr(self.config, "base_url") and self.config.base_url:
                    kwargs["base_url"] = self.config.base_url
                self._client = AsyncOpenAI(**kwargs)
            except ImportError:
                raise LLMError("openai package not installed. Run: pip install openai") from None

    async def _ensure_client_async(self):
        self._ensure_client()

    def _on_http_error(self, exc: Exception) -> bool:
        """Optional hook for subclasses (e.g. token cache clear on 401). Return True to retry."""
        return False

    def _completion_options(
        self,
        temperature: float,
        reasoning_effort: str = "",
        thinking_mode: str = "",
    ) -> dict:
        return {"temperature": temperature, "max_tokens": self.config.max_tokens}

    async def chat(
        self,
        messages: list[dict],
        temperature: float | None = None,
        *,
        reasoning_effort: str = "",
        thinking_mode: str = "",
    ) -> str:
        message = await self._chat_completion(
            messages,
            temperature=temperature,
            reasoning_effort=reasoning_effort,
            thinking_mode=thinking_mode,
        )
        return message.get("content") or ""

    async def chat_with_tools(
        self,
        messages: list[dict],
        tools: list[dict],
        *,
        temperature: float | None = None,
        reasoning_effort: str = "",
        thinking_mode: str = "",
    ) -> dict:
        """Return one native assistant message for the serial Agent tool loop."""
        return await self._chat_completion(
            messages,
            temperature=temperature,
            tools=tools,
            reasoning_effort=reasoning_effort,
            thinking_mode=thinking_mode,
        )

    async def _chat_completion(
        self,
        messages: list[dict],
        *,
        temperature: float | None = None,
        tools: list[dict] | None = None,
        reasoning_effort: str = "",
        thinking_mode: str = "",
    ) -> dict:
        if not self.supports_vision and any(
            part.get("type") == "image_url"
            for message in messages
            if isinstance(message.get("content"), list)
            for part in message["content"]
        ):
            raise LLMError(f"Model '{self.config.model}' has no verified vision support in this adapter")
        await self._ensure_client_async()
        temp = temperature if temperature is not None else self.config.temperature
        eff_thinking = thinking_mode or self.config.thinking_mode

        for attempt in range(self.config.max_retries + 1):
            try:
                opts = self._completion_options(
                    temp,
                    reasoning_effort=reasoning_effort,
                    thinking_mode=eff_thinking,
                )
                kwargs = dict(
                    model=self.config.model,
                    messages=messages,
                    stream=True,
                    **opts,
                )
                if tools is not None:
                    kwargs.update(tools=tools, tool_choice="auto")
                    if self.supports_parallel_tool_calls:
                        kwargs["parallel_tool_calls"] = False
                stream = await self._client.chat.completions.create(**kwargs)
                chunks = []
                reasoning_chunks = []
                tool_fragments = {}
                finish_reason = None
                usage_obj = None
                try:
                    async for chunk in stream:
                        if getattr(chunk, "usage", None) is not None:
                            usage_obj = chunk.usage
                        delta = chunk.choices[0].delta if chunk.choices else None
                        if chunk.choices and chunk.choices[0].finish_reason:
                            finish_reason = chunk.choices[0].finish_reason
                        if delta and delta.content:
                            chunks.append(delta.content)
                        if delta and tools is not None:
                            reasoning = getattr(delta, "reasoning_content", None)
                            if reasoning:
                                reasoning_chunks.append(reasoning)
                            for fragment in delta.tool_calls or []:
                                call = tool_fragments.setdefault(fragment.index, {
                                    "id": "", "type": "function", "function": {"name": "", "arguments": ""},
                                })
                                if fragment.id:
                                    call["id"] = fragment.id
                                if fragment.type:
                                    call["type"] = fragment.type
                                if fragment.function:
                                    if fragment.function.name:
                                        call["function"]["name"] = fragment.function.name
                                    call["function"]["arguments"] += fragment.function.arguments or ""
                finally:
                    await stream.close()
                if usage_obj is not None:
                    self.last_usage = {
                        "prompt_tokens": int(getattr(usage_obj, "prompt_tokens", 0) or 0),
                        "completion_tokens": int(getattr(usage_obj, "completion_tokens", 0) or 0),
                    }
                if finish_reason == "length":
                    raise LLMError("Model reply exceeded the completion token limit")
                tool_calls = [tool_fragments[index] for index in sorted(tool_fragments)]
                if tools is not None and finish_reason not in {"stop", "tool_calls"}:
                    raise LLMError("Model tool reply did not finish successfully")
                if (
                    tools is not None
                    and self.strict_tool_finish_reason
                    and bool(tool_calls) != (finish_reason == "tool_calls")
                ):
                    raise LLMError("Model tool calls do not match the reply finish reason")
                if len(tool_calls) > 1:
                    raise LLMError("Agent requires one tool call per turn")
                if any(call["type"] != "function" or not call["id"] or not call["function"]["name"]
                       for call in tool_calls):
                    raise LLMError("Model returned an incomplete tool call")
                content = "".join(chunks)
                if not content.strip() and not tool_calls and attempt < self.config.max_retries:
                    logger.warning(
                        "OpenAI API returned empty response, retrying (%d/%d)",
                        attempt + 1,
                        self.config.max_retries,
                    )
                    await asyncio.sleep(2**attempt + random.uniform(0, 0.5 * 2**attempt))
                    continue
                message = {"role": "assistant", "content": content or None}
                if tool_calls:
                    message["tool_calls"] = tool_calls
                if reasoning_chunks:
                    message["reasoning_content"] = "".join(reasoning_chunks)
                return message
            except (KeyboardInterrupt, SystemExit):
                raise
            except LLMError:
                raise
            except Exception as e:
                err_str = str(e)
                if self._on_http_error(e) and attempt < self.config.max_retries:
                    await self._ensure_client_async()
                    continue
                if "invalid temperature" in err_str and temp != 1.0 and attempt < self.config.max_retries:
                    logger.info("Retrying with temperature=1.0 (model constraint)")
                    temp = 1.0
                    continue
                if attempt < self.config.max_retries:
                    err_lower = err_str.lower()
                    status_code = getattr(e, "status_code", None) or getattr(e, "code", None)
                    if status_code == 429 or (status_code is None and ("429" in err_str or "rate" in err_lower)):
                        wait = min(2 ** (attempt + 1), 30.0)
                        logger.warning(
                            "Rate limited (429), waiting %.1fs before retry %d/%d",
                            wait,
                            attempt + 1,
                            self.config.max_retries,
                        )
                        await asyncio.sleep(wait + random.uniform(0, 0.5 * wait))
                    elif status_code in (500, 502, 503) or (
                        status_code is None and any(s in err_str for s in ("500", "502", "503"))
                    ):
                        wait = 2**attempt
                        logger.warning(
                            "Server error on attempt %d: %s, retrying in %ds",
                            attempt + 1,
                            e,
                            wait,
                        )
                        await asyncio.sleep(wait + random.uniform(0, 0.5 * wait))
                    elif "timeout" in err_lower or "timed out" in err_lower:
                        logger.warning(
                            "OpenAI timeout on attempt %d, retrying immediately",
                            attempt + 1,
                        )
                    else:
                        wait = 2**attempt
                        logger.warning(
                            "OpenAI API attempt %d failed (%s): %s, retrying in %ds",
                            attempt + 1,
                            type(e).__name__,
                            e,
                            wait,
                        )
                        await asyncio.sleep(wait + random.uniform(0, 0.5 * wait))
                else:
                    raise LLMError(f"OpenAI API failed after {attempt + 1} attempts: {e}") from e

        # Should not reach here, but guard against falling through with empty content
        return {"role": "assistant", "content": None}

    async def chat_with_image(
        self,
        text_prompt: str,
        image_base64: str,
        system_prompt: str = "",
        temperature: float | None = None,
    ) -> str:
        """Chat with image."""
        messages = []
        if system_prompt:
            messages.append({"role": "system", "content": system_prompt})

        messages.append(
            {
                "role": "user",
                "content": [
                    {"type": "text", "text": text_prompt},
                    {
                        "type": "image_url",
                        "image_url": {
                            "url": f"data:image/jpeg;base64,{image_base64}",
                            "detail": "low",
                        },
                    },
                ],
            }
        )

        return await self.chat(messages, temperature=temperature)

    async def close(self):
        """Close underlying HTTP client to release connections."""
        if self._client is not None:
            try:
                await self._client.close()
            except (AttributeError, TypeError):
                pass
            self._client = None

    def is_available(self) -> bool:
        return bool(self._api_key)


# ================================================================

# ================================================================


class ClaudeClient(LLMClientBase):
    """Claude Client."""

    def __init__(self, config: LLMConfig):
        super().__init__(config)
        self._client = None

    def _ensure_client(self):
        if self._client is None:
            try:
                from anthropic import AsyncAnthropic

                kwargs = dict(
                    api_key=self._api_key,
                    timeout=self.config.timeout_sec,
                )
                if self.config.base_url:
                    kwargs["base_url"] = self.config.base_url
                self._client = AsyncAnthropic(**kwargs)
            except ImportError:
                raise LLMError("anthropic package not installed. Run: pip install anthropic") from None

    async def chat(
        self,
        messages: list[dict[str, str]],
        temperature: float | None = None,
    ) -> str:
        self._ensure_client()
        temp = temperature if temperature is not None else self.config.temperature

        system_msg = ""
        chat_messages = []
        for m in messages:
            if m["role"] == "system":
                system_msg = m["content"]
            else:
                chat_messages.append(m)

        for attempt in range(self.config.max_retries + 1):
            try:
                response = await self._client.messages.create(
                    model=self.config.model,
                    max_tokens=4096,
                    system=system_msg,
                    messages=chat_messages,
                    temperature=temp,
                )

                return "".join(block.text for block in response.content if hasattr(block, "text"))
            except (KeyboardInterrupt, SystemExit):
                raise
            except LLMError:
                raise
            except Exception as e:
                if attempt < self.config.max_retries:
                    err_str = str(e)
                    err_lower = err_str.lower()
                    status_code = getattr(e, "status_code", None) or getattr(e, "code", None)
                    if status_code == 429 or (status_code is None and ("429" in err_str or "rate" in err_lower)):
                        wait = min(2 ** (attempt + 1), 30.0)
                        logger.warning(
                            "Claude rate limited (429), waiting %.1fs before retry %d/%d",
                            wait,
                            attempt + 1,
                            self.config.max_retries,
                        )
                        await asyncio.sleep(wait + random.uniform(0, 0.5 * wait))
                    elif status_code in (500, 502, 503) or (
                        status_code is None and any(s in err_str for s in ("500", "502", "503"))
                    ):
                        wait = 2**attempt
                        logger.warning(
                            "Claude server error on attempt %d: %s, retrying in %ds",
                            attempt + 1,
                            e,
                            wait,
                        )
                        await asyncio.sleep(wait + random.uniform(0, 0.5 * wait))
                    elif "timeout" in err_lower or "timed out" in err_lower:
                        logger.warning(
                            "Claude timeout on attempt %d, retrying immediately",
                            attempt + 1,
                        )
                    else:
                        wait = 2**attempt
                        logger.warning(
                            "Claude API attempt %d failed (%s): %s, retrying in %ds",
                            attempt + 1,
                            type(e).__name__,
                            e,
                            wait,
                        )
                        await asyncio.sleep(wait + random.uniform(0, 0.5 * wait))
                else:
                    raise LLMError(f"Claude API failed after {attempt + 1} attempts: {e}") from e

        # Should not reach here, but guard against falling through
        return ""

    async def close(self):
        """Close underlying HTTP client to release connections."""
        if self._client is not None:
            try:
                await self._client.close()
            except (AttributeError, TypeError):
                pass
            self._client = None

    def is_available(self) -> bool:
        return bool(self._api_key)


# ================================================================

# ================================================================


class QwenClient(OpenAIClient):
    """Qwen Client supporting DashScope OpenAI-compatible vision/tools and legacy dashscope SDK."""

    _DEFAULT_COMPAT_BASE_URL = "https://dashscope.aliyuncs.com/compatible-mode/v1"
    supports_vision = True

    def __init__(self, config: LLMConfig):
        import copy

        cfg = copy.copy(config)
        self._explicit_base_url = bool(cfg.base_url)
        if not cfg.base_url:
            cfg.base_url = self._DEFAULT_COMPAT_BASE_URL
        if not cfg.api_key_env or cfg.api_key_env == "OPENAI_API_KEY":
            cfg.api_key_env = "DASHSCOPE_API_KEY"
        super().__init__(cfg)

    async def chat(
        self,
        messages: list[dict],
        temperature: float | None = None,
        *,
        reasoning_effort: str = "",
        thinking_mode: str = "",
    ) -> str:
        if self._explicit_base_url or any(isinstance(m.get("content"), list) for m in messages):
            return await super().chat(
                messages,
                temperature=temperature,
                reasoning_effort=reasoning_effort,
                thinking_mode=thinking_mode,
            )
        temp = temperature if temperature is not None else self.config.temperature
        for attempt in range(self.config.max_retries + 1):
            try:
                return await asyncio.wait_for(
                    asyncio.get_running_loop().run_in_executor(None, self._sync_call, messages, temp),
                    timeout=self.config.timeout_sec,
                )
            except asyncio.TimeoutError:
                if attempt < self.config.max_retries:
                    await asyncio.sleep(1 + random.uniform(0, 0.5))
                    continue
                raise LLMError(f"Qwen API call timed out after {self.config.timeout_sec}s") from None
            except (KeyboardInterrupt, SystemExit, LLMError):
                raise
            except Exception as e:
                if attempt < self.config.max_retries:
                    await asyncio.sleep(min(2 ** (attempt + 1), 30.0))
                else:
                    raise LLMError(f"Qwen API failed after {attempt + 1} attempts: {e}") from e
        return ""

    def _sync_call(self, messages: list[dict[str, str]], temperature: float) -> str:
        """Legacy DashScope SDK call."""
        try:
            from dashscope import Generation
        except ImportError:
            raise LLMError("dashscope package not installed. Run: pip install dashscope") from None

        response = Generation.call(
            model=self.config.model,
            messages=messages,
            temperature=temperature,
            result_format="message",
            timeout=self.config.timeout_sec,
            api_key=self._api_key,
        )
        if response.status_code == 200:
            return response.output.choices[0].message.content
        raise LLMError(f"Qwen API error {response.status_code}: {response.message}")

    def is_available(self) -> bool:
        return bool(self._api_key)


class GeminiClient(OpenAIClient):
    """Google Gemini OpenAI-compatible multimodal & tool-calling client."""

    _DEFAULT_BASE_URL = "https://generativelanguage.googleapis.com/v1beta/openai/"
    supports_vision = True
    supports_parallel_tool_calls = False
    strict_tool_finish_reason = False

    def __init__(self, config: LLMConfig):
        import copy

        cfg = copy.copy(config)
        if not cfg.base_url:
            cfg.base_url = self._DEFAULT_BASE_URL
        if not cfg.api_key_env or cfg.api_key_env == "OPENAI_API_KEY":
            cfg.api_key_env = "GEMINI_API_KEY"
        if not cfg.model or cfg.model in ("gpt-4o-mini", "gpt-4o"):
            cfg.model = "gemini-2.5-flash"
        super().__init__(cfg)


class MoonshotClient(OpenAIClient):
    """Moonshot client with model-specific vision and completion parameters."""

    _DEFAULT_BASE_URL = "https://api.moonshot.cn/v1"

    def __init__(self, config: LLMConfig):
        import copy

        config = copy.copy(config)
        if not config.base_url:
            config.base_url = self._DEFAULT_BASE_URL
        if not config.api_key_env or config.api_key_env == "OPENAI_API_KEY":
            config.api_key_env = "MOONSHOT_API_KEY"
        if not config.model or config.model in ("gpt-4o-mini", "gpt-4o"):
            config.model = "kimi-k2.6"
        super().__init__(config)

    @property
    def supports_vision(self) -> bool:
        return self.config.model in {
            "kimi-k3.2-flash",
            "kimi-k3.2",
            "kimi-k3.2-pro",
            "kimi-k3.1-pro",
            "kimi-k3.1-pro-highspeed",
            "kimi-k3",
            "kimi-k2.6",
            "kimi-k2.5",
        }

    @property
    def supports_reasoning_effort(self) -> bool:
        return self.config.model in {
            "kimi-k3.2",
            "kimi-k3.2-pro",
            "kimi-k3.1-pro",
            "kimi-k3.1-pro-highspeed",
            "kimi-k3",
        }

    def _completion_options(
        self,
        temperature: float,
        reasoning_effort: str = "",
        thinking_mode: str = "",
    ) -> dict:
        eff_thinking = thinking_mode or self.config.thinking_mode
        if self.config.model in {"kimi-k2.5", "kimi-k2.6"}:
            # K2.5/K2.6 fix temperature at 0.6 in non-thinking mode. Omit it as
            # documented instead of forwarding the caller's 0.0/0.2 value.
            return {"extra_body": {"thinking": {"type": "disabled"}}, "max_tokens": self.config.max_tokens}
        if self.config.model == "kimi-k3.2-flash":
            if eff_thinking == "disabled":
                return {
                    "extra_body": {"thinking": {"type": "disabled"}},
                    "max_tokens": self.config.max_tokens,
                }
            return {"max_tokens": max(self.config.max_tokens, 8192)}
        if self.config.model in {"kimi-k3.2", "kimi-k3.2-pro", "kimi-k3.1-pro", "kimi-k3.1-pro-highspeed", "kimi-k3"}:
            # K3 models reject the legacy thinking toggle and manage temperature internally.
            opts: dict = {"max_tokens": self.config.max_tokens}
            if reasoning_effort:
                opts["extra_body"] = {"reasoning_effort": reasoning_effort}
            return opts
        return super()._completion_options(temperature, reasoning_effort=reasoning_effort, thinking_mode=eff_thinking)


def _is_failover_error(exc: Exception) -> bool:
    if isinstance(exc, (asyncio.TimeoutError, TimeoutError, ConnectionError)):
        return True
    msg = str(exc).lower()
    return any(tok in msg for tok in ("timeout", "timed out", "429", "rate", "500", "502", "503", "504", "connection"))


class FallbackLLMClient(LLMClientBase):
    """Failover wrapper that switches to backup clients on transient outages or 429s."""

    def __init__(self, primary: LLMClientBase, fallbacks: list[LLMClientBase] | tuple[LLMClientBase, ...]):
        self._clients: list[LLMClientBase] = [primary, *fallbacks]
        self._active_idx = 0
        self.fallback_count = 0
        self.config = primary.config
        self._api_key = getattr(primary, "_api_key", "")
        self.last_usage: dict[str, int] = {}

    @property
    def supports_vision(self) -> bool:
        return any(c.supports_vision for c in self._clients)

    @property
    def supports_reasoning_effort(self) -> bool:
        return self._clients[self._active_idx].supports_reasoning_effort

    @property
    def active_client(self) -> LLMClientBase:
        return self._clients[self._active_idx]

    async def chat(self, messages: list[dict], temperature: float | None = None) -> str:
        return await self._dispatch("chat", messages, temperature=temperature)

    async def chat_with_tools(
        self,
        messages: list[dict],
        tools: list[dict],
        *,
        temperature: float | None = None,
        reasoning_effort: str = "",
        thinking_mode: str = "",
    ) -> dict:
        return await self._dispatch(
            "chat_with_tools",
            messages,
            tools,
            temperature=temperature,
            reasoning_effort=reasoning_effort,
            thinking_mode=thinking_mode,
        )

    async def _dispatch(self, method: str, *args, **kwargs):
        last_exc: Exception | None = None
        for idx, client in enumerate(self._clients):
            try:
                res = await getattr(client, method)(*args, **kwargs)
                if idx != self._active_idx and idx > 0:
                    self.fallback_count += 1
                self._active_idx = idx
                self.last_usage = dict(client.last_usage)
                return res
            except (KeyboardInterrupt, SystemExit):
                raise
            except Exception as exc:
                last_exc = exc
                if idx + 1 < len(self._clients) and _is_failover_error(exc):
                    logger.warning("LLM primary '%s' failed (%s); failing over to '%s'",
                                   client.config.model, exc, self._clients[idx + 1].config.model)
                    continue
                raise
        raise LLMError(f"All fallback LLM backends failed: {last_exc}") from last_exc

    def is_available(self) -> bool:
        return any(c.is_available() for c in self._clients)

    async def close(self):
        for c in self._clients:
            await c.close()


# ================================================================

# ================================================================


class MockLLMClient(LLMClientBase):
    """Mock L L M Client."""

    _ROOM_HINTS: dict = {
        "eat": ("kitchen", ["dining table", "refrigerator", "table"]),
        "dining": ("kitchen", ["dining table", "refrigerator", "table"]),
        "kitchen": ("kitchen", ["dining table", "refrigerator", "counter"]),
        "cook": ("kitchen", ["stove", "refrigerator", "counter"]),
        "sleep": ("bedroom", ["bed", "pillow", "wardrobe"]),
        "bed": ("bedroom", ["bed"]),
        "bedroom": ("bedroom", ["bed", "wardrobe"]),
        "sit": ("living_room", ["sofa", "chair"]),
        "relax": ("living_room", ["sofa", "tv"]),
        "living": ("living_room", ["sofa", "tv", "chair"]),
        "bathroom": ("bathroom", ["toilet", "sink", "bathtub"]),
        "wash": ("bathroom", ["sink", "toilet"]),
        "work": ("study", ["desk", "chair", "bookshelf"]),
        "study": ("study", ["desk", "bookshelf"]),
    }

    def __init__(self, config: LLMConfig):
        super().__init__(config)

    def is_available(self) -> bool:
        return True

    async def chat(
        self,
        messages: list[dict[str, str]],
        temperature: float | None = None,
    ) -> str:
        """Chat."""
        import json as _json
        import re

        full_text = " ".join(m.get("content", "") for m in messages).lower()

        objects: list[dict] = []
        try:
            for m in messages:
                content = m.get("content", "")

                match = re.search(r'\{[\s\S]*?"objects"[\s\S]*?\}', content)
                if match:
                    sg = _json.loads(match.group(0))
                    objects = sg.get("objects", [])
                    if objects:
                        break
        except (json.JSONDecodeError, TypeError, KeyError, ValueError):
            pass  # Mock client: scene graph parsing is best-effort

        target_label = ""
        target_x, target_y, target_z = 1.0, 0.0, 0.0
        confidence = 0.0
        reasoning = "MockLLM: rule-based keyword match (not real inference)"

        preferred_labels: list[str] = []
        for kw, (room, labels) in self._ROOM_HINTS.items():
            if kw in full_text:
                preferred_labels = labels
                reasoning = f"Mock LLM: keyword '{kw}' suggests room={room}; preferred labels={labels}"
                break

        if objects and preferred_labels:
            for pref in preferred_labels:
                for obj in objects:
                    if pref in obj.get("label", "").lower():
                        pos = obj.get("position", {})
                        if isinstance(pos, dict):
                            target_x = float(pos.get("x", 1.0))
                            target_y = float(pos.get("y", 0.0))
                            target_z = float(pos.get("z", 0.0))
                        elif isinstance(pos, (list, tuple)) and len(pos) >= 2:
                            target_x, target_y = float(pos[0]), float(pos[1])
                            target_z = float(pos[2]) if len(pos) > 2 else 0.0
                        target_label = obj.get("label", pref)

                        break
                if target_label:
                    break

        if not target_label:
            common_objects = [
                "chair",
                "table",
                "sofa",
                "bed",
                "door",
                "refrigerator",
                "dining table",
                "counter",
                "desk",
                "tv",
            ]
            for name in common_objects:
                if name in full_text:
                    target_label = name

                    for obj in objects:
                        if name in obj.get("label", "").lower():
                            pos = obj.get("position", {})
                            if isinstance(pos, dict):
                                target_x = float(pos.get("x", 1.0))
                                target_y = float(pos.get("y", 0.0))
                                target_z = float(pos.get("z", 0.0))
                            elif isinstance(pos, (list, tuple)) and len(pos) >= 2:
                                target_x, target_y = float(pos[0]), float(pos[1])
                                target_z = float(pos[2]) if len(pos) > 2 else 0.0
                            break
                    break

        if not target_label:
            target_label = "unknown"
            reasoning = "Mock LLM: no known target matched; suggesting exploration"

        response = {
            "action": "navigate",
            "target": {"x": target_x, "y": target_y, "z": target_z},
            "target_label": target_label,
            "confidence": confidence,
            "reasoning": reasoning,
            "mock": True,
        }
        return _json.dumps(response, ensure_ascii=False)


# ================================================================

# ================================================================

_BACKEND_ALIASES = {
    "openai": "openai",
    "gpt": "openai",
    "claude": "claude",
    "anthropic": "claude",
    "qwen": "qwen",
    "dashscope": "qwen",
    "moonshot": "moonshot",
    "kimi": "moonshot",
    "gemini": "gemini",
    "google": "gemini",
    "mock": "mock",
    "offline": "mock",
    "test": "mock",
    "acp": "acp",
    "t3": "acp",
    "t3code": "acp",
    "doso_gateway": "doso_gateway",
    "doso-gateway": "doso_gateway",
    "doso": "doso_gateway",
    "gateway": "doso_gateway",
}


@register("llm_client", "openai", description="OpenAI-compatible chat client")
class _OpenAIClientProvider:
    @staticmethod
    def create(config: LLMConfig) -> LLMClientBase:
        return OpenAIClient(config)


@register("llm_client", "claude", description="Anthropic Claude chat client")
class _ClaudeClientProvider:
    @staticmethod
    def create(config: LLMConfig) -> LLMClientBase:
        return ClaudeClient(config)


@register("llm_client", "qwen", description="Alibaba Qwen/DashScope chat client")
class _QwenClientProvider:
    @staticmethod
    def create(config: LLMConfig) -> LLMClientBase:
        return QwenClient(config)


@register("llm_client", "moonshot", description="Moonshot/Kimi OpenAI-compatible chat client")
class _MoonshotClientProvider:
    @staticmethod
    def create(config: LLMConfig) -> LLMClientBase:
        return MoonshotClient(config)


@register("llm_client", "gemini", description="Google Gemini OpenAI-compatible multimodal client")
class _GeminiClientProvider:
    @staticmethod
    def create(config: LLMConfig) -> LLMClientBase:
        return GeminiClient(config)


@register("llm_client", "mock", description="Offline deterministic mock LLM client")
class _MockLLMClientProvider:
    @staticmethod
    def create(config: LLMConfig) -> LLMClientBase:
        return MockLLMClient(config)


@register("llm_client", "acp", description="Local Agent Client Protocol command")
class _AcpClientProvider:
    @staticmethod
    def create(config: LLMConfig) -> LLMClientBase:
        from decision.llm.acp import AcpClient

        return AcpClient(config)


@register("llm_client", "doso_gateway", description="Unified DOSO cloud AI gateway client (zero on-robot vendor keys)")
class _DosoGatewayClientProvider:
    @staticmethod
    def create(config: LLMConfig) -> LLMClientBase:
        from decision.llm.doso_gateway import DosoGatewayClient

        return DosoGatewayClient(config)


def resolve_llm_backend(name: str) -> str:
    """Resolve aliases such as kimi/offline to canonical plugin names."""
    return _BACKEND_ALIASES.get(name.lower(), name.lower())


def available_llm_backends() -> list[str]:
    """Return canonical plugin names plus public aliases accepted by config."""
    return sorted(set(_BACKEND_ALIASES) | set(list_plugins("llm_client")))


def create_llm_client(config: LLMConfig) -> LLMClientBase:
    """Create llm client."""
    backend = resolve_llm_backend(config.backend)
    try:
        provider = get("llm_client", backend)
        return provider.create(config)
    except KeyError:
        raise ValueError(f"Unknown LLM backend: '{config.backend}'. Supported: {available_llm_backends()}") from None

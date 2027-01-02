"""LLM backend Module."""

from __future__ import annotations

import asyncio
import logging
import os
import threading
import time
from dataclasses import dataclass
from typing import Any

from runtime.backend_status import BackendStatus
from runtime.module import Module
from runtime.registry import register
from runtime.stream import In, Out

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Request / Response types
# ---------------------------------------------------------------------------


@dataclass
class LLMRequest:
    """L L M Request."""

    messages: list  # OpenAI format: [{"role": "system", "content": "..."}]
    request_id: str = ""  # caller-assigned ID for routing responses
    temperature: float = 0.2
    caller: str = ""  # which module sent this
    reasoning_effort: str = ""

    @staticmethod
    def simple(prompt: str, system: str = "", request_id: str = "", caller: str = ""):
        """Convenience: single user prompt."""
        msgs = []
        if system:
            msgs.append({"role": "system", "content": system})
        msgs.append({"role": "user", "content": prompt})
        return LLMRequest(messages=msgs, request_id=request_id, caller=caller)


@dataclass
class LLMResponse:
    """L L M Response."""

    text: str
    request_id: str = ""
    model: str = ""
    latency_ms: float = 0.0
    error: str = ""  # non-empty if failed

    @property
    def ok(self) -> bool:
        return not self.error


# ---------------------------------------------------------------------------
# LLMModule
# ---------------------------------------------------------------------------


@register("llm", "pluggable", description="Pluggable LLM backend module")
class LLMModule(Module, layer=4):
    """Pluggable LLM Module - async chat via In/Out ports.

    In:  request  (LLMRequest)   - prompt from any module
    Out: response (LLMResponse)  - LLM reply routed back

    The async event loop runs in a background thread so LLM calls
    don't block the Module system's synchronous callback chain.
    """

    request: In[LLMRequest]
    response: Out[LLMResponse]

    def __init__(
        self,
        backend: str = "kimi",
        model: str = "",
        api_key_env: str = "",
        timeout_sec: float = 10.0,
        temperature: float = 0.2,
        base_url: str = "",
        **kw,
    ):
        super().__init__(**kw)
        self._backend_status = BackendStatus.configured_as(backend)
        self._backend_name = backend
        self._canonical_backend_name = backend
        self._model = model
        self._api_key_env = api_key_env
        self._timeout_sec = timeout_sec
        self._temperature = temperature
        self._base_url = base_url
        self._client = None
        self._loop: asyncio.AbstractEventLoop | None = None
        self._loop_thread: threading.Thread | None = None
        self._call_count = 0
        self._total_latency_ms = 0.0
        self._error_count = 0
        self._prompt_tokens = 0
        self._completion_tokens = 0
        self._backend_lock = threading.RLock()
        self._in_flight = 0

        self._cb_threshold: int = kw.get("circuit_breaker_threshold", 5)
        self._cb_cooldown: float = kw.get("circuit_breaker_cooldown", 60.0)
        self._consecutive_failures: int = 0
        self._circuit_open_until: float = 0.0  # time.time() when circuit re-closes

    def setup(self) -> None:
        """Create LLM client and start async event loop."""
        from decision.llm.client import resolve_llm_backend

        self._client = self._create_client()
        self._canonical_backend_name = resolve_llm_backend(self._backend_name)
        self.request.subscribe(self._on_request)

        # Start async loop in background thread for non-blocking LLM calls
        self._loop = asyncio.new_event_loop()
        self._loop_thread = threading.Thread(
            target=self._loop.run_forever, daemon=True, name=f"llm-{self._backend_name}"
        )
        self._loop_thread.start()
        logger.info("LLMModule: backend='%s' model='%s'", self._backend_name, self._resolved_model)

    @property
    def client(self):
        """Return the initialized client for same-layer multimodal helpers."""
        return self._client

    @property
    def _resolved_model(self) -> str:
        return getattr(getattr(self._client, "config", None), "model", "") or self._model

    def _create_client(self):
        """Factory: instantiate the selected LLM backend."""
        return self._create_client_for(
            self._backend_name,
            model=self._model,
            api_key_env=self._api_key_env,
            timeout_sec=self._timeout_sec,
            temperature=self._temperature,
            base_url=self._base_url,
        )

    def _create_client_for(
        self,
        backend: str,
        *,
        model: str = "",
        api_key_env: str = "",
        timeout_sec: float | None = None,
        temperature: float | None = None,
        base_url: str = "",
    ):
        """Instantiate an LLM backend without mutating active state."""
        from decision.llm.client import LLMConfig, create_llm_client, resolve_llm_backend

        # Resolve defaults per backend
        defaults = {
            "doso_gateway": {"model": "nav_plan", "api_key_env": ""},
            "moonshot": {"api_key_env": "MOONSHOT_API_KEY"},
            "gemini": {"model": "gemini-2.5-flash", "api_key_env": "GEMINI_API_KEY"},
            "openai": {"model": "gpt-4o-mini", "api_key_env": "OPENAI_API_KEY"},
            "claude": {"model": "claude-3-5-sonnet-20241022", "api_key_env": "ANTHROPIC_API_KEY"},
            "qwen": {"model": "qwen3.8-flash", "api_key_env": "DASHSCOPE_API_KEY"},
            "mock": {"model": "mock", "api_key_env": ""},
        }
        if backend == "auto" and os.environ.get("DOSO_VOICE_GATEWAY_URL", "").strip():
            backend = "doso_gateway"
        canonical = resolve_llm_backend(backend)
        d = defaults.get(backend, defaults.get(canonical, {}))

        config = LLMConfig(
            backend=backend,
            model=model or d.get("model", ""),
            api_key_env=api_key_env or d.get("api_key_env", ""),
            timeout_sec=timeout_sec if timeout_sec is not None else self._timeout_sec,
            temperature=temperature if temperature is not None else self._temperature,
            base_url=base_url or d.get("base_url", ""),
        )
        return create_llm_client(config)

    def _on_request(self, req: LLMRequest):
        """Dispatch LLM call to async loop, publish response when done."""
        if self._client is None or self._loop is None:
            self.response.publish(LLMResponse(text="", request_id=req.request_id, error="LLM client not initialized"))
            return

        now = time.time()
        if self._consecutive_failures >= self._cb_threshold:
            if now < self._circuit_open_until:
                self.response.publish(
                    LLMResponse(
                        text="",
                        request_id=req.request_id,
                        model=self._resolved_model,
                        error=f"Circuit breaker open ({self._consecutive_failures} "
                        f"consecutive failures, retry in "
                        f"{self._circuit_open_until - now:.0f}s)",
                    )
                )
                return

            logger.info("LLMModule: circuit half-open, probing backend")

        with self._backend_lock:
            self._in_flight += 1
        started_at = time.monotonic()
        future = asyncio.run_coroutine_threadsafe(self._async_chat(req), self._loop)
        # Non-blocking: response published from async callback
        future.add_done_callback(lambda f: self._handle_result(f, req, started_at))

    def _is_transient_error(self, error: Exception) -> bool:
        """Transient errors should count toward circuit breaker but with lower weight."""
        if isinstance(error, (asyncio.TimeoutError, TimeoutError, ConnectionError)):
            return True
        msg = str(error).lower()
        transient_patterns = (
            "timeout",
            "timed out",
            "429",
            "rate limit",
            "connection",
            "temporary",
            "unavailable",
            "500",
            "502",
            "503",
            "504",
        )
        return any(p in msg for p in transient_patterns)

    async def chat_with_tools(
        self,
        messages: list[dict],
        tools: list[dict],
        *,
        temperature: float | None = None,
        reasoning_effort: str = "",
        thinking_mode: str = "",
        timeout_sec: float | None = None,
    ) -> dict[str, Any]:
        """Thread-safe multimodal tool call routed through circuit breaker and in-flight tracking."""
        from decision.llm.client import LLMError

        with self._backend_lock:
            client = self._client
            if client is None:
                raise LLMError("LLM client not initialized")
            now = time.time()
            if self._consecutive_failures >= self._cb_threshold and now < self._circuit_open_until:
                raise LLMError(
                    f"Circuit breaker open ({self._consecutive_failures} consecutive failures)"
                )
            self._in_flight += 1

        started_at = time.monotonic()
        eff_timeout = float(timeout_sec) if timeout_sec is not None else max(15.0, float(self._timeout_sec))
        try:
            coro = client.chat_with_tools(
                messages,
                tools,
                temperature=temperature,
                reasoning_effort=reasoning_effort,
                thinking_mode=thinking_mode,
            )
            reply = await asyncio.wait_for(coro, timeout=eff_timeout)
            latency_ms = (time.monotonic() - started_at) * 1000.0
            usage = getattr(client, "last_usage", None) or {}
            with self._backend_lock:
                self._call_count += 1
                self._total_latency_ms += latency_ms
                self._prompt_tokens += int(usage.get("prompt_tokens", 0) or 0)
                self._completion_tokens += int(usage.get("completion_tokens", 0) or 0)
                self._consecutive_failures = 0
                self._circuit_open_until = 0.0
            return reply
        except Exception as exc:
            with self._backend_lock:
                self._error_count += 1
                if self._is_transient_error(exc):
                    self._consecutive_failures += 1
                else:
                    self._consecutive_failures = self._cb_threshold
                if self._consecutive_failures >= self._cb_threshold:
                    self._circuit_open_until = time.time() + self._cb_cooldown
            raise
        finally:
            with self._backend_lock:
                self._in_flight = max(0, self._in_flight - 1)

    def telemetry_snapshot(self) -> dict[str, Any]:
        with self._backend_lock:
            avg_ms = self._total_latency_ms / self._call_count if self._call_count > 0 else 0.0
            circuit_state = "closed"
            if self._consecutive_failures >= self._cb_threshold:
                circuit_state = "half-open" if time.time() >= self._circuit_open_until else "open"
            fallback_count = int(getattr(self._client, "fallback_count", 0) or 0)
            return {
                **self._backend_status.as_health_fields(),
                "canonical_backend": self._canonical_backend_name,
                "model": self._resolved_model,
                "calls": self._call_count,
                "errors": self._error_count,
                "avg_ms": round(avg_ms, 1),
                "prompt_tokens": self._prompt_tokens,
                "completion_tokens": self._completion_tokens,
                "fallback_count": fallback_count,
                "circuit_breaker": circuit_state,
                "consecutive_failures": self._consecutive_failures,
            }

    async def _async_chat(self, req: LLMRequest) -> str:
        """Run the actual LLM call with enforced timeout."""
        if req.reasoning_effort and getattr(self._client, "supports_reasoning_effort", False):
            coro = self._client.chat(
                req.messages,
                temperature=req.temperature,
                reasoning_effort=req.reasoning_effort,
            )
        else:
            coro = self._client.chat(req.messages, temperature=req.temperature)
        return await asyncio.wait_for(coro, timeout=self._timeout_sec)

    def _handle_result(self, future, req: LLMRequest, started_at: float):
        """Callback when async LLM call completes."""
        latency_ms = (time.monotonic() - started_at) * 1000
        try:
            if future.cancelled():
                return
            text = future.result()
            self._call_count += 1
            self._total_latency_ms += latency_ms

            if self._consecutive_failures > 0:
                logger.info("LLMModule: backend recovered after %d failures", self._consecutive_failures)
            self._consecutive_failures = 0
            self._circuit_open_until = 0.0
            self.response.publish(
                LLMResponse(
                    text=text,
                    request_id=req.request_id,
                    model=self._resolved_model,
                    latency_ms=latency_ms,
                )
            )
        except Exception as e:
            error = str(e) or type(e).__name__
            self._error_count += 1
            if self._is_transient_error(e):
                self._consecutive_failures += 1
            else:
                # Permanent errors (401, 403, bad model) open circuit immediately
                self._consecutive_failures = self._cb_threshold
            # Open circuit after threshold consecutive failures
            if self._consecutive_failures >= self._cb_threshold:
                self._circuit_open_until = time.time() + self._cb_cooldown
                logger.warning(
                    "LLMModule: circuit breaker OPEN after %d consecutive failures (cooldown %.0fs)",
                    self._consecutive_failures,
                    self._cb_cooldown,
                )
            logger.error("LLMModule: call failed (%d/%d): %s", self._consecutive_failures, self._cb_threshold, error)
            self.response.publish(
                LLMResponse(
                    text="",
                    request_id=req.request_id,
                    model=self._resolved_model,
                    latency_ms=latency_ms,
                    error=error,
                )
            )
        finally:
            with self._backend_lock:
                self._in_flight = max(0, self._in_flight - 1)

    def stop(self):
        """Shutdown async loop and client."""
        loop = self._loop
        self._loop = None
        if loop is not None:
            try:
                asyncio.run_coroutine_threadsafe(self._shutdown_client(), loop).result(timeout=3.0)
            except Exception:
                logger.exception("LLMModule: client shutdown did not finish cleanly")
            loop.call_soon_threadsafe(loop.stop)
        if self._loop_thread:
            self._loop_thread.join(timeout=3.0)
        if loop is not None:
            try:
                loop.close()
            except RuntimeError:
                pass
        self._loop_thread = None
        self._client = None
        super().stop()

    async def _shutdown_client(self):
        pending = [task for task in asyncio.all_tasks() if task is not asyncio.current_task()]
        for task in pending:
            task.cancel()
        if pending:
            await asyncio.gather(*pending, return_exceptions=True)
        if self._client is not None:
            await self._client.close()

    def reconfigure_backend(
        self,
        category: str,
        backend: str,
        **config: Any,
    ) -> dict[str, Any]:
        if category not in {"llm", "llm_client"}:
            return super().reconfigure_backend(category, backend, **config)

        from decision.llm.client import available_llm_backends, resolve_llm_backend

        available = available_llm_backends()
        if backend not in available:
            return {
                "ok": False,
                "category": "llm",
                "requested_backend": backend,
                "reason": "unknown_backend",
                "available": available,
            }

        with self._backend_lock:
            if self._in_flight > 0:
                return {
                    "ok": False,
                    "category": "llm",
                    "requested_backend": backend,
                    "reason": "backend_reconfigure_in_flight",
                    "in_flight": self._in_flight,
                }
            previous_backend = self._backend_name
            previous_client = self._client
            previous_status = self._backend_status
            same_provider = resolve_llm_backend(backend) == resolve_llm_backend(previous_backend)
            model = str(config.get("model", self._model if same_provider else "") or "")
            api_key_env = str(config.get("api_key_env", self._api_key_env if same_provider else "") or "")
            base_url = str(config.get("base_url", self._base_url if same_provider else "") or "")
            timeout_sec = float(config.get("timeout_sec", self._timeout_sec))
            temperature = float(config.get("temperature", self._temperature))
            try:
                client = self._create_client_for(
                    backend,
                    model=model,
                    api_key_env=api_key_env,
                    timeout_sec=timeout_sec,
                    temperature=temperature,
                    base_url=base_url,
                )
            except ValueError:
                return {
                    "ok": False,
                    "category": "llm",
                    "requested_backend": backend,
                    "reason": "unknown_backend",
                    "available": available_llm_backends(),
                }
            except Exception as exc:
                self._client = previous_client
                self._backend_status = previous_status
                return {
                    "ok": False,
                    "category": "llm",
                    "requested_backend": backend,
                    "reason": "backend_reconfigure_failed",
                    "error": str(exc),
                }

            self._backend_name = backend
            self._canonical_backend_name = resolve_llm_backend(backend)
            self._model = model
            self._api_key_env = api_key_env
            self._base_url = base_url
            self._timeout_sec = timeout_sec
            self._temperature = temperature
            self._client = client
            if previous_client is not None and self._loop is not None:
                try:
                    asyncio.run_coroutine_threadsafe(previous_client.close(), self._loop).result(timeout=3.0)
                except Exception:
                    logger.exception("LLMModule: previous backend client did not close cleanly")
            self._backend_status = BackendStatus.configured_as(backend)
            self._backend_status.use(backend, degraded=False)
            self._consecutive_failures = 0
            self._circuit_open_until = 0.0
            return {
                "ok": True,
                "category": "llm",
                "previous_backend": previous_backend,
                "backend": backend,
                "degraded": False,
            }

    def health(self) -> dict[str, Any]:
        info = super().port_summary()
        info["llm"] = self.telemetry_snapshot()
        return info

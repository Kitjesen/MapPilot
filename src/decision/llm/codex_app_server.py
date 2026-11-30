"""Codex App Server client used by the LingTu Codex provider.

Codex owns authentication and CODEX_HOME. LingTu owns the provider boundary,
conversation persistence, and the robot permission boundary.
"""

from __future__ import annotations

import base64
import inspect
import json
import os
import queue
import shutil
import subprocess
import tempfile
import threading
import time
from collections.abc import Callable, Iterable
from pathlib import Path

from decision.llm.client import LLMError


class _TurnStartFailed(LLMError):
    """Raised when turn/start fails before the server accepts the turn."""


class CodexAppServer:
    _MAX_THREADS = 64
    _STATUS_CACHE_TTL_S = 15.0

    def __init__(self, command: str | None = None, codex_home: str | None = None):
        self.command = command or os.environ.get("CODEX_BIN") or shutil.which("codex") or "codex"
        self.codex_home = codex_home or os.environ.get("CODEX_HOME", "")
        self._process: subprocess.Popen[str] | None = None
        self._reader: threading.Thread | None = None
        self._messages: queue.Queue[dict] = queue.Queue()
        self._write_lock = threading.Lock()
        self._rpc_lock = threading.RLock()
        self._turn_lock = threading.Lock()
        self._status_lock = threading.Lock()
        self._turn_active = False
        self._warming = False
        self._last_account_status: dict | None = None
        self._last_status_at = 0.0
        self._threads: dict[str, str] = {}
        self._thread_contexts: dict[str, tuple[str, str, str]] = {}
        self._next_id = 0
        self._initialized = False
        self._login: dict | None = None

    def _cache_status(self, status: dict) -> None:
        with self._status_lock:
            self._last_account_status = {key: value for key, value in status.items() if key != "busy"}
            self._last_status_at = time.monotonic()

    def _remember_thread(self, conversation_id: str, thread_id: str, context: tuple[str, str, str]) -> None:
        self._threads.pop(conversation_id, None)
        self._threads[conversation_id] = thread_id
        self._thread_contexts[conversation_id] = context
        while len(self._threads) > self._MAX_THREADS:
            oldest = next(iter(self._threads))
            self._threads.pop(oldest, None)
            self._thread_contexts.pop(oldest, None)

    def _drop_thread(self, conversation_id: str | None) -> None:
        if conversation_id:
            self._threads.pop(conversation_id, None)
            self._thread_contexts.pop(conversation_id, None)

    def _clear_threads(self) -> None:
        self._threads.clear()
        self._thread_contexts.clear()

    @staticmethod
    def _latest_user_messages(messages: list[dict]) -> list[dict]:
        for index in range(len(messages) - 1, -1, -1):
            if messages[index].get("role") == "user":
                return messages[index:]
        return messages[-1:] if messages else []

    def _start(self) -> None:
        if self._process is not None and self._process.poll() is None:
            return
        self._clear_threads()
        env = os.environ.copy()
        if self.codex_home:
            env["CODEX_HOME"] = self.codex_home
        try:
            self._process = subprocess.Popen(
                [self.command, "app-server", "--stdio"],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
                bufsize=1,
                env=env,
            )
        except OSError as exc:
            raise LLMError(f"无法启动 Codex App Server：{exc}") from exc
        self._messages = queue.Queue()
        self._initialized = False
        self._reader = threading.Thread(target=self._read_output, name="codex-app-server", daemon=True)
        self._reader.start()
        self._request("initialize", {
            "clientInfo": {"name": "lingtu", "title": "LingTu", "version": "0.0.1"},
            "capabilities": {"experimentalApi": True, "optOutNotificationMethods": None},
        }, timeout=8.0)
        self._notify("initialized", {})
        self._initialized = True

    def _record_login_completed(self, params: dict) -> None:
        login_id = params.get("loginId")
        success = params.get("success") is True
        raw_error = params.get("error")
        error_msg = str(raw_error).strip() if isinstance(raw_error, str) and raw_error.strip() else ""
        with self._status_lock:
            login = self._login
            if not login or login.get("state") != "pending":
                return
            if isinstance(login_id, str) and login_id and login.get("id") != login_id:
                return
            if success:
                login["state"] = "approved"
                login.pop("error", None)
            else:
                login["state"] = "failed"
                login["error"] = error_msg or "授权未完成，请重新登录。"

    def _public_login(self, login: dict) -> dict:
        public = {
            key: login[key]
            for key in ("id", "state", "auth_url", "verification_url", "expires_at", "interval")
            if key in login
        }
        if login.get("error"):
            public["error"] = str(login["error"])
        return public

    def _read_output(self) -> None:
        process = self._process
        if process is None or process.stdout is None:
            return
        try:
            for line in process.stdout:
                try:
                    value = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if isinstance(value, dict):
                    if value.get("method") == "account/login/completed":
                        self._record_login_completed(value.get("params") or {})
                        continue
                    self._messages.put(value)
        finally:
            self._messages.put({"_eof": True})

    def _write(self, value: dict) -> None:
        process = self._process
        if process is None or process.stdin is None or process.poll() is not None:
            raise LLMError("Codex App Server 已退出。")
        with self._write_lock:
            process.stdin.write(json.dumps(value, ensure_ascii=False) + "\n")
            process.stdin.flush()

    def _notify(self, method: str, params: dict) -> None:
        self._write({"jsonrpc": "2.0", "method": method, "params": params})

    def _respond(self, request_id, result: dict | None = None, error: dict | None = None) -> None:
        message = {"jsonrpc": "2.0", "id": request_id}
        message["error" if error is not None else "result"] = error if error is not None else (result or {})
        self._write(message)

    @staticmethod
    def _accepts_stop(fn: Callable[..., object]) -> bool:
        try:
            params = inspect.signature(fn).parameters
        except (TypeError, ValueError):
            return False
        return "stop" in params or any(
            param.kind is inspect.Parameter.VAR_KEYWORD for param in params.values()
        )

    def _handle_server_request(
        self,
        message: dict,
        approval_handler: Callable[[dict], str] | None = None,
        stop: threading.Event | None = None,
    ) -> None:
        method = message.get("method")
        request_id = message.get("id")
        if request_id is None:
            return
        if method in {"item/commandExecution/requestApproval", "item/fileChange/requestApproval",
                      "item/permissions/requestApproval"}:
            decision = "decline"
            if stop is not None and stop.is_set():
                decision = "decline"
            elif approval_handler is not None:
                try:
                    if stop is not None and self._accepts_stop(approval_handler):
                        decision = approval_handler(message, stop=stop)
                    else:
                        decision = approval_handler(message)
                except Exception:
                    decision = "decline"
            if stop is not None and stop.is_set():
                decision = "decline"
            self._respond(request_id, {"decision": decision})
            return
        self._respond(request_id, error={"code": -32601, "message": "LingTu does not expose this App Server request"})

    def _take(self, timeout: float = 30.0, approval_handler: Callable[[dict], str] | None = None,
              stop: threading.Event | None = None) -> dict:
        deadline = time.monotonic() + timeout
        while True:
            if stop is not None and stop.is_set():
                raise LLMError("Codex turn 已取消。")
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise LLMError("Codex App Server 请求超时。")
            try:
                message = self._messages.get(timeout=min(remaining, 0.1) if stop is not None else remaining)
            except queue.Empty:
                continue
            if message.get("_eof"):
                raise LLMError("Codex App Server 提前退出。")
            if message.get("method") and message.get("id") is not None:
                if message["method"] == "item/tool/call" and stop is not None:
                    return message
                self._handle_server_request(message, approval_handler, stop)
                continue
            return message

    def _request(self, method: str, params: dict, timeout: float = 30.0) -> dict:
        with self._rpc_lock:
            self._next_id += 1
            request_id = self._next_id
            self._write({"jsonrpc": "2.0", "id": request_id, "method": method, "params": params})
            deadline = time.monotonic() + timeout
            while True:
                message = self._take(max(0.1, deadline - time.monotonic()))
                if message.get("id") != request_id:
                    continue
                if "error" in message:
                    raise LLMError(str(message["error"].get("message", f"Codex 请求失败：{method}")))
                return message.get("result") or {}

    def _account(self) -> dict:
        self._start()
        return self._request("account/read", {}, timeout=5.0)

    @staticmethod
    def _account_connected(result: dict) -> bool:
        return isinstance(result.get("account"), dict) and bool(result["account"].get("type"))

    def warm(self) -> None:
        """Start a non-blocking background probe when the Codex CLI binary exists."""
        if not (shutil.which(self.command) or os.path.isfile(self.command)):
            return
        with self._status_lock:
            if self._warming or self._last_account_status is not None:
                return
            self._warming = True

        def _probe() -> None:
            try:
                self.status(refresh=True)
            except Exception:
                pass
            finally:
                with self._status_lock:
                    self._warming = False

        threading.Thread(target=_probe, name="codex-status-warm", daemon=True).start()

    def status(self, *, refresh: bool = False) -> dict:
        with self._status_lock:
            if self._turn_active:
                cached = dict(self._last_account_status or {
                    "provider": "codex",
                    "connected": True,
                    "inference_verified": False,
                    "auth_mode": "app_server",
                    "codex_home": self.codex_home or None,
                })
                cached["busy"] = True
                return cached
            if (
                not refresh
                and self._last_account_status is not None
                and (time.monotonic() - self._last_status_at) < self._STATUS_CACHE_TTL_S
            ):
                return dict(self._last_account_status)
            if not refresh and self._warming:
                return {
                    "provider": "codex",
                    "connected": False,
                    "inference_verified": False,
                    "auth_mode": "app_server",
                    "codex_home": self.codex_home or None,
                    "busy": True,
                }
        if not self._rpc_lock.acquire(blocking=False):
            with self._status_lock:
                cached = dict(self._last_account_status or {
                    "provider": "codex",
                    "connected": False,
                    "inference_verified": False,
                    "auth_mode": "app_server",
                    "codex_home": self.codex_home or None,
                })
                cached["busy"] = True
                return cached
        try:
            try:
                result = self._account()
            except LLMError as exc:
                status = {"provider": "codex", "connected": False, "available": False,
                          "inference_verified": False, "auth_mode": "app_server",
                          "reason": "codex_unavailable", "error": str(exc)}
                self._cache_status(status)
                return status
            status = {"provider": "codex", "connected": self._account_connected(result),
                      "inference_verified": False, "auth_mode": "app_server",
                      "codex_home": result.get("codexHome") or self.codex_home or None}
            self._cache_status(status)
            return status
        finally:
            self._rpc_lock.release()

    def start_login(self) -> dict:
        with self._rpc_lock:
            self._start()
            had_existing = False
            try:
                had_existing = self._account_connected(self._account())
            except LLMError:
                had_existing = False
            result = self._request("account/login/start", {"type": "chatgpt"})
            login_id = result.get("loginId")
            auth_url = result.get("authUrl")
            if not isinstance(login_id, str) or not isinstance(auth_url, str):
                raise LLMError("Codex App Server 没有返回有效登录地址。")
            login = {
                "id": login_id,
                "state": "pending",
                "auth_url": auth_url,
                "verification_url": auth_url,
                "expires_at": time.time() + 900,
                "interval": 5,
                "had_existing_account": had_existing,
            }
            with self._status_lock:
                self._login = login
                return self._public_login(login)

    def poll_login(self, login_id: str) -> dict:
        with self._rpc_lock:
            with self._status_lock:
                login = self._login
                if not login or login["id"] != login_id:
                    raise ValueError("login_not_found")
                state = login["state"]
                had_existing = bool(login.get("had_existing_account"))
                if state == "pending" and time.time() >= login["expires_at"]:
                    login["state"] = "expired"
                    return self._public_login(login)
                if state != "pending":
                    public = self._public_login(login)
                else:
                    public = None
            if public is not None:
                if public["state"] == "approved":
                    try:
                        account = self._account()
                        self._cache_status({
                            "provider": "codex",
                            "connected": self._account_connected(account),
                            "inference_verified": False,
                            "auth_mode": "app_server",
                            "codex_home": account.get("codexHome") or self.codex_home or None,
                        })
                    except LLMError:
                        pass
                return public
            if not had_existing:
                account = self._account()
                if self._account_connected(account):
                    with self._status_lock:
                        if self._login and self._login["id"] == login_id and self._login["state"] == "pending":
                            self._login["state"] = "approved"
                    self._cache_status({
                        "provider": "codex",
                        "connected": True,
                        "inference_verified": False,
                        "auth_mode": "app_server",
                        "codex_home": account.get("codexHome") or self.codex_home or None,
                    })
            with self._status_lock:
                return self._public_login(self._login)

    def cancel_login(self, login_id: str) -> dict:
        with self._rpc_lock:
            with self._status_lock:
                if not self._login or self._login["id"] != login_id:
                    raise ValueError("login_not_found")
                is_pending = self._login["state"] == "pending"
            if is_pending:
                self._request("account/login/cancel", {"loginId": login_id})
                with self._status_lock:
                    if self._login and self._login["id"] == login_id and self._login["state"] == "pending":
                        self._login["state"] = "cancelled"
            with self._status_lock:
                return self._public_login(self._login)

    def disconnect(self) -> dict:
        with self._rpc_lock:
            self._start()
            self._request("account/logout", {})
            self._login = None
            self._clear_threads()
            result = {"provider": "codex", "connected": False, "inference_verified": False,
                      "auth_mode": "app_server", "codex_home": self.codex_home or None}
            self._cache_status(result)
            return result

    @staticmethod
    def _input(messages: Iterable[dict]) -> tuple[list[dict], list[str]]:
        inputs: list[dict] = []
        temporary: list[str] = []
        for message in messages:
            if message.get("type") == "function_call":
                inputs.append({"type": "text", "text":
                    f"assistant tool {message['name']} ({message['call_id']}): {message['arguments']}"})
                continue
            if message.get("type") == "function_call_output":
                output = message["output"]
                content = output if isinstance(output, list) else [{"type": "text", "text": str(output)}]
                message = {"role": f"tool {message['call_id']}", "content": [
                    {"type": "input_image", "image_url": part["image_url"]}
                    if part.get("type") == "image" else part for part in content]}
            content = message.get("content", "")
            if not isinstance(content, list):
                if content:
                    inputs.append({"type": "text", "text": f"{message.get('role', 'user')}: {content}"})
                continue
            text_parts = [str(part.get("text", "")) for part in content
                          if isinstance(part, dict) and part.get("type") in {"input_text", "text"}]
            if text_parts:
                inputs.append({"type": "text", "text": f"{message.get('role', 'user')}: {' '.join(text_parts)}"})
            for part in content:
                if not isinstance(part, dict) or part.get("type") != "input_image":
                    continue
                url = part.get("image_url")
                if not isinstance(url, str) or "," not in url or not url.startswith("data:"):
                    continue
                header, encoded = url.split(",", 1)
                suffix = ".jpg" if "jpeg" in header or "jpg" in header else ".png"
                path = tempfile.NamedTemporaryFile(prefix="lingtu-codex-", suffix=suffix, delete=False).name
                Path(path).write_bytes(base64.b64decode(encoded))
                temporary.append(path)
                inputs.append({"type": "localImage", "path": path})
        return inputs or [{"type": "text", "text": "user: "}], temporary

    def _run_turn(self, thread_id: str, messages: list[dict], *,
                  approval_policy: str, reasoning: str, sandbox: str,
                  registered: set[str],
                  on_event: Callable[[dict], None] | None,
                  approval_handler: Callable[[dict], str] | None,
                  invoke_tool: Callable[[str, dict, str], dict] | None,
                  stop: threading.Event,
                  reusing: bool) -> str:
        self._next_id += 1
        request_id = self._next_id
        inputs, temporary = self._input(messages)
        self._write({"jsonrpc": "2.0", "id": request_id, "method": "turn/start", "params": {
            "threadId": thread_id, "input": inputs, "approvalPolicy": approval_policy,
            "effort": "medium" if reasoning == "default" else reasoning,
            "sandbox": sandbox,
        }})
        started = False
        completed = False
        turn_id = None
        results: dict[str, tuple[str, dict, dict]] = {}
        chunks: list[str] = []
        try:
            while True:
                try:
                    message = self._take(120.0, approval_handler, stop)
                except LLMError as exc:
                    if reusing and not started and not stop.is_set():
                        raise _TurnStartFailed(str(exc)) from exc
                    raise
                if message.get("id") == request_id and not message.get("method"):
                    if "error" in message:
                        raise _TurnStartFailed(str(message["error"].get("message", "Codex turn 启动失败")))
                    started = True
                    turn_id = ((message.get("result") or {}).get("turn") or {}).get("id")
                    continue
                method = message.get("method")
                params = message.get("params") or {}
                if method == "item/tool/call":
                    name, arguments, call_id = params.get("tool"), params.get("arguments"), params.get("callId")
                    try:
                        if params.get("threadId") != thread_id or name not in registered or invoke_tool is None:
                            raise ValueError("Tool is not registered for this conversation turn")
                        if not isinstance(arguments, dict) or not isinstance(call_id, str) or not call_id:
                            raise ValueError("Invalid dynamic tool call")
                        if call_id in results:
                            old_name, old_arguments, response = results[call_id]
                            if name != old_name or arguments != old_arguments:
                                raise ValueError("Conflicting dynamic tool call ID")
                        else:
                            try:
                                response = invoke_tool(name, arguments, call_id)
                            except Exception as exc:
                                response = {"success": False, "contentItems": [{"type": "inputText", "text": str(exc)}]}
                            results[call_id] = (name, arguments, response)
                    except Exception as exc:
                        response = {"success": False, "contentItems": [{"type": "inputText", "text": str(exc)}]}
                    self._respond(message["id"], response)
                elif method == "item/agentMessage/delta" and params.get("threadId", thread_id) == thread_id:
                    delta = params.get("delta")
                    if isinstance(delta, str):
                        chunks.append(delta)
                        if on_event:
                            on_event({"type": "text_delta", "delta": delta})
                elif method == "turn/completed" and params.get("threadId") == thread_id:
                    turn = params.get("turn") or {}
                    usage = turn.get("usage")
                    if on_event and isinstance(usage, dict):
                        on_event({"type": "codex_event", "method": "turn/usage/updated",
                                  "params": {"threadId": thread_id, "usage": usage}})
                    status_value = turn.get("status")
                    status = (status_value.get("type") if isinstance(status_value, dict)
                              else status_value)
                    completed = True
                    if status not in {None, "completed"}:
                        raise LLMError(f"Codex turn 结束状态：{status}")
                    return "".join(chunks)
                elif method == "account/updated" and not started:
                    continue
                elif on_event and params.get("threadId", thread_id) == thread_id and method in {
                    "item/started", "item/completed", "turn/started", "turn/plan/updated",
                    "thread/status/changed", "mcpServer/startupStatus/updated",
                }:
                    on_event({"type": "codex_event", "method": method, "params": params})
        finally:
            if stop.is_set() or (started and not completed):
                if turn_id:
                    try:
                        self._next_id += 1
                        self._write({"jsonrpc": "2.0", "id": self._next_id, "method": "turn/interrupt",
                                     "params": {"threadId": thread_id, "turnId": turn_id}})
                    except (LLMError, OSError):
                        pass
                elif stop.is_set() and self._process is not None and self._process.poll() is None:
                    self._process.terminate()
                    self._clear_threads()
            for path in temporary:
                Path(path).unlink(missing_ok=True)

    def chat(self, messages: list[dict], *, model: str, cwd: str | None = None,
             permission_mode: str = "default",
             reasoning: str = "default",
             on_event: Callable[[dict], None] | None = None,
             approval_handler: Callable[[dict], str] | None = None,
             tools: list[dict] | None = None, instructions: str = "",
             invoke_tool: Callable[[str, dict, str], dict] | None = None,
             stop: threading.Event | None = None,
             conversation_id: str | None = None) -> str:
        with self._turn_lock:
            with self._rpc_lock:
                account = self._account()
                connected = self._account_connected(account)
                self._cache_status({
                    "provider": "codex",
                    "connected": connected,
                    "inference_verified": False,
                    "auth_mode": "app_server",
                    "codex_home": account.get("codexHome") or self.codex_home or None,
                })
                if not connected:
                    raise LLMError("请先在 Codex App Server 中登录 ChatGPT。")
                effective_cwd = cwd or str(Path.cwd())
                writable = permission_mode == "full_access"
                approval_policy = "never" if writable else "on-request"
                sandbox = "workspace-write" if permission_mode != "read_only" else "read-only"
                registered = {tool["name"] for tool in tools or []}
                stop = stop or threading.Event()
                context = (model, effective_cwd, permission_mode)

                with self._status_lock:
                    self._turn_active = True
                try:
                    reused_id = (
                        self._threads.get(conversation_id)
                        if conversation_id and self._thread_contexts.get(conversation_id) == context
                        else None
                    )
                    attempts = [(reused_id, True), (None, False)] if reused_id else [(None, False)]
                    for existing_id, reusing in attempts:
                        if existing_id is not None:
                            thread_id = existing_id
                            turn_messages = self._latest_user_messages(messages)
                        else:
                            if self._process is not None and self._process.poll() is not None:
                                self._start()
                            thread = self._request("thread/start", {
                                "cwd": effective_cwd, "model": model,
                                "approvalPolicy": approval_policy, "sandbox": sandbox,
                                "ephemeral": conversation_id is None, "threadSource": "lingtu",
                                "baseInstructions": instructions or None,
                                "dynamicTools": [{"type": "function", "name": tool["name"],
                                                  "description": tool.get("description", ""),
                                                  "inputSchema": tool.get("parameters", {"type": "object"})}
                                                 for tool in tools or []],
                            })
                            thread_id = (thread.get("thread") or {}).get("id")
                            if not isinstance(thread_id, str) or not thread_id:
                                raise LLMError("Codex App Server 没有返回 thread ID。")
                            turn_messages = messages
                        try:
                            reply = self._run_turn(
                                thread_id, turn_messages, approval_policy=approval_policy,
                                reasoning=reasoning, sandbox=sandbox, registered=registered,
                                on_event=on_event, approval_handler=approval_handler,
                                invoke_tool=invoke_tool, stop=stop, reusing=reusing,
                            )
                        except _TurnStartFailed:
                            self._drop_thread(conversation_id)
                            if reusing:
                                continue
                            raise
                        except Exception:
                            self._drop_thread(conversation_id)
                            raise
                        if conversation_id:
                            self._remember_thread(conversation_id, thread_id, context)
                        return reply
                    raise LLMError("Codex turn 启动失败")
                finally:
                    with self._status_lock:
                        self._turn_active = False

    def close(self) -> None:
        with self._rpc_lock:
            process = self._process
            self._process = None
            self._initialized = False
            self._clear_threads()
            with self._status_lock:
                self._last_account_status = None
                self._last_status_at = 0.0
            if process is None or process.poll() is not None:
                return
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3)


app_server = CodexAppServer()

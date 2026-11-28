from decision.llm.codex_app_server import CodexAppServer


def test_missing_cli_is_an_unavailable_connection(tmp_path):
    server = CodexAppServer(command=str(tmp_path / "missing-codex"))
    status = server.status()
    assert status["connected"] is False and status["available"] is False
    assert status["reason"] == "codex_unavailable"
    assert status["auth_mode"] == "app_server" and status["inference_verified"] is False


def test_chat_accepts_string_turn_status(monkeypatch):
    server = CodexAppServer(command="unused")
    observed = []
    events = iter([
        {"id": 1, "result": {"turn": {"status": "inProgress"}}},
        {"method": "item/agentMessage/delta", "params": {"delta": "ok"}},
        {"method": "turn/completed", "params": {
            "threadId": "thread-1", "turn": {"status": "completed", "usage": {"inputTokens": 3}}}},
    ])
    monkeypatch.setattr(server, "_account", lambda: {"account": {"type": "chatgpt"}})
    monkeypatch.setattr(server, "_request", lambda method, params: {
        "thread": {"id": "thread-1"}})
    monkeypatch.setattr(server, "_write", lambda message: None)
    monkeypatch.setattr(server, "_take", lambda timeout=30.0, approval_handler=None, stop=None: next(events))

    assert server.chat([{"role": "user", "content": "hello"}], model="gpt-5.4",
                       on_event=observed.append) == "ok"
    assert observed[-1]["method"] == "turn/usage/updated"


def test_full_access_requests_workspace_write(monkeypatch):
    server = CodexAppServer(command="unused")
    requests = []
    events = iter([
        {"id": 1, "result": {"turn": {"status": "completed"}}},
        {"method": "turn/completed", "params": {
            "threadId": "thread-1", "turn": {"status": "completed"}}},
    ])
    monkeypatch.setattr(server, "_account", lambda: {"account": {"type": "chatgpt"}})

    def request(method, params):
        requests.append((method, params))
        return {"thread": {"id": "thread-1"}}

    monkeypatch.setattr(server, "_request", request)
    monkeypatch.setattr(server, "_write", lambda message: requests.append(("write", message)))
    monkeypatch.setattr(server, "_take", lambda timeout=30.0, approval_handler=None, stop=None: next(events))

    assert server.chat([{"role": "user", "content": "edit"}], model="gpt-5.4",
                       permission_mode="full_access") == ""
    thread = next(params for method, params in requests if method == "thread/start")
    turn = next(params["params"] for method, params in requests
                if method == "write" and params.get("method") == "turn/start")
    assert thread["sandbox"] == turn["sandbox"] == "workspace-write"
    assert thread["ephemeral"] is True


def test_approval_request_uses_lingtu_decision(monkeypatch):
    server = CodexAppServer(command="unused")
    replies = []
    monkeypatch.setattr(server, "_respond", lambda request_id, result=None, error=None:
                        replies.append((request_id, result, error)))

    server._handle_server_request(
        {"id": 7, "method": "item/fileChange/requestApproval", "params": {"path": "a.py"}},
        lambda request: "accept",
    )

    assert replies == [(7, {"decision": "accept"}, None)]


def test_status_returns_cached_busy_status_without_blocking_during_active_turn(monkeypatch):
    import threading
    import time

    server = CodexAppServer(command="unused")
    entered = threading.Event()
    release = threading.Event()
    events = iter([
        {"id": 1, "result": {"turn": {"status": "inProgress"}}},
        {"method": "item/agentMessage/delta", "params": {"delta": "done"}},
        {"method": "turn/completed", "params": {"threadId": "thread-1", "turn": {"status": "completed"}}},
    ])
    monkeypatch.setattr(server, "_account", lambda: {"account": {"type": "chatgpt"}, "codexHome": "/tmp/codex"})
    monkeypatch.setattr(server, "_request", lambda method, params: {"thread": {"id": "thread-1"}})
    monkeypatch.setattr(server, "_write", lambda message: None)

    def blocking_take(timeout=30.0, approval_handler=None, stop=None):
        entered.set()
        release.wait(timeout=5.0)
        return next(events)

    monkeypatch.setattr(server, "_take", blocking_take)
    result = {}

    def run_chat():
        result["reply"] = server.chat([{"role": "user", "content": "slow"}], model="gpt-5.4")

    worker = threading.Thread(target=run_chat)
    worker.start()
    try:
        assert entered.wait(timeout=2.0)
        started = time.monotonic()
        busy_status = server.status()
        elapsed = time.monotonic() - started
        assert elapsed < 0.5
        assert busy_status["connected"] is True
        assert busy_status["busy"] is True
        assert busy_status["codex_home"] == "/tmp/codex"
    finally:
        release.set()
        worker.join(timeout=5.0)
    assert result["reply"] == "done"
    idle_status = server.status()
    assert idle_status["connected"] is True
    assert "busy" not in idle_status


def test_conversation_id_reuses_thread_with_latest_user_message_and_falls_back_on_error(monkeypatch):
    server = CodexAppServer(command="unused")
    thread_starts = []
    turn_starts = []
    thread_counter = [0]
    pending_responses = []

    monkeypatch.setattr(server, "_account", lambda: {"account": {"type": "chatgpt"}})

    def request(method, params):
        assert method == "thread/start"
        thread_counter[0] += 1
        thread_starts.append(params)
        return {"thread": {"id": f"thread-{thread_counter[0]}"}}

    def write(message):
        if message.get("method") == "turn/start":
            turn_starts.append(message["params"])
            req_id = message["id"]
            tid = message["params"]["threadId"]
            if len(turn_starts) == 3:
                pending_responses.append({"id": req_id, "error": {"message": "thread expired"}})
            else:
                pending_responses.extend([
                    {"id": req_id, "result": {"turn": {"id": f"turn-{len(turn_starts)}", "status": "inProgress"}}},
                    {"method": "item/agentMessage/delta", "params": {"threadId": tid, "delta": f"reply-{len(turn_starts)}"}},
                    {"method": "turn/completed", "params": {"threadId": tid, "turn": {"status": "completed"}}},
                ])

    monkeypatch.setattr(server, "_request", request)
    monkeypatch.setattr(server, "_write", write)
    monkeypatch.setattr(server, "_take", lambda timeout=30.0, approval_handler=None, stop=None: pending_responses.pop(0))

    # Turn 1 creates a persistent (non-ephemeral) thread with full messages.
    r1 = server.chat([{"role": "user", "content": "first"}], model="gpt-5.4", conversation_id="conv-1")
    assert r1 == "reply-1"
    assert len(thread_starts) == 1 and thread_starts[0]["ephemeral"] is False
    assert server._threads["conv-1"] == "thread-1"

    # Turn 2 reuses thread-1 and sends only the newest user message.
    history = [
        {"role": "user", "content": "first"},
        {"role": "assistant", "content": "reply-1"},
        {"role": "user", "content": "second"},
    ]
    r2 = server.chat(history, model="gpt-5.4", conversation_id="conv-1")
    assert r2 == "reply-2"
    assert len(thread_starts) == 1
    assert turn_starts[1]["threadId"] == "thread-1"
    assert turn_starts[1]["input"] == [{"type": "text", "text": "user: second"}]

    # Turn 3 gets turn/start error on expired thread-1 and falls back to fresh thread-2 with full history.
    history2 = [
        *history,
        {"role": "assistant", "content": "reply-2"},
        {"role": "user", "content": "third"},
    ]
    r3 = server.chat(history2, model="gpt-5.4", conversation_id="conv-1")
    assert r3 == "reply-4"
    assert len(thread_starts) == 2
    assert turn_starts[2]["threadId"] == "thread-1"
    assert turn_starts[3]["threadId"] == "thread-2"
    assert len(turn_starts[3]["input"]) == 5
    assert server._threads["conv-1"] == "thread-2"


def test_thread_cache_is_capped_at_64_entries():
    server = CodexAppServer(command="unused")
    for idx in range(70):
        server._remember_thread(f"conv-{idx}", f"thread-{idx}", ("gpt-5.4", "/tmp", "default"))
    assert len(server._threads) == 64
    assert "conv-0" not in server._threads
    assert "conv-5" not in server._threads
    assert server._threads["conv-6"] == "thread-6"
    assert server._threads["conv-69"] == "thread-69"


def test_cwd_change_invalidates_reused_thread_for_same_conversation(monkeypatch, tmp_path):
    server = CodexAppServer(command="unused")
    thread_starts = []
    turn_starts = []
    pending_responses = []

    monkeypatch.setattr(server, "_account", lambda: {"account": {"type": "chatgpt"}})

    def request(method, params):
        assert method == "thread/start"
        thread_starts.append(params)
        return {"thread": {"id": f"thread-{len(thread_starts)}"}}

    def write(message):
        if message.get("method") == "turn/start":
            turn_starts.append(message["params"])
            req_id = message["id"]
            tid = message["params"]["threadId"]
            pending_responses.extend([
                {"id": req_id, "result": {"turn": {"id": f"turn-{len(turn_starts)}", "status": "inProgress"}}},
                {"method": "item/agentMessage/delta", "params": {"threadId": tid, "delta": f"reply-{len(turn_starts)}"}},
                {"method": "turn/completed", "params": {"threadId": tid, "turn": {"status": "completed"}}},
            ])

    monkeypatch.setattr(server, "_request", request)
    monkeypatch.setattr(server, "_write", write)
    monkeypatch.setattr(server, "_take", lambda timeout=30.0, approval_handler=None, stop=None: pending_responses.pop(0))

    ws_a = str((tmp_path / "ws-a").resolve())
    ws_b = str((tmp_path / "ws-b").resolve())
    assert server.chat([{"role": "user", "content": "first"}], model="gpt-5.4",
                       cwd=ws_a, conversation_id="conv-ws") == "reply-1"
    history = [
        {"role": "user", "content": "first"},
        {"role": "assistant", "content": "reply-1"},
        {"role": "user", "content": "second"},
    ]
    assert server.chat(history, model="gpt-5.4", cwd=ws_a, conversation_id="conv-ws") == "reply-2"
    assert len(thread_starts) == 1 and thread_starts[0]["cwd"] == ws_a
    assert turn_starts[1]["threadId"] == "thread-1"

    history2 = [*history, {"role": "assistant", "content": "reply-2"}, {"role": "user", "content": "third"}]
    assert server.chat(history2, model="gpt-5.4", cwd=ws_b, conversation_id="conv-ws") == "reply-3"
    assert len(thread_starts) == 2 and thread_starts[1]["cwd"] == ws_b
    assert turn_starts[2]["threadId"] == "thread-2"
    assert len(turn_starts[2]["input"]) == 5


def test_status_caches_result_within_ttl_and_clears_on_close(monkeypatch):
    server = CodexAppServer(command="unused")
    calls = [0]

    def account():
        calls[0] += 1
        return {"account": {"type": "chatgpt"}, "codexHome": f"/tmp/codex-{calls[0]}"}

    monkeypatch.setattr(server, "_account", account)
    first = server.status()
    second = server.status()
    assert calls[0] == 1
    assert first == second and first["codex_home"] == "/tmp/codex-1"

    refreshed = server.status(refresh=True)
    assert calls[0] == 2 and refreshed["codex_home"] == "/tmp/codex-2"

    server.close()
    after_close = server.status()
    assert calls[0] == 3 and after_close["codex_home"] == "/tmp/codex-3"


def test_warm_returns_nonblocking_status_while_probe_in_flight(monkeypatch, tmp_path):
    import threading
    import time

    fake_bin = tmp_path / "codex"
    fake_bin.write_text("", encoding="utf-8")
    server = CodexAppServer(command=str(fake_bin))
    entered = threading.Event()
    release = threading.Event()

    def slow_account():
        entered.set()
        release.wait(timeout=5.0)
        return {"account": {"type": "chatgpt"}, "codexHome": "/tmp/warm"}

    monkeypatch.setattr(server, "_account", slow_account)
    server.warm()
    assert entered.wait(timeout=2.0)
    started = time.monotonic()
    in_flight = server.status()
    assert time.monotonic() - started < 0.2
    assert in_flight["busy"] is True
    assert in_flight["connected"] is False
    release.set()
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        ready = server.status()
        if ready.get("connected") is True:
            break
        time.sleep(0.02)
    assert ready["connected"] is True
    assert ready["codex_home"] == "/tmp/warm"

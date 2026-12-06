from types import SimpleNamespace

import pytest
from pydantic import ValidationError

from gateway.schemas import ConversationMessageRequest
from gateway.services.agent.conversation_tools import workbench_tools


@pytest.mark.asyncio
async def test_live_camera_card_only_requests_a_view_not_capture_or_motion():
    tools, invoke = workbench_tools(SimpleNamespace())
    tool = next(item for item in tools if item["function"]["name"] == "view_live_camera")
    assert tool["writes"] is False
    result = await invoke("view_live_camera", {})
    assert result == {"success": True, "camera_view": {"source": "robot"}, "read_only": True}
    assert "connected" not in result and "image_data_url" not in result


@pytest.mark.asyncio
async def test_view_map_returns_named_card_without_geometry_or_activation(monkeypatch):
    calls = []
    def request(gw, command):
        calls.append(command)
        return {"success": True, "record": {"content_epoch": 12, "state": "READY", "private_path": "/private/map.pcd"}}
    monkeypatch.setattr("gateway.services.agent.conversation_tools.mapd_request", request)
    tools, invoke = workbench_tools(SimpleNamespace())
    definition = next(item for item in tools if item["function"]["name"] == "view_saved_map")
    assert definition["writes"] is False
    result = await invoke("view_saved_map", {"map_id": "hall"})
    assert result == {"success": True, "map_view": {"map_id": "hall"}, "state": "READY", "read_only": True}
    assert calls == [{"action": "get_record", "map_id": "hall"}]
    invalid = await invoke("view_saved_map", {"map_id": "../other"})
    assert invalid["success"] is False and len(calls) == 1


@pytest.mark.asyncio
async def test_list_maps_exposes_only_map_id_and_name_to_conversation(monkeypatch):
    async def fake_list(_gw):
        return {
            "maps": [{"name": "hall", "content_epoch": 12, "state": "READY", "size_mb": 4.5}],
            "count": 1,
        }

    monkeypatch.setattr("gateway.services.agent.conversation_tools.list_maps", fake_list)
    _, invoke = workbench_tools(SimpleNamespace())

    result = await invoke("list_saved_maps", {})

    assert result["maps"] == [{"name": "hall", "state": "READY", "size_mb": 4.5}]


@pytest.mark.asyncio
async def test_conversation_can_submit_complete_inspection_route(monkeypatch):
    calls = []

    async def fake_start(gw, body):
        calls.append(body)
        return {
            "schema_version": "lingtu.inspection.task.v1",
            "ok": True,
            "accepted": True,
            "action": "start",
            "task_id": "inspection-task-1",
            "request_id": body.request_id,
            "route_id": body.route_id,
            "revision": body.revision,
        }

    monkeypatch.setattr("gateway.services.agent.conversation_tools.start_task", fake_start)
    tools, invoke = workbench_tools(SimpleNamespace())
    definition = next(item for item in tools if item["function"]["name"] == "start_inspection_route")

    result = await invoke("start_inspection_route", {"route_id": "morning-loop", "revision": 4})

    assert definition["writes"] is True
    assert result["accepted"] is True
    assert result["task_id"] == "inspection-task-1"
    assert calls[0].route_id == "morning-loop"
    assert calls[0].revision == 4


@pytest.mark.asyncio
async def test_conversation_navigation_tools_use_native_gateway_owners(monkeypatch):
    calls = []

    def fake_preview(_service, body):
        calls.append(("preview", body.x, body.y, body.z))
        return {"ok": True, "feasible": True, "reasons": []}

    def fake_start(_gw, body, *, command="goal"):
        calls.append(("start", body.x, body.y, body.z, command))
        return {"accepted": True, "task_id": "nav-task-1", "request_id": body.request_id}

    def fake_status(_gw, task_id):
        calls.append(("status", task_id))
        return {"found": True, "task_id": task_id, "status": {"state_name": "EXECUTING"}}

    monkeypatch.setattr("gateway.services.agent.conversation_tools.ControlCommandService.preview_plan", fake_preview)
    monkeypatch.setattr("gateway.services.agent.conversation_tools.start_navigation", fake_start)
    monkeypatch.setattr("gateway.services.agent.conversation_tools.query_navigation_task_status", fake_status)

    tools, invoke = workbench_tools(SimpleNamespace())
    names = {tool["function"]["name"] for tool in tools}
    assert {"preview_navigation", "start_navigation", "get_navigation_status", "cancel_navigation",
            "pause_navigation", "resume_navigation", "set_navigation_speed",
            "get_inspection_status"} <= names
    assert await invoke("preview_navigation", {"x": 1.0, "y": 2.0, "z": .4}) == {
        "ok": True, "feasible": True, "reasons": []
    }
    assert (await invoke("start_navigation", {"x": 1.0, "y": 2.0}))["task_id"] == "nav-task-1"
    assert (await invoke("get_navigation_status", {"task_id": "nav-task-1"}))["found"] is True
    assert calls == [("preview", 1.0, 2.0, 0.4), ("start", 1.0, 2.0, 0.0, "goal"),
                     ("status", "nav-task-1")]


@pytest.mark.asyncio
async def test_conversation_can_read_inspection_task_status(monkeypatch):
    async def fake_get_task(_gw, task_id):
        return {"found": True, "task_id": task_id, "terminal": True, "current_state": "SUCCESS"}

    monkeypatch.setattr("gateway.services.agent.conversation_tools.get_task", fake_get_task)
    _, invoke = workbench_tools(SimpleNamespace())

    result = await invoke("get_inspection_status", {"task_id": "inspection-task-1"})

    assert result["task_id"] == "inspection-task-1"
    assert result["terminal"] is True


@pytest.mark.asyncio
async def test_navigation_tool_definitions_mark_motion_and_lifecycle_correctly():
    tools, _ = workbench_tools(SimpleNamespace())
    definitions = {tool["function"]["name"]: tool for tool in tools}
    assert definitions["preview_navigation"]["writes"] is False
    for name in ("start_navigation", "cancel_navigation", "pause_navigation", "resume_navigation", "set_navigation_speed"):
        assert definitions[name]["writes"] is True
    assert definitions["get_navigation_status"]["writes"] is False


@pytest.mark.asyncio
async def test_navigation_control_tools_route_to_the_exact_task(monkeypatch):
    calls = []

    def fake_cancel(_gw, body, task_id):
        calls.append(("cancel", task_id, body.task_id, body.reason))
        return {"accepted": True, "task_id": task_id, "status": "cancel_requested"}

    def fake_control(_gw, body, *, route_task_id, action):
        calls.append((action, route_task_id, body.task_id))
        return {"accepted": True, "task_id": route_task_id, "status": f"{action}_requested"}

    monkeypatch.setattr("gateway.services.agent.conversation_tools.cancel_navigation", fake_cancel)
    monkeypatch.setattr("gateway.services.agent.conversation_tools.control_task", fake_control)
    _, invoke = workbench_tools(SimpleNamespace(), client_id="bot")

    assert (await invoke("cancel_navigation", {"task_id": "task-1"}))["accepted"]
    assert (await invoke("pause_navigation", {"task_id": "task-1"}))["accepted"]
    assert (await invoke("resume_navigation", {"task_id": "task-1"}))["accepted"]
    assert (await invoke("set_navigation_speed", {"task_id": "task-1", "max_speed_mps": .4}))["accepted"]
    assert calls == [
        ("cancel", "task-1", "task-1", "agent_cancel"),
        ("pause", "task-1", "task-1"),
        ("resume", "task-1", "task-1"),
        ("speed_limit", "task-1", "task-1"),
    ]


@pytest.mark.asyncio
async def test_conversation_route_listing_uses_current_active_map(monkeypatch):
    calls = []

    async def fake_list(gw, map_id):
        calls.append(map_id)
        return {"ok": True, "routes": []}

    monkeypatch.setattr("gateway.services.agent.conversation_tools.list_routes", fake_list)
    tools, invoke = workbench_tools(SimpleNamespace())
    definition = next(item for item in tools if item["function"]["name"] == "list_inspection_routes")

    result = await invoke("list_inspection_routes", {})

    assert result == {"ok": True, "routes": []}
    assert calls == [None]
    assert definition["function"]["parameters"]["properties"] == {}


@pytest.mark.asyncio
@pytest.mark.parametrize("response", [{"success": False, "reason_code": "map_not_found"},
    {"success": True, "record": "invalid"}])
async def test_view_map_rejects_missing_map_and_invalid_record(monkeypatch, response):
    monkeypatch.setattr("gateway.services.agent.conversation_tools.mapd_request", lambda *_: response)
    _, invoke = workbench_tools(SimpleNamespace())
    result = await invoke("view_saved_map", {"map_id": "hall"})
    assert result["success"] is False and "map_view" not in result


@pytest.mark.asyncio
async def test_preview_uses_native_owner_and_keeps_geometry_out_of_model(monkeypatch):
    calls = []

    def request(gw, command):
        calls.append(command)
        return {"success": True, "source_content_epoch": 7, "frame_id": "map", "point_count": 1,
                "preview_points": [1, 2, 3], "preview_removed": [], "preview_sample": False,
                "added_points": 1, "removed_points": 0}

    monkeypatch.setattr("gateway.maps.routes._mapd_http_request", request)
    tools, invoke = workbench_tools(SimpleNamespace())
    operation = {"operation": "add_plane", "axis": "z", "offset": 0, "spacing": .1,
                 "bounds": {"min_x": 0, "min_y": 0, "min_z": 0, "max_x": 1, "max_y": 1, "max_z": 0}}
    args = {"map_id": "garage", "expected_source_content_epoch": 7, "operations": [operation]}
    result = await invoke("preview_map_edits", args)
    assert result.get("success") is True or result.get("ok") is True
    assert "preview_points" not in result and "preview_removed" not in result
    assert result["preview_request"] == args and result["added_points"] == 1
    assert calls == [{"action": "preview_source_edits", **args}]
    region = next(tool for tool in tools if tool["function"]["name"] == "set_navigation_region")
    assert region["writes"] and "NoGoRegion" in region["function"]["parameters"]["$defs"]


@pytest.mark.asyncio
async def test_invalid_map_and_point_do_not_reach_native_owner(monkeypatch):
    def forbidden(*args, **kwargs):
        pytest.fail("Invalid input reached the map owner")

    monkeypatch.setattr("gateway.maps.routes._mapd_http_request", forbidden)
    _, invoke = workbench_tools(SimpleNamespace())
    invalid = await invoke("preview_map_edits", {"map_id": "../other", "operations": [],
                                                "expected_source_content_epoch": 1})
    assert invalid["success"] is False
    invalid = await invoke("save_inspection_point", {"request": {"name": "entrance", "x": float("nan"), "y": 1}})
    assert invalid["success"] is False


@pytest.mark.asyncio
async def test_named_point_search_is_scoped_to_map_and_region():
    entries = [
        {"name": "east-1", "x": 0, "y": 1, "z": .5, "tags": [], "metadata": {"map_id": "garage", "region": "东区"}},
        {"name": "east-2", "x": 0, "y": 1, "z": .5, "tags": [], "metadata": {"map_id": "other", "region": "东区"}},
    ]
    gw = SimpleNamespace(_tagged_loc_module=SimpleNamespace(store=SimpleNamespace(list_all=lambda: entries)))
    _, invoke = workbench_tools(gw)
    result = await invoke("find_inspection_points", {"map_id": "garage", "query": "东区"})
    assert [point["name"] for point in result["locations"]] == ["east-1"]


def test_context_rejects_nonfinite_or_reversed_bounds():
    for bounds in [{"min": [0, 0, float("nan")], "max": [1, 1, 1]},
                   {"min": [2, 0, 0], "max": [1, 1, 1]}]:
        with pytest.raises(ValidationError):
            ConversationMessageRequest(message_id="x", text="fill", map_context={
                "map_id": "garage", "content_epoch": 1, "selection": bounds})

@pytest.mark.asyncio
async def test_observation_cards_do_not_read_or_mutate_robot_until_opened():
    tools, invoke = workbench_tools(SimpleNamespace())
    definition = next(item for item in tools if item["function"]["name"] == "view_robot_card")
    assert definition["writes"] is False
    for view in ("robot", "joints", "imu", "navigation"):
        assert await invoke("view_robot_card", {"view": view}) == {"success": True, "observation_view": view, "read_only": True}
    assert (await invoke("view_robot_card", {"view": "unknown"}))["success"] is False


@pytest.mark.asyncio
@pytest.mark.usefixtures("mock_nav_stop_confirmation")
async def test_runtime_mode_tools_read_switch_and_preserve_safety_gates():
    from lingtu.mode_controller import MODES, ModeSwitchError, RuntimeModeController
    from lingtu.switch_contracts import MAP_ACTIVATION_TOKEN_SCHEMA

    nav_calls = []

    class FakeNav:
        def __init__(self, *, fail_stop: bool = False):
            self.fail_stop = fail_stop

        def stop_motion(self, reason: str = "stop", *, request_id: str = "") -> bool:
            nav_calls.append(("stop_motion", reason))
            if self.fail_stop:
                raise RuntimeError("navd stop timeout")
            return True

        def configure_mode(self, **kwargs):
            nav_calls.append(("configure_mode", kwargs))
            return {"accepted": True, "reason": "ok"}

        def slam_command(self, action: str, **kwargs):
            nav_calls.append(("slam_command", action, kwargs))
            return {"success": True, "action": action, "message": "ok"}

    def fake_map_activator(operation: str, map_name: str | None, _timeout_s: float):
        if operation == "clear":
            return {"schema_version": MAP_ACTIVATION_TOKEN_SCHEMA, "operation": "clear", "accepted": True}
        identity = {
            "present": True,
            "map_id": map_name,
            "content_epoch": 5,
            "frame_id": "map",
            "artifacts": [
                {"type": "POINTCLOUD", "uri": f"file:///var/lib/lingtu/maps/{map_name}/map.pcd"},
            ],
        }
        return {
            "schema_version": MAP_ACTIVATION_TOKEN_SCHEMA,
            "operation": "stage",
            "accepted": True,
            "target": identity,
            "active": identity,
        }

    save_busy = False

    def map_save_check():
        if save_busy:
            raise ModeSwitchError("map_save_in_progress", "SaveMap active", status_code=409)

    nav = FakeNav()
    controller = RuntimeModeController(
        env="sim",
        profile="standard",
        nav_commands=nav,
        map_activator=fake_map_activator,
        map_save_check=map_save_check,
        environment={"LINGTU_RECORDING_BIN": ""},
    )
    gw = SimpleNamespace(_mode_controller=controller)
    tools, invoke = workbench_tools(gw)
    definitions = {tool["function"]["name"]: tool for tool in tools}
    assert definitions["get_runtime_mode"]["writes"] is False
    assert definitions["switch_runtime_mode"]["writes"] is True
    assert definitions["switch_runtime_mode"]["function"]["parameters"]["properties"]["mode"]["enum"] == list(MODES)

    current = await invoke("get_runtime_mode", {})
    assert current["mode"] == "teleop"
    assert current["available_modes"] == list(MODES)

    switched = await invoke(
        "switch_runtime_mode",
        {"mode": "nav", "map_name": "warehouse", "reason": "operator_request"},
    )
    assert switched["ok"] is True
    assert switched["mode"] == "nav"
    assert switched["active_map"] == "warehouse"
    assert any(call == ("stop_motion", "mode_switch:nav") for call in nav_calls)

    # Validation error from RuntimeModeController is returned cleanly.
    missing_map = await invoke("switch_runtime_mode", {"mode": "nav"})
    assert missing_map["ok"] is False
    assert missing_map["error"] == "map_name_required"
    assert missing_map["message"]

    # Active SaveMap safety gate blocks switching and returns structured error.
    save_busy = True
    blocked = await invoke("switch_runtime_mode", {"mode": "teleop_avoid"})
    assert blocked == {"ok": False, "error": "map_save_in_progress", "message": "SaveMap active"}

    # Failed navd zero-speed stop confirmation blocks switching cleanly.
    save_busy = False
    nav.fail_stop = True
    stop_failed = await invoke("switch_runtime_mode", {"mode": "map", "teleop_avoid": False})
    assert stop_failed["ok"] is False
    assert stop_failed["error"] == "motion_stop_failed"
    assert "navd stop timeout" in stop_failed["message"]


def test_agent_command_routes_for_turn_cancel_connection_test_and_bots():
    from fastapi import FastAPI
    from fastapi.testclient import TestClient

    from gateway.routes.commands import register_command_routes

    calls = []

    class FakeAgent:
        def cancel_conversation_turn(self, conversation_id: str, turn_id: str):
            calls.append(("cancel_conversation_turn", conversation_id, turn_id))
            return {"conversation_id": conversation_id, "turn_id": turn_id, "state": "cancelled"}

        def test_model_connection(self, provider: str, model: str | None = None):
            calls.append(("test_model_connection", provider, model))
            return {"ok": True, "provider": provider, "model": model}

        def list_bots(self):
            calls.append(("list_bots",))
            return {"bots": [{"id": "lingtu-default", "name": "LingTu"}]}

        def save_bot(self, bot_id: str, profile: dict):
            calls.append(("save_bot", bot_id, profile))
            return {"id": bot_id, **profile}

        def delete_bot(self, bot_id: str):
            calls.append(("delete_bot", bot_id))
            if bot_id == "missing":
                raise ValueError("bot_not_found")
            return {"deleted": True, "id": bot_id}

    gw = SimpleNamespace(_all_modules={"AgentPlannerModule": FakeAgent()})
    app = FastAPI()
    register_command_routes(app, gw)
    client = TestClient(app)

    cancelled = client.post("/api/v1/agent/conversations/conv-1/turns/turn-9/cancel")
    assert cancelled.status_code == 200
    assert cancelled.json() == {"conversation_id": "conv-1", "turn_id": "turn-9", "state": "cancelled"}

    tested = client.post("/api/v1/agent/connections/test", json={"provider": "moonshot", "model": "kimi-k2.5"})
    assert tested.status_code == 200
    assert tested.headers["cache-control"] == "no-store"
    assert tested.json() == {"ok": True, "provider": "moonshot", "model": "kimi-k2.5"}

    tested_default = client.post("/api/v1/agent/connections/test", json={"provider": "codex"})
    assert tested_default.status_code == 200
    assert tested_default.headers["cache-control"] == "no-store"
    assert client.post("/api/v1/agent/connections/test", json={"provider": " "}).status_code == 422

    listed = client.get("/api/v1/agent/bots")
    assert listed.status_code == 200
    assert listed.json() == {"bots": [{"id": "lingtu-default", "name": "LingTu"}]}

    saved = client.put(
        "/api/v1/agent/bots/inspector",
        json={
            "id": "inspector",
            "name": " 现场巡检 ",
            "shape": "grok-blob",
            "color": "blue",
            "size": 64,
            "instructions": " 关注异常记录 ",
            "role": " 巡检与证据 ",
            "capabilities": [" 巡检 ", "", "证据"],
        },
    )
    assert saved.status_code == 200
    assert saved.json()["id"] == "inspector"
    assert calls[-1] == (
        "save_bot",
        "inspector",
        {
            "name": "现场巡检",
            "shape": "grok-blob",
            "color": "blue",
            "size": 64,
            "instructions": "关注异常记录",
            "role": "巡检与证据",
            "capabilities": ["巡检", "证据"],
        },
    )
    assert client.put("/api/v1/agent/bots/bad", json={"name": " ", "size": 48}).status_code == 422
    assert client.put("/api/v1/agent/bots/bad", json={"name": "Bot", "size": 32}).status_code == 422

    deleted = client.delete("/api/v1/agent/bots/inspector")
    assert deleted.status_code == 200
    assert deleted.json() == {"deleted": True, "id": "inspector"}
    assert client.delete("/api/v1/agent/bots/missing").status_code == 404

    assert calls[:4] == [
        ("cancel_conversation_turn", "conv-1", "turn-9"),
        ("test_model_connection", "moonshot", "kimi-k2.5"),
        ("test_model_connection", "codex", None),
        ("list_bots",),
    ]

    gw._all_modules = {}
    assert client.get("/api/v1/agent/bots").status_code == 503
    assert client.post("/api/v1/agent/connections/test", json={"provider": "moonshot"}).status_code == 503
    assert client.post("/api/v1/agent/conversations/c/turns/t/cancel").status_code == 503

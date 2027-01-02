"""Control command routes for GatewayModule."""

from __future__ import annotations

import asyncio
import math
import time
from typing import Any

from fastapi import HTTPException, Query, Request
from fastapi.responses import JSONResponse, Response

from gateway.navigation.commands import (
    CommandBoundaryError,
)
from gateway.schemas import (
    AgentTaskCancelRequest,
    BotProfileRequest,
    ControlCommandResponse,
    ConversationApprovalRequest,
    ConversationAttachmentRequest,
    ConversationForkRequest,
    ConversationMessageRequest,
    ConversationQueueEditRequest,
    ConversationUpdateRequest,
    DefaultModelRequest,
    GatewayErrorResponse,
    InstructionRequest,
    LeaseRequest,
    LeaseResponse,
    ModelConnectionTestRequest,
    ModeRequest,
    ProviderKeyRequest,
    StopRequest,
)
from gateway.services import conversations
from gateway.services.control_commands import ControlCommandService
from gateway.services.instructions import cancel_run, get_run, send
from gateway.services.native_control import (
    estop as native_estop,
)
from gateway.services.stop import (
    cancel_active_tasks_for_estop,
    clear_emergency_stop,
    is_estop_active,
    stop,
)

CONTROL_COMMAND_ERROR_RESPONSES = {
    409: {"model": GatewayErrorResponse},
}

LEASE_ERROR_RESPONSES = {
    403: {"model": GatewayErrorResponse},
    409: {"model": GatewayErrorResponse},
}


def _register_agent_workbench_routes(app, gw) -> None:
    """Register PC Agent Studio / Codex / Conversation workbench routes."""

    @app.get("/api/v1/agent/options")
    async def get_conversation_options():
        return await asyncio.to_thread(conversations.call, gw, "get_conversation_options")

    @app.get("/api/v1/agent/search-plan")
    async def plan_search(
        target: str = Query(min_length=1), snapshot_id: str = "", site: str = "", run_id: str = "",
        other_snapshot_id: str = "", other_site: str = "",
    ):
        """Consult previous searches and return a recommendation without issuing a command."""
        result = await asyncio.to_thread(
            conversations.call, gw, "plan_search", target, snapshot_id=snapshot_id, site=site, run_id=run_id,
            other_snapshot_id=other_snapshot_id, other_site=other_site,
        )
        return JSONResponse(result, headers={"Cache-Control": "no-store"})

    @app.get("/api/v1/agent/memory")
    async def review_memory(
        snapshot_id: str = Query(min_length=1), site: str = Query(min_length=1),
        relative: str = "", after: str = "", since: float | None = Query(None, allow_inf_nan=False),
        as_of: float | None = Query(None, allow_inf_nan=False), detail: bool = False,
        similar: bool = False, exclude_sites: list[str] | None = Query(None), all_frames: bool = False,
        relations: bool = False,
    ):
        """Re-query a region in a historical camera view, including evidence recorded since the answer."""
        result = await asyncio.to_thread(
            conversations.call, gw, "review_memory", snapshot_id, site, relative, after, since, as_of,
            detail, similar, exclude_sites, all_frames, relations,
        )
        return JSONResponse(result, headers={"Cache-Control": "no-store"})

    @app.get("/api/v1/agent/providers")
    async def get_agent_providers():
        """Read local ACP provider status and setup instructions."""
        result = await asyncio.to_thread(conversations.call, gw, "get_agent_providers")
        return JSONResponse(result, headers={"Cache-Control": "no-store"})

    @app.get("/api/v1/agent/connections/codex")
    async def codex_connection_status():
        result = await asyncio.to_thread(conversations.call, gw, "codex_connection")
        return JSONResponse(result, headers={"Cache-Control": "no-store"})

    @app.post("/api/v1/agent/connections/codex/login")
    async def codex_login():
        result = await asyncio.to_thread(conversations.call, gw, "codex_connection", "start")
        return JSONResponse(result, headers={"Cache-Control": "no-store"})

    @app.post("/api/v1/agent/connections/codex/login/{login_id}/poll")
    async def codex_login_status(login_id: str):
        result = await asyncio.to_thread(conversations.call, gw, "codex_connection", "poll", login_id)
        return JSONResponse(result, headers={"Cache-Control": "no-store"})

    @app.delete("/api/v1/agent/connections/codex/login/{login_id}")
    async def cancel_codex_login(login_id: str):
        return await asyncio.to_thread(conversations.call, gw, "codex_connection", "cancel", login_id)

    @app.delete("/api/v1/agent/connections/codex")
    async def disconnect_codex():
        return await asyncio.to_thread(conversations.call, gw, "codex_connection", "disconnect")

    @app.post("/api/v1/agent/connections/test")
    async def test_model_connection(body: ModelConnectionTestRequest):
        result = await asyncio.to_thread(
            conversations.call, gw, "test_model_connection", body.provider, body.model
        )
        return JSONResponse(result, headers={"Cache-Control": "no-store"})

    @app.get("/api/v1/agent/connections/keys")
    async def get_provider_credentials():
        result = await asyncio.to_thread(conversations.call, gw, "get_provider_credentials")
        return JSONResponse(result, headers={"Cache-Control": "no-store"})

    @app.put("/api/v1/agent/connections/provider")
    async def save_provider_key(body: ProviderKeyRequest):
        result = await asyncio.to_thread(
            conversations.call, gw, "save_provider_key", body.provider, body.api_key
        )
        return JSONResponse(result, headers={"Cache-Control": "no-store"})

    @app.delete("/api/v1/agent/connections/provider/{provider}")
    async def delete_provider_key(provider: str):
        result = await asyncio.to_thread(conversations.call, gw, "delete_provider_key", provider)
        return JSONResponse(result, headers={"Cache-Control": "no-store"})

    @app.put("/api/v1/agent/connections/default-model")
    async def set_default_model(body: DefaultModelRequest):
        result = await asyncio.to_thread(conversations.call, gw, "set_default_model", body.model)
        return JSONResponse(result, headers={"Cache-Control": "no-store"})

    @app.get("/api/v1/agent/bots")
    async def list_bots():
        return await asyncio.to_thread(conversations.call, gw, "list_bots")

    @app.put("/api/v1/agent/bots/{bot_id}")
    async def save_bot(bot_id: str, body: BotProfileRequest):
        return await asyncio.to_thread(
            conversations.call, gw, "save_bot", bot_id, body.model_dump(mode="json")
        )

    @app.delete("/api/v1/agent/bots/{bot_id}")
    async def delete_bot(bot_id: str):
        return await asyncio.to_thread(conversations.call, gw, "delete_bot", bot_id)

    @app.post("/api/v1/agent/conversations", status_code=201)
    async def create_conversation(bot_id: str | None = Query(default=None, min_length=1, max_length=120)):
        return await asyncio.to_thread(conversations.call, gw, "create_conversation", bot_id)

    @app.get("/api/v1/agent/conversations")
    async def list_conversations(archived: bool = False,
                                 bot_id: str | None = Query(default=None, min_length=1, max_length=120)):
        return await asyncio.to_thread(conversations.call, gw, "list_conversations", archived, bot_id)

    @app.get("/api/v1/agent/conversations/search")
    async def search_conversations(q: str = Query(min_length=1, max_length=200), archived: bool = False,
                                   bot_id: str | None = Query(default=None, min_length=1, max_length=120)):
        return await asyncio.to_thread(conversations.call, gw, "search_conversations", q, archived, bot_id)

    @app.get("/api/v1/agent/shares/{token}")
    async def get_shared_conversation(token: str):
        return await asyncio.to_thread(conversations.call, gw, "get_shared_conversation", token)

    @app.get("/api/v1/agent/conversations/{conversation_id}")
    async def get_conversation(conversation_id: str, before_seq: int | None = Query(default=None, ge=1)):
        if before_seq is None:
            return await asyncio.to_thread(conversations.call, gw, "get_conversation", conversation_id)
        return await asyncio.to_thread(conversations.call, gw, "get_conversation", conversation_id, before_seq)

    @app.patch("/api/v1/agent/conversations/{conversation_id}")
    async def update_conversation(conversation_id: str, body: ConversationUpdateRequest):
        return await asyncio.to_thread(conversations.call, gw, "update_conversation", conversation_id,
                                       title=body.title, archived=body.archived)

    @app.post("/api/v1/agent/conversations/{conversation_id}/fork", status_code=201)
    async def fork_conversation(conversation_id: str, body: ConversationForkRequest):
        return await asyncio.to_thread(conversations.call, gw, "fork_conversation", conversation_id, body.message_id)

    @app.post("/api/v1/agent/conversations/{conversation_id}/share")
    async def share_conversation(conversation_id: str):
        return await asyncio.to_thread(conversations.call, gw, "share_conversation", conversation_id)

    @app.delete("/api/v1/agent/conversations/{conversation_id}/share")
    async def revoke_conversation_share(conversation_id: str):
        return await asyncio.to_thread(conversations.call, gw, "revoke_conversation_share", conversation_id)

    @app.post("/api/v1/agent/conversations/{conversation_id}/attachments", status_code=201)
    async def upload_conversation_attachment(conversation_id: str, body: ConversationAttachmentRequest):
        return await asyncio.to_thread(
            conversations.call, gw, "upload_conversation_attachment", conversation_id,
            body.attachment_id, body.name, body.mime_type, body.data_base64, model=body.model)

    @app.get("/api/v1/agent/conversations/{conversation_id}/attachments/{attachment_id}")
    async def download_conversation_attachment(conversation_id: str, attachment_id: str):
        attachment = await asyncio.to_thread(conversations.call, gw, "get_conversation_attachment",
                                             conversation_id, attachment_id)
        filename = attachment["name"].replace('"', "").replace("\r", "").replace("\n", "")
        return Response(content=attachment["data"], media_type=attachment["mime_type"],
                        headers={"Content-Disposition": f'inline; filename="{filename}"'})

    @app.post("/api/v1/agent/conversations/{conversation_id}/messages", status_code=202)
    async def post_conversation_message(conversation_id: str, body: ConversationMessageRequest):
        return await asyncio.to_thread(conversations.submit, gw, conversation_id, body)

    @app.patch("/api/v1/agent/conversations/{conversation_id}/queue/{turn_id}")
    async def edit_queued_message(conversation_id: str, turn_id: str, body: ConversationQueueEditRequest):
        return await asyncio.to_thread(conversations.call, gw, "edit_queued_conversation", conversation_id, turn_id, body.text)

    @app.post("/api/v1/agent/conversations/{conversation_id}/queue/{turn_id}/promote")
    async def promote_queued_message(conversation_id: str, turn_id: str):
        return await asyncio.to_thread(conversations.call, gw, "promote_queued_conversation", conversation_id, turn_id)

    @app.delete("/api/v1/agent/conversations/{conversation_id}/queue/{turn_id}")
    async def cancel_queued_message(conversation_id: str, turn_id: str):
        return await asyncio.to_thread(conversations.call, gw, "edit_queued_conversation", conversation_id, turn_id, None)

    @app.post("/api/v1/agent/conversations/{conversation_id}/approvals/{approval_id}")
    async def post_conversation_approval(conversation_id: str, approval_id: str, body: ConversationApprovalRequest):
        return await asyncio.to_thread(conversations.call, gw, "decide_conversation_approval",
                                       conversation_id, approval_id, body.approved)

    @app.get("/api/v1/agent/conversations/{conversation_id}/turns/{turn_id}")
    async def get_conversation_turn(conversation_id: str, turn_id: str):
        return await asyncio.to_thread(conversations.call, gw, "get_conversation_turn", conversation_id, turn_id)

    @app.post("/api/v1/agent/conversations/{conversation_id}/turns/{turn_id}/cancel")
    async def cancel_conversation_turn(conversation_id: str, turn_id: str):
        return await asyncio.to_thread(
            conversations.call, gw, "cancel_conversation_turn", conversation_id, turn_id
        )


def register_command_routes(app, gw, *, profile: str = "full") -> None:
    """Register Gateway navigation and direct-control command routes."""

    command_service = ControlCommandService(gw)

    if profile != "compact":
        _register_agent_workbench_routes(app, gw)

    @app.post(
        "/api/v1/stop",
        summary="Emergency stop",
        response_model=ControlCommandResponse,
        responses=CONTROL_COMMAND_ERROR_RESPONSES,
    )
    async def post_stop(body: StopRequest | None = None):
        return await asyncio.to_thread(stop, gw, body)


    @app.post(
        "/api/v1/instruction",
        summary="Natural language navigation instruction",
        response_model=ControlCommandResponse,
        responses=CONTROL_COMMAND_ERROR_RESPONSES,
    )
    async def post_instruction(body: InstructionRequest):
        return await asyncio.to_thread(send, gw, body)

    @app.get("/api/v1/geography/map-config", summary="Read browser-safe Amap configuration state")
    async def get_geography_map_config():
        from gateway.services.geography import load_amap_config

        data = await asyncio.to_thread(load_amap_config)
        return JSONResponse(data, headers={"Cache-Control": "no-store"})

    @app.put("/api/v1/geography/map-config", summary="Save local Amap JS and Web Service keys")
    async def put_geography_map_config(body: dict[str, Any]):
        from gateway.services.geography import save_amap_config

        try:
            data = await asyncio.to_thread(
                save_amap_config,
                key=body.get("key"),
                security_code=body.get("security_code"),
                web_key=body.get("web_key"),
            )
        except ValueError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        return JSONResponse(data, headers={"Cache-Control": "no-store"})

    @app.post("/api/v1/geography/verify", summary="Verify Amap Web Service key with a lightweight probe")
    async def post_geography_verify(body: dict[str, Any] | None = None):
        from gateway.services.geography import verify_amap_web_key

        explicit = str(body.get("web_key") or "").strip() if isinstance(body, dict) else ""
        result = await asyncio.to_thread(verify_amap_web_key, explicit or None)
        return JSONResponse(result, headers={"Cache-Control": "no-store"})

    @app.post("/api/v1/geography/poi-search", summary="Search Amap POIs by keyword")
    async def post_geography_poi_search(body: dict[str, Any]):
        from gateway.services.geography import search_geographic_pois

        keywords = str(body.get("keywords") or "").strip()
        if not keywords:
            raise HTTPException(status_code=422, detail="keywords are required")
        city = str(body.get("city") or "").strip()
        loc_raw = body.get("location")
        loc: tuple[float, float] | None = None
        if isinstance(loc_raw, dict) and loc_raw.get("longitude") is not None and loc_raw.get("latitude") is not None:
            try:
                lng_v, lat_v = float(loc_raw["longitude"]), float(loc_raw["latitude"])
                if math.isfinite(lng_v) and math.isfinite(lat_v):
                    loc = (lng_v, lat_v)
            except (TypeError, ValueError):
                loc = None
        bounds_raw = body.get("bounds_gcj02")
        bounds: tuple[float, float, float, float] | None = None
        if isinstance(bounds_raw, list) and len(bounds_raw) == 4:
            try:
                vals = tuple(float(v) for v in bounds_raw)
                if all(math.isfinite(v) for v in vals):
                    bounds = vals  # type: ignore[assignment]
            except (TypeError, ValueError):
                bounds = None
        limit = int(body.get("limit") or 8)
        result = await asyncio.to_thread(
            search_geographic_pois,
            keywords=keywords,
            city=city,
            location_gcj02=loc,
            bounds_gcj02=bounds,
            limit=limit,
        )
        status_code = 200 if result.get("ok") else 503
        return JSONResponse(result, status_code=status_code, headers={"Cache-Control": "no-store"})

    @app.get("/_AMapService/{path:path}", summary="Amap JS API 2.0 security proxy")
    async def proxy_amap_js_service(path: str, request: Request):
        from gateway.services.geography import proxy_amap_service

        status_code, content, media_type = await asyncio.to_thread(
            proxy_amap_service, path, request.url.query
        )
        return Response(
            content=content,
            status_code=status_code,
            media_type=media_type,
            headers={"Cache-Control": "no-store"},
        )

    @app.post("/api/v1/geography/route", summary="Plan outdoor walking route via Amap")
    async def post_geography_route(body: dict[str, Any]):
        from gateway.services.geography import plan_geographic_route

        origin = body.get("origin") if isinstance(body.get("origin"), dict) else {}
        dest = body.get("destination") if isinstance(body.get("destination"), dict) else {}
        try:
            dest_lng = float(dest["longitude"])
            dest_lat = float(dest["latitude"])
            origin_lng = float(origin["longitude"]) if origin.get("longitude") is not None else None
            origin_lat = float(origin["latitude"]) if origin.get("latitude") is not None else None
        except (KeyError, TypeError, ValueError) as exc:
            raise HTTPException(status_code=422, detail="valid destination coordinates are required") from exc
        if not (math.isfinite(dest_lng) and math.isfinite(dest_lat)):
            raise HTTPException(status_code=422, detail="destination coordinates must be finite")
        if (origin_lng is not None and not math.isfinite(origin_lng)) or (
            origin_lat is not None and not math.isfinite(origin_lat)
        ):
            raise HTTPException(status_code=422, detail="origin coordinates must be finite")
        result = await asyncio.to_thread(
            plan_geographic_route,
            origin_lng=origin_lng,
            origin_lat=origin_lat,
            dest_lng=dest_lng,
            dest_lat=dest_lat,
            origin_datum=str(origin.get("datum") or "GCJ02"),
            dest_datum=str(dest.get("datum") or "GCJ02"),
        )
        status_code = 200 if result.get("ok") else 503
        return JSONResponse(result, status_code=status_code, headers={"Cache-Control": "no-store"})

    def _pilot_runtime() -> Any:
        return getattr(gw, "_pilot_runtime", None) or getattr(gw, "_openxnav_runtime", None)

    def _pilot_guard(body: dict[str, Any]) -> JSONResponse | None:
        if not hasattr(gw, "_run_control_command"):
            return None
        from types import SimpleNamespace

        req_ctx = SimpleNamespace(
            task_id=body.get("task_id"),
            request_id=body.get("request_id"),
            client_id=str(body.get("client_id") or "unknown"),
        )
        rejection = command_service.motion_safety_rejection("pilot_start", req_ctx)
        if rejection is not None:
            return rejection

        ctrl = getattr(gw, "_mode_controller", None)
        if ctrl is not None and callable(getattr(ctrl, "current_mode", None)):
            st = ctrl.current_mode()
            if getattr(st, "switching", False):
                return command_service.rejected_response(
                    "pilot_start",
                    req_ctx,
                    error="mode_switch_in_progress",
                    message="Mode switch is in progress.",
                    detail=command_service.command_error_detail(
                        reason_code="mode_switch_in_progress",
                        source="mode_controller",
                        blockers=["mode_switch_in_progress"],
                    ),
                )
            cur_mode = str(getattr(st, "mode", "") or "").strip().lower()
            if cur_mode and cur_mode != "nav":
                return command_service.rejected_response(
                    "pilot_start",
                    req_ctx,
                    error="pilot_requires_nav_mode",
                    message=f"Pilot requires nav mode (current: {cur_mode}).",
                    detail=command_service.command_error_detail(
                        reason_code="pilot_requires_nav_mode",
                        source="mode_controller",
                        blockers=[f"mode:{cur_mode}"],
                    ),
                )

        from gateway.routes.mode import _assert_gateway_map_save_idle

        try:
            _assert_gateway_map_save_idle(gw)
        except Exception as exc:
            return command_service.rejected_response(
                "pilot_start",
                req_ctx,
                error=str(getattr(exc, "code", None) or "map_save_in_progress"),
                message=str(exc),
                detail=command_service.command_error_detail(
                    reason_code="map_save_in_progress",
                    source="map_save",
                    blockers=["map_save_in_progress"],
                ),
            )
        return None

    async def _handle_pilot_start(body: dict[str, Any]):
        instruction = str(body.get("instruction") or "").strip()
        dest = body.get("destination") if isinstance(body.get("destination"), dict) else None
        if not instruction and dest is not None:
            dest_name = str(dest.get("name") or "").strip()
            if dest_name:
                instruction = f"导航前往 {dest_name}"
            elif dest.get("longitude") is not None and dest.get("latitude") is not None:
                instruction = f"导航前往 ({dest['longitude']}, {dest['latitude']})"
        if not instruction:
            raise HTTPException(status_code=422, detail="instruction or destination is required")

        guard = await asyncio.to_thread(_pilot_guard, body)
        if guard is not None:
            return guard

        runtime = _pilot_runtime()
        start_fn = getattr(runtime, "start_run", None) or getattr(runtime, "start", None)
        if runtime is not None and callable(start_fn):
            result = await asyncio.to_thread(start_fn, instruction, body)
            code = 200 if result.get("ok", True) else 409
            return JSONResponse(result, status_code=code, headers={"Cache-Control": "no-store"})

        # Fallback: dispatch through existing Agent instruction boundary so Host handles it cleanly.
        req = InstructionRequest(text=instruction)
        resp = await asyncio.to_thread(send, gw, req)
        return resp

    async def _handle_pilot_stop(body: dict[str, Any] | None = None):
        runtime = _pilot_runtime()
        stop_fn = getattr(runtime, "stop_run", None) or getattr(runtime, "stop", None)
        if runtime is not None and callable(stop_fn):
            reason = str((body or {}).get("reason") or "operator_stop")
            if getattr(runtime, "stop_run", None) is not None:
                result = await asyncio.to_thread(stop_fn, reason)
            else:
                result = await asyncio.to_thread(stop_fn)
            return JSONResponse(result, headers={"Cache-Control": "no-store"})
        return await asyncio.to_thread(stop, gw, None)

    async def _handle_pilot_status():
        runtime = _pilot_runtime()
        status_fn = getattr(runtime, "run_status", None) or getattr(runtime, "status", None)
        if runtime is not None and callable(status_fn):
            result = await asyncio.to_thread(status_fn)
            return JSONResponse(result, headers={"Cache-Control": "no-store"})
        return JSONResponse(
            {"running": False, "run_id": None, "last_event": None},
            headers={"Cache-Control": "no-store"},
        )

    @app.post("/api/v1/agent/pilot/start", summary="Start LingTu NavPilot open-world navigation run")
    async def post_pilot_start(body: dict[str, Any]):
        return await _handle_pilot_start(body)

    @app.post("/api/v1/agent/pilot/stop", summary="Stop active LingTu NavPilot navigation run")
    async def post_pilot_stop(body: dict[str, Any] | None = None):
        return await _handle_pilot_stop(body)

    @app.get("/api/v1/agent/pilot/status", summary="Inspect active LingTu NavPilot navigation state")
    async def get_pilot_status():
        return await _handle_pilot_status()

    @app.post("/api/v1/openxnav/start", summary="Start OpenXNav open-world navigation run (legacy alias)")
    async def post_openxnav_start(body: dict[str, Any]):
        return await _handle_pilot_start(body)

    @app.post("/api/v1/openxnav/stop", summary="Stop active OpenXNav navigation run (legacy alias)")
    async def post_openxnav_stop():
        return await _handle_pilot_stop(None)

    @app.get("/api/v1/openxnav/status", summary="Inspect active OpenXNav navigation state (legacy alias)")
    async def get_openxnav_status():
        return await _handle_pilot_status()

    @app.get("/api/v1/agent/runs/{run_id}", summary="Read the current Agent run by identity")
    async def get_agent_run(run_id: str):
        return await asyncio.to_thread(get_run, gw, run_id)

    @app.post(
        "/api/v1/agent/runs/{run_id}/cancel",
        summary="Cancel only the referenced Agent run",
        response_model=ControlCommandResponse,
        responses=CONTROL_COMMAND_ERROR_RESPONSES,
    )
    async def cancel_agent_run(run_id: str, body: AgentTaskCancelRequest):
        return await asyncio.to_thread(cancel_run, gw, run_id, body)

    @app.post(
        "/api/v1/mode",
        summary="Switch operating mode",
        response_model=ControlCommandResponse,
        responses=CONTROL_COMMAND_ERROR_RESPONSES,
    )
    async def post_mode(body: ModeRequest):
        if body.mode != "estop" and is_estop_active(gw):
            return command_service.rejected_response(
                "mode",
                body,
                error="estop_latched",
                message="Emergency stop is active; clear E-STOP via /api/v1/estop/reset first.",
                detail=command_service.command_error_detail(
                    reason_code="estop_latched",
                    reason="Emergency stop is active; clear E-STOP via /api/v1/estop/reset first.",
                    source="safety",
                    path="/api/v1/estop/reset",
                    blockers=["estop_latched"],
                ),
            )

        def _publish() -> dict[str, Any]:
            if body.mode == "estop":
                wrote_dds = native_estop(
                    gw,
                    "mode_estop",
                    request_id=body.request_id,
                )
                cancel_active_tasks_for_estop(gw, reason="estop")
                if not wrote_dds:
                    raise CommandBoundaryError("native estop command boundary is unavailable")
            with gw._state_lock:
                gw._mode = body.mode
                if body.mode == "estop":
                    gw._estop_timestamp = time.time()
            gw.mode_cmd.publish(body.mode)
            return {
                "accepted": True,
                "status": "ok",
                "stage": "published",
                "mode": body.mode,
            }

        try:
            return await asyncio.to_thread(
                gw._run_control_command,
                "mode",
                body,
                _publish,
            )
        except CommandBoundaryError as exc:
            reason = str(exc)
            return command_service.rejected_response(
                "mode",
                body,
                error="native_command_rejected",
                message="Native navigation endpoint did not acknowledge emergency stop.",
                detail=command_service.command_error_detail(
                    reason_code="native_command_rejected",
                    reason=reason,
                    source="native_navigation_command_ack",
                    blockers=[reason],
                ),
            )

    @app.post(
        "/api/v1/estop/reset",
        summary="Explicitly release the native software emergency-stop latch",
        response_model=ControlCommandResponse,
        responses=CONTROL_COMMAND_ERROR_RESPONSES,
    )
    async def post_estop_reset(body: StopRequest | None = None):
        return await asyncio.to_thread(clear_emergency_stop, gw, body)

    @app.post(
        "/api/v1/lease",
        summary="Acquire/release/renew control lease",
        response_model=LeaseResponse,
        responses=LEASE_ERROR_RESPONSES,
    )
    async def post_lease(body: LeaseRequest):
        def _publish_lease_event(payload: dict[str, Any]) -> None:
            if hasattr(gw, "push_event"):
                gw.push_event({"type": "lease", "data": payload})

        def _apply() -> dict[str, Any]:
            if body.action == "acquire":
                ok = gw._lease.acquire(body.client_id, body.ttl)
                if not ok:
                    raise PermissionError("lease_conflict")
                result = {"ok": True, "status": "acquired", **gw._lease.to_dict()}
                _publish_lease_event(result)
                return result

            if body.action == "takeover":
                displaced = gw._lease.takeover(body.client_id, body.ttl)
                result = {
                    "ok": True,
                    "status": "taken_over",
                    "displaced_holder": displaced,
                    **gw._lease.to_dict(),
                }
                _publish_lease_event(result)
                return result

            if body.action == "release":
                if not gw._lease.release(body.client_id):
                    raise PermissionError("not_lease_holder")
                result = {"ok": True, "status": "released", **gw._lease.to_dict()}
                _publish_lease_event(result)
                return result

            ok = gw._lease.renew(body.client_id, body.ttl)
            if not ok:
                raise PermissionError("not_lease_holder")
            result = {"ok": True, "status": "renewed", **gw._lease.to_dict()}
            _publish_lease_event(result)
            return result

        try:
            return gw._run_control_command("lease", body, _apply)
        except PermissionError as exc:
            error = str(exc)
            status_code = 409 if error == "lease_conflict" else 403
            message = (
                "control lease is held by another client"
                if error == "lease_conflict"
                else "client does not hold the active control lease"
            )
            detail = command_service.command_error_detail(
                reason_code=error,
                reason=message,
                source="control_lease",
                path="/api/v1/lease",
                blockers=[error],
                lease=gw._lease.to_dict(),
            )
            content = {
                "schema_version": 1,
                "ok": False,
                "error": error,
                "message": message,
                "command": {
                    "name": "lease",
                    "request_id": body.request_id,
                    "client_id": body.client_id,
                    "accepted": False,
                    "replay": False,
                    "ts": time.time(),
                },
                "detail": detail,
            }
            if hasattr(gw, "_publish_command_ack"):
                gw._publish_command_ack(content, status_code=status_code)
            _publish_lease_event(
                {
                    "status": "rejected",
                    "error": error,
                    **gw._lease.to_dict(),
                }
            )
            return JSONResponse(
                status_code=status_code,
                content=content,
            )

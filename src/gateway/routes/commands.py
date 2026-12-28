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
    CancelRequest,
    ControlCommandResponse,
    ConversationApprovalRequest,
    ConversationAttachmentRequest,
    ConversationForkRequest,
    ConversationMessageRequest,
    ConversationQueueEditRequest,
    ConversationUpdateRequest,
    DefaultModelRequest,
    FollowStopActiveRequest,
    FollowTargetConfirmRequest,
    FollowTaskCancelRequest,
    GatewayErrorResponse,
    InstructionRequest,
    LeaseRequest,
    LeaseResponse,
    ModelConnectionTestRequest,
    ModeRequest,
    ProviderKeyRequest,
    StopRequest,
    VisualServoRequest,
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

    @app.post("/api/v1/openxnav/start", summary="Start OpenXNav open-world navigation run")
    async def post_openxnav_start(body: dict[str, Any]):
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

        runtime = getattr(gw, "_openxnav_runtime", None)
        if runtime is not None and callable(getattr(runtime, "start", None)):
            result = await asyncio.to_thread(runtime.start, instruction, body)
            return JSONResponse(result, headers={"Cache-Control": "no-store"})

        # Fallback: dispatch through existing Agent instruction boundary so Host handles it cleanly.
        req = InstructionRequest(text=instruction)
        resp = await asyncio.to_thread(send, gw, req)
        return resp

    @app.post("/api/v1/openxnav/stop", summary="Stop active OpenXNav navigation run")
    async def post_openxnav_stop():
        runtime = getattr(gw, "_openxnav_runtime", None)
        if runtime is not None and callable(getattr(runtime, "stop", None)):
            result = await asyncio.to_thread(runtime.stop)
            return JSONResponse(result, headers={"Cache-Control": "no-store"})
        return await asyncio.to_thread(stop, gw, None)

    @app.get("/api/v1/openxnav/status", summary="Inspect active OpenXNav navigation state")
    async def get_openxnav_status():
        runtime = getattr(gw, "_openxnav_runtime", None)
        if runtime is not None and callable(getattr(runtime, "status", None)):
            result = await asyncio.to_thread(runtime.status)
            return JSONResponse(result, headers={"Cache-Control": "no-store"})
        return JSONResponse(
            {"running": False, "run_id": None, "last_event": None},
            headers={"Cache-Control": "no-store"},
        )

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
        "/api/v1/visual_servo",
        summary="Set visual servo target",
        response_model=ControlCommandResponse,
        responses=CONTROL_COMMAND_ERROR_RESPONSES,
    )
    async def post_visual_servo(body: VisualServoRequest):
        modules = getattr(gw, "_all_modules", {}) or {}
        visual_servo = modules.get("VisualServoModule")
        if visual_servo is None:
            return command_service.rejected_response(
                "visual_servo",
                body,
                error="visual_servo_unavailable",
                message="VisualServoModule is not loaded in the current runtime profile.",
                detail=command_service.command_error_detail(
                    reason_code="visual_servo_unavailable",
                    reason="VisualServoModule is not loaded in the current runtime profile.",
                    source="gateway_modules",
                    blockers=["visual_servo_unavailable"],
                ),
            )

        if body.mode != "stop":
            perception = modules.get("PerceptionModule")
            perception_health = (
                perception.health()
                if perception is not None and callable(getattr(perception, "health", None))
                else {}
            )
            if perception_health.get("detector_ready") is not True:
                return command_service.rejected_response(
                    "visual_servo",
                    body,
                    error="visual_perception_unavailable",
                    message="Current perception detector is unavailable.",
                    detail=command_service.command_error_detail(
                        reason_code="visual_perception_unavailable",
                        reason="Current perception detector is unavailable.",
                        source="perception_health",
                        blockers=["visual_perception_unavailable"],
                    ),
                )
            if body.mode == "follow" and not body.target_id and not body.require_confirmation:
                can_select = getattr(visual_servo, "can_select_follow_target", None)
                if not callable(can_select) or not can_select():
                    return command_service.rejected_response(
                        "visual_servo",
                        body,
                        error="target_selection_unavailable",
                        message="Descriptive person selection is unavailable.",
                        detail=command_service.command_error_detail(
                            reason_code="target_selection_unavailable",
                            reason="Descriptive person selection is unavailable.",
                            source="visual_servo",
                            blockers=["target_selection_unavailable"],
                        ),
                    )

        if body.mode == "follow":
            start_follow = getattr(visual_servo, "start_follow", None)
            if not callable(start_follow):
                return command_service.rejected_response(
                    "visual_servo",
                    body,
                    error="follow_lifecycle_unavailable",
                    message="VisualServoModule does not expose the Follow lifecycle API.",
                    detail=command_service.command_error_detail(
                        reason_code="follow_lifecycle_unavailable",
                        reason="VisualServoModule does not expose the Follow lifecycle API.",
                        source="visual_servo",
                        blockers=["follow_lifecycle_unavailable"],
                    ),
                )

            def _start_follow() -> dict[str, Any]:
                from gateway.routes.mode import (
                    ensure_follow_autonomy_mode,
                    follow_mode_blocker,
                    restore_follow_standby_mode,
                )

                mode_blocker = follow_mode_blocker(gw)
                if mode_blocker is not None:
                    return {
                        "accepted": False,
                        "status": "rejected",
                        "stage": "rejected",
                        "mode": "follow",
                        "error": mode_blocker,
                        "reason": mode_blocker,
                    }

                auto_switched = False
                if not body.require_confirmation:
                    ok, err_code = ensure_follow_autonomy_mode(gw)
                    if not ok:
                        return {
                            "accepted": False,
                            "status": "rejected",
                            "stage": "rejected",
                            "mode": "follow",
                            "error": err_code or "mode_switch_failed",
                            "reason": err_code or "mode_switch_failed",
                        }
                    auto_switched = bool(getattr(gw, "_follow_auto_standby_mode", None))

                call_kwargs: dict[str, Any] = {
                    "description": body.target or "",
                    "target_id": body.target_id or "",
                    "request_id": body.request_id or "",
                    "client_id": body.client_id,
                }
                if body.require_confirmation:
                    call_kwargs["require_confirmation"] = True
                result = start_follow(**call_kwargs)
                payload = dict(result) if isinstance(result, dict) else {"accepted": False}
                payload.setdefault("status", str(payload.get("state") or "rejected"))
                payload.setdefault("stage", "submitted" if payload.get("accepted") is True else "rejected")
                payload.setdefault("execution_confirmed", False)
                payload.setdefault("mode", "follow")
                if payload.get("follow_task_id"):
                    payload.setdefault("task_id", payload["follow_task_id"])
                    if auto_switched and payload.get("accepted") is True:
                        gw._follow_auto_task_id = str(payload["follow_task_id"])
                if auto_switched and payload.get("accepted") is not True:
                    restore_follow_standby_mode(gw, reason="follow_start_rejected")
                return payload

            return await asyncio.to_thread(
                command_service.run_motion_guarded_command,
                "visual_servo",
                body,
                _start_follow,
            )

        if body.mode == "stop" and body.follow_task_id:
            cancel_follow = getattr(visual_servo, "cancel_follow_task", None)
            if not callable(cancel_follow):
                return command_service.rejected_response(
                    "visual_servo",
                    body,
                    error="follow_lifecycle_unavailable",
                    message="VisualServoModule does not expose the Follow lifecycle API.",
                    detail=command_service.command_error_detail(
                        reason_code="follow_lifecycle_unavailable",
                        reason="VisualServoModule does not expose the Follow lifecycle API.",
                        source="visual_servo",
                        blockers=["follow_lifecycle_unavailable"],
                    ),
                )

            def _cancel_follow() -> dict[str, Any]:
                from gateway.routes.mode import restore_follow_standby_mode

                result = cancel_follow(
                    body.follow_task_id,
                    body.product_session_id or "",
                    reason=body.reason,
                    request_id=body.request_id or "",
                    client_id=body.client_id,
                )
                payload = dict(result) if isinstance(result, dict) else {"accepted": False}
                payload.setdefault("status", str(payload.get("state") or "rejected"))
                payload.setdefault("stage", "submitted" if payload.get("accepted") is True else "rejected")
                payload.setdefault("mode", "follow")
                payload.setdefault("task_id", body.follow_task_id)
                if payload.get("accepted") is True:
                    restore_follow_standby_mode(
                        gw,
                        follow_task_id=body.follow_task_id,
                        reason=body.reason or "visual_follow_stopped",
                    )
                return payload

            return await asyncio.to_thread(gw._run_control_command, "visual_servo", body, _cancel_follow)

        if body.mode == "stop":
            get_status = getattr(visual_servo, "get_servo_status", None)
            current = get_status() if callable(get_status) else {}
            active_task_id = str(current.get("follow_task_id") or "").strip() if isinstance(current, dict) else ""
            active_follow = isinstance(current, dict) and (
                current.get("mode") == "follow"
                or (
                    bool(active_task_id)
                    and current.get("task_terminal") is False
                )
            )
            if active_follow:
                if body.force_active:
                    return await _stop_active_follow_task(
                        visual_servo,
                        current=current,
                        body=body,
                        command_name="visual_servo",
                    )
                return command_service.rejected_response(
                    "visual_servo",
                    body,
                    error="follow_task_ref_required",
                    message="Stopping Follow requires follow_task_id and product_session_id.",
                    detail=command_service.command_error_detail(
                        reason_code="follow_task_ref_required",
                        reason="Stopping Follow requires follow_task_id and product_session_id.",
                        source="visual_servo",
                        blockers=["follow_task_ref_required"],
                    ),
                )
            servo_target = "stop"
        else:
            servo_target = f"{body.mode}:{body.target}"

        def _publish() -> dict[str, Any]:
            gw.servo_target.publish(servo_target)
            return {
                "accepted": True,
                "status": "ok",
                "stage": "submitted",
                "execution_confirmed": False,
                "mode": body.mode,
                "visual_target": body.target,
                "visual_target_id": body.target_id,
                "servo_target": servo_target,
            }

        if body.mode == "stop":
            return gw._run_control_command("visual_servo", body, _publish)
        return command_service.run_motion_guarded_command(
            "visual_servo",
            body,
            _publish,
        )

    async def _stop_active_follow_task(
        visual_servo: Any,
        *,
        current: dict[str, Any] | None,
        body: Any,
        command_name: str,
    ):
        status_dict = current if isinstance(current, dict) else {}
        active_task_id = str(status_dict.get("follow_task_id") or "").strip()
        active_session_id = str(
            status_dict.get("product_session_id")
            or getattr(gw, "_compiled_product_session_id", "")
            or ""
        ).strip()
        is_active_follow = bool(active_task_id) and (
            status_dict.get("mode") == "follow"
            or status_dict.get("task_terminal") is False
        )
        reason = getattr(body, "reason", None) or "operator_cancel"
        request_id = getattr(body, "request_id", None)
        client_id = getattr(body, "client_id", "unknown")

        if is_active_follow:
            cancel_follow = getattr(visual_servo, "cancel_follow_task", None)
            if not callable(cancel_follow):
                return command_service.rejected_response(
                    command_name,
                    body,
                    error="follow_lifecycle_unavailable",
                    message="VisualServoModule does not expose the Follow lifecycle API.",
                    detail=command_service.command_error_detail(
                        reason_code="follow_lifecycle_unavailable",
                        reason="VisualServoModule does not expose the Follow lifecycle API.",
                        source="visual_servo",
                        blockers=["follow_lifecycle_unavailable"],
                    ),
                )

            def _cancel_active() -> dict[str, Any]:
                from gateway.routes.mode import restore_follow_standby_mode

                result = cancel_follow(
                    active_task_id,
                    active_session_id,
                    reason=reason,
                    request_id=request_id or "",
                    client_id=client_id,
                )
                payload = dict(result) if isinstance(result, dict) else {"accepted": False}
                payload.setdefault("status", str(payload.get("state") or "rejected"))
                payload.setdefault("stage", "submitted" if payload.get("accepted") is True else "rejected")
                payload.setdefault("mode", "follow")
                payload.setdefault("task_id", active_task_id)
                payload.setdefault("follow_task_id", active_task_id)
                if active_session_id:
                    payload.setdefault("product_session_id", active_session_id)
                if payload.get("accepted") is True:
                    restore_follow_standby_mode(
                        gw,
                        follow_task_id=active_task_id,
                        reason=reason or "visual_follow_stopped",
                    )
                return payload

            journal_body = CancelRequest(
                reason=reason,
                task_id=f"{active_session_id}:{active_task_id}" if active_session_id else active_task_id,
                request_id=request_id,
                client_id=client_id,
            )
            return await asyncio.to_thread(gw._run_control_command, command_name, journal_body, _cancel_active)

        def _noop_stop() -> dict[str, Any]:
            servo_port = getattr(gw, "servo_target", None)
            if servo_port is not None and callable(getattr(servo_port, "publish", None)):
                servo_port.publish("stop")
            return {
                "accepted": True,
                "status": "idle",
                "stage": "noop",
                "already_stopped": True,
                "mode": "stop",
                "servo_target": "stop",
            }

        journal_body = CancelRequest(
            reason=reason,
            task_id="follow:active",
            request_id=request_id,
            client_id=client_id,
        )
        return await asyncio.to_thread(gw._run_control_command, command_name, journal_body, _noop_stop)

    @app.post(
        "/api/v1/follow/stop_active",
        summary="Stop whichever Follow execution is currently active (mobile reconnect safe)",
        response_model=ControlCommandResponse,
        responses=CONTROL_COMMAND_ERROR_RESPONSES,
    )
    async def stop_active_follow(body: FollowStopActiveRequest | None = None):
        req = body if body is not None else FollowStopActiveRequest()
        modules = getattr(gw, "_all_modules", {}) or {}
        visual_servo = modules.get("VisualServoModule")
        if visual_servo is None:
            return command_service.rejected_response(
                "follow_stop_active",
                req,
                error="visual_servo_unavailable",
                message="VisualServoModule is not loaded in the current runtime profile.",
                detail=command_service.command_error_detail(
                    reason_code="visual_servo_unavailable",
                    reason="VisualServoModule is not loaded in the current runtime profile.",
                    source="gateway_modules",
                    blockers=["visual_servo_unavailable"],
                ),
            )
        get_status = getattr(visual_servo, "get_servo_status", None)
        current = get_status() if callable(get_status) else {}
        return await _stop_active_follow_task(
            visual_servo,
            current=current if isinstance(current, dict) else {},
            body=req,
            command_name="follow_stop_active",
        )

    @app.get(
        "/api/v1/follow/{follow_task_id}",
        summary="Read one Follow execution",
    )
    async def get_follow_task(follow_task_id: str, product_session_id: str):
        modules = getattr(gw, "_all_modules", {}) or {}
        visual_servo = modules.get("VisualServoModule")
        query = getattr(visual_servo, "get_follow_task", None)
        if not callable(query):
            return {
                "found": False,
                "follow_task_id": follow_task_id,
                "product_session_id": product_session_id,
                "reason": "follow_lifecycle_unavailable",
            }
        result = query(follow_task_id, product_session_id)
        return dict(result) if isinstance(result, dict) else {
            "found": False,
            "follow_task_id": follow_task_id,
            "product_session_id": product_session_id,
            "reason": "invalid_follow_task_view",
        }

    @app.get("/api/v1/follow/{follow_task_id}/selection", summary="Read the frame and candidates for operator confirmation")
    async def get_follow_selection(follow_task_id: str, product_session_id: str, refresh: bool = False):
        servo = (getattr(gw, "_all_modules", {}) or {}).get("VisualServoModule")
        if servo is None:
            return {"found": False, "reason": "visual_servo_unavailable"}
        return await asyncio.to_thread(servo.get_follow_selection, follow_task_id, product_session_id, refresh)

    @app.post("/api/v1/follow/{follow_task_id}/confirm", summary="Confirm the person selected by the operator")
    async def confirm_follow_target(follow_task_id: str, body: FollowTargetConfirmRequest):
        if body.follow_task_id != follow_task_id:
            raise HTTPException(422, detail={"reason": "follow_task_mismatch"})
        servo = (getattr(gw, "_all_modules", {}) or {}).get("VisualServoModule")
        if servo is None:
            return {"accepted": False, "reason": "visual_servo_unavailable"}

        def _confirm() -> dict[str, Any]:
            from gateway.routes.mode import ensure_follow_autonomy_mode, restore_follow_standby_mode

            was_auto = bool(getattr(gw, "_follow_auto_standby_mode", None))
            ok, err_code = ensure_follow_autonomy_mode(gw, follow_task_id=follow_task_id)
            if not ok:
                return {
                    "accepted": False,
                    "reason": err_code or "mode_switch_failed",
                    "follow_task_id": follow_task_id,
                    "product_session_id": body.product_session_id,
                }
            switched_here = not was_auto and bool(getattr(gw, "_follow_auto_standby_mode", None))
            result = servo.confirm_follow_target(
                follow_task_id, body.product_session_id, body.target_id,
                body.observation_sequence, body.request_id or "",
            )
            if switched_here and (not isinstance(result, dict) or result.get("accepted") is not True):
                restore_follow_standby_mode(
                    gw,
                    follow_task_id=follow_task_id,
                    reason="follow_confirm_rejected",
                )
            return result

        return await asyncio.to_thread(
            command_service.run_motion_guarded_command, "follow_confirm", body, _confirm,
        )

    @app.post(
        "/api/v1/follow/{follow_task_id}/cancel",
        summary="Cancel one Follow execution",
        response_model=ControlCommandResponse,
        responses=CONTROL_COMMAND_ERROR_RESPONSES,
    )
    async def cancel_follow_task(follow_task_id: str, body: FollowTaskCancelRequest):
        modules = getattr(gw, "_all_modules", {}) or {}
        visual_servo = modules.get("VisualServoModule")
        cancel_follow = getattr(visual_servo, "cancel_follow_task", None)
        if not callable(cancel_follow):
            return command_service.rejected_response(
                "follow_cancel",
                body,
                error="follow_lifecycle_unavailable",
                message="VisualServoModule does not expose the Follow lifecycle API.",
                detail=command_service.command_error_detail(
                    reason_code="follow_lifecycle_unavailable",
                    reason="VisualServoModule does not expose the Follow lifecycle API.",
                    source="visual_servo",
                    blockers=["follow_lifecycle_unavailable"],
                ),
            )

        def _cancel() -> dict[str, Any]:
            from gateway.routes.mode import restore_follow_standby_mode

            result = cancel_follow(
                follow_task_id,
                body.product_session_id,
                reason=body.reason,
                request_id=body.request_id or "",
                client_id=body.client_id,
            )
            payload = dict(result) if isinstance(result, dict) else {"accepted": False}
            payload.setdefault("status", str(payload.get("state") or "rejected"))
            payload.setdefault("stage", "submitted" if payload.get("accepted") is True else "rejected")
            payload.setdefault("mode", "follow")
            payload.setdefault("task_id", follow_task_id)
            if payload.get("accepted") is True:
                restore_follow_standby_mode(
                    gw,
                    follow_task_id=follow_task_id,
                    reason=body.reason or "visual_follow_stopped",
                )
            return payload

        journal_body = CancelRequest(
            reason=body.reason,
            task_id=f"{body.product_session_id}:{follow_task_id}",
            request_id=body.request_id,
            client_id=body.client_id,
        )
        return await asyncio.to_thread(gw._run_control_command, "follow_cancel", journal_body, _cancel)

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

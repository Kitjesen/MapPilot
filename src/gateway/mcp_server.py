"""LingTu MCP Server -Model Context Protocol for AI agent control.

Exposes robot capabilities as MCP tools so Claude/GPT can control the robot.
Standard MCP JSON-RPC 2.0 over HTTP POST /mcp.

Tools are auto-discovered from @skill methods on all system modules at
build() time via on_system_modules().  No hardcoded tool list -every
@skill automatically becomes an MCP tool with a JSON Schema derived from
the method signature and docstring.

Gateway usage::

    claude mcp add --transport http lingtu http://192.168.66.190:8090/mcp

Module host_builder usage::

    bp.add(MCPServerModule, port=8090)
"""

from __future__ import annotations

import inspect
import json
import logging
import os
import threading
import uuid
from typing import Any

from fastapi.responses import JSONResponse, Response

from gateway.maps.locations import upsert_location
from gateway.navigation.commands import CommandBoundaryError
from gateway.navigation.status import build_navigation_status
from gateway.schemas import InstructionRequest, LocationUpsertRequest
from gateway.services.control_commands import ControlCommandService
from gateway.services.instructions import is_safe_instruction_control, submit_instruction
from gateway.services.media_status import build_camera_status
from gateway.services.native_control import estop as native_estop
from gateway.services.robot_tools import camera_snapshot
from runtime.module import Module, skill
from runtime.msgs.nav import Odometry
from runtime.msgs.semantic import SceneGraph
from runtime.registry import register
from runtime.skills import discover_skills
from runtime.status_provider import RuntimeStatusProvider
from runtime.stream import In, Out

logger = logging.getLogger(__name__)

MCP_PROTOCOL_VERSION = "2025-11-25"
_BUILTIN_FALLBACK_TOOLS = frozenset({"emergency_stop", "send_instruction"})


def _motion_tools_blocked(status: dict[str, Any] | None) -> bool:
    try:
        return (
            status["task"]["state"] == "UNKNOWN"
            or status["goal_admission"]["state"] != "ACCEPTING"
            or status["control"]["authority"] in {"OPERATOR", "UNKNOWN"}
            or status["control"]["resume_required"] is not False
            or status["motion"]["permission"] != "CLEAR"
            or status["motion"]["observation"] == "UNKNOWN"
            or status["motion"]["stop_confirmation"] == "UNKNOWN"
        )
    except (KeyError, TypeError):
        return True


# ---------------------------------------------------------------------------
# JSON-RPC 2.0 helpers
# ---------------------------------------------------------------------------


def _ok(req_id: Any, result: Any) -> dict:
    return {"jsonrpc": "2.0", "id": req_id, "result": result}


def _text(req_id: Any, value: Any, *, output_schema: dict | None = None) -> dict:
    if output_schema is not None and not isinstance(value, dict):
        if not isinstance(value, str):
            raise TypeError("declared object output must return an object or JSON object string")
        try:
            value = json.loads(value)
        except json.JSONDecodeError as exc:
            raise ValueError("declared object output returned invalid JSON") from exc
        if not isinstance(value, dict):
            raise TypeError("declared object output returned non-object JSON")
    images: list[dict[str, str]] = []
    structured = None
    display_value = value
    if isinstance(value, dict):
        display_value = dict(value)
        for key in ("image_data_url", "image_data_urls"):
            raw = display_value.pop(key, None)
            values = [raw] if isinstance(raw, str) else raw if isinstance(raw, list) else []
            for item in values:
                if not isinstance(item, str) or not item.startswith("data:image/") or "," not in item:
                    continue
                header, data = item.split(",", 1)
                if ";base64" not in header or not data:
                    continue
                mime = header[5:].split(";", 1)[0]
                if mime not in {"image/jpeg", "image/png", "image/webp"}:
                    continue
                images.append({"type": "image", "data": data, "mimeType": mime})
        structured = display_value
    text = json.dumps(display_value, ensure_ascii=False) if isinstance(display_value, (dict, list)) else str(display_value)
    result = {"content": [{"type": "text", "text": text}, *images]}
    if structured is not None:
        result["structuredContent"] = structured
    return _ok(req_id, result)


def _tool_error(req_id: Any, text: str) -> dict:
    return _ok(req_id, {"content": [{"type": "text", "text": str(text)}], "isError": True})


def _error(req_id: Any, code: int, msg: str) -> dict:
    return {"jsonrpc": "2.0", "id": req_id, "error": {"code": code, "message": msg}}


# ---------------------------------------------------------------------------
# MCPServerModule
# ---------------------------------------------------------------------------


@register("mcp", "server", description="MCP server for AI agent robot control")
class MCPServerModule(Module, layer=6):
    """MCP Server -exposes every robot @skill as an AI-callable tool.

    Tools are discovered at build() time via on_system_modules().
    No static list -modules register their own capabilities through @skill.

    Built-in system tools (get_health, list_modules, get_config) are
    implemented as @skill methods on this module so they appear automatically.
    """

    # -- receive telemetry for read-only queries ----------------------------
    odometry: In[Odometry]
    scene_graph: In[SceneGraph]

    # -- outgoing commands --------------------------------------------------
    instruction: Out[str]
    mode_cmd: Out[str]

    def __init__(
        self,
        port: int = 8090,
        host: str = "0.0.0.0",
        require_api_key: bool | None = None,
        **kw,
    ):
        super().__init__(**kw)
        self._port = port
        self._host = host
        self._require_api_key = require_api_key
        self._server_thread: threading.Thread | None = None
        self._server: Any | None = None
        self._stop_event = threading.Event()
        self._server_error: str | None = None
        self._lifecycle_lock = threading.RLock()
        self._stopping = False

        # Cached telemetry (written by subscriptions)
        self._odom: dict | None = None
        self._sg_json: str = "{}"

        # Injected by the Host after module startup.
        self._system_handle = None
        self._runtime_status_provider: RuntimeStatusProvider | None = None

        # Populated by on_system_modules() -all @skill across all modules
        self._tool_registry: dict[str, Any] = {}  # func_name ->bound method
        self._tool_list: list[dict] = []  # MCP tool descriptors
        self._all_modules: dict[str, Any] = {}

        # Memory / perception module references (for built-in query tools)
        self._tagged_locations_mod = None
        self._vector_memory_mod = None
        self._episodic_mod = None
        self._nav_commands = None

    # -- lifecycle ----------------------------------------------------------

    def set_system_handle(self, handle: Any) -> None:
        """Inject SystemHandle so get_health / list_modules work."""
        self._system_handle = handle

    def _capabilities_payload(self) -> dict[str, Any]:
        gateway = (self._all_modules or {}).get("GatewayModule")
        navigation_status = build_navigation_status(gateway) if gateway is not None else None
        tool_names = [tool["name"] for tool in self._tool_list]
        return {
            "schema_version": 1,
            "server": "lingtu-mcp",
            "protocol_version": MCP_PROTOCOL_VERSION,
            "tools_available": len(tool_names),
            "tool_names": sorted(tool_names),
            "navigation_status": navigation_status,
            "motion_tools_blocked": _motion_tools_blocked(navigation_status),
            "has_system_handle": self._system_handle is not None,
            "tool_timeout_s": float(os.environ.get("LINGTU_MCP_TOOL_TIMEOUT_S", "10")),
        }

    def set_runtime_status_provider(self, provider: RuntimeStatusProvider) -> None:
        """Inject read-only runtime diagnostics without SystemHandle ownership."""
        self._runtime_status_provider = provider

    def on_system_modules(self, modules: dict[str, Any]) -> None:
        """Auto-discover every @skill method from every running module.

        Called by HostBuilder.build() after all modules are instantiated.
        Builds _tool_list (MCP descriptors) and _tool_registry (call table).
        """
        self._all_modules = modules
        self._nav_commands = modules.get("nav.commands")
        # Grab module references for built-in tools
        self._tagged_locations_mod = modules.get("TaggedLocationsModule")
        self._vector_memory_mod = modules.get("VectorMemoryModule")
        self._episodic_mod = modules.get("EpisodicMemoryModule")

        self._tool_registry, self._tool_list = discover_skills(
            modules,
            fallback_owner=self,
            fallback_names=_BUILTIN_FALLBACK_TOOLS,
        )

        logger.info(
            "MCP: %d tools from %d modules",
            len(self._tool_list),
            len(modules),
        )

    def setup(self) -> None:
        self.odometry.subscribe(self._on_odom)
        self.scene_graph.subscribe(self._on_sg)

    def start(self) -> None:
        with self._lifecycle_lock:
            if self._closed:
                raise RuntimeError("MCPServerModule cannot be restarted after stop")
            if self._stopping:
                raise RuntimeError("MCPServerModule cannot be started while stopping")

            thread = self._server_thread
            if thread is not None and thread.is_alive():
                logger.debug("MCP server thread already running")
                return

            self._stop_event.clear()
            self._server_error = None
            stop_event = self._stop_event
            thread = threading.Thread(
                target=self._run_server,
                args=(stop_event,),
                daemon=True,
                name="mcp-server",
            )
            self._server_thread = thread
            try:
                thread.start()
            except Exception:
                self._server_thread = None
                raise
            super().start()

        logger.info("MCP server thread starting on %s:%d", self._host, self._port)

    def stop(self) -> None:
        with self._lifecycle_lock:
            self._stopping = True
            self._stop_event.set()
            server = self._server
            thread = self._server_thread

        try:
            if server is not None:
                try:
                    server.should_exit = True
                except Exception:
                    logger.debug("failed to signal MCP uvicorn shutdown", exc_info=True)

            current = threading.current_thread()
            if thread is not None and thread is not current and thread.is_alive():
                thread.join(timeout=2.0)

            with self._lifecycle_lock:
                if self._server_thread is thread:
                    if thread is None or not thread.is_alive():
                        self._server_thread = None
                    elif thread is not current:
                        logger.warning("MCP server thread did not stop within timeout")
        finally:
            try:
                super().stop()
            finally:
                with self._lifecycle_lock:
                    self._stopping = False

    # -- subscription callbacks --------------------------------------------

    def _on_odom(self, odom: Odometry) -> None:
        self._odom = {
            "x": odom.x,
            "y": odom.y,
            "z": getattr(odom, "z", 0.0),
            "yaw": odom.yaw,
            "vx": odom.vx,
            "vy": odom.vy,
            "ts": odom.ts,
        }

    def _on_sg(self, sg: SceneGraph) -> None:
        self._sg_json = sg.to_json() if hasattr(sg, "to_json") else str(sg)

    # -- built-in @skill tools (system + perception read) ------------------

    @skill
    def get_health(self) -> str:
        """Return full system health: modules, connections, message counts."""
        if self._runtime_status_provider is not None:
            return json.dumps(self._runtime_status_provider.health(), default=str)
        if self._system_handle is None:
            return json.dumps({"error": "system handle not yet injected"})
        return json.dumps(self._system_handle.health(), default=str)

    @skill
    def list_modules(self) -> str:
        """List all deployed modules with layer, port counts, and running state."""
        if self._runtime_status_provider is not None:
            module_items = self._runtime_status_provider.modules.items()
        elif self._system_handle is not None:
            module_items = self._system_handle.modules.items()
        else:
            return json.dumps({"error": "system handle not yet injected"})
        modules = {}
        for n, m in module_items:
            modules[n] = {
                "layer": getattr(m, "layer", getattr(type(m), "_layer", None)),
                "running": bool(getattr(m, "running", False)),
                "ports_in": list(getattr(m, "ports_in", {}).keys()),
                "ports_out": list(getattr(m, "ports_out", {}).keys()),
            }
        return json.dumps({"modules": modules})

    @skill
    def get_config(self) -> str:
        """Return robot driver limits, geometry, and safety thresholds."""
        try:
            from runtime.config import get_config

            cfg = get_config()
            return json.dumps(
                {
                    "speed": {
                        "max_linear": cfg.speed.max_linear,
                        "max_angular": cfg.speed.max_angular,
                    },
                    "geometry": {
                        "height": cfg.geometry.vehicle_height,
                        "width": cfg.geometry.vehicle_width,
                        "length": cfg.geometry.vehicle_length,
                    },
                    "safety": {
                        "stop_distance": cfg.safety.stop_distance,
                        "tilt_limit_deg": cfg.safety.tilt_limit_deg,
                        "obstacle_height_thre": cfg.safety.obstacle_height_thre,
                    },
                }
            )
        except Exception as exc:
            return json.dumps({"error": str(exc)})

    @skill(
        description="Capture one fresh JPEG from the selected robot camera. Returns an MCP image content block when a frame is available; a configured source without a fresh frame is an explicit failure.",
        output_schema={"type": "object", "properties": {
            "success": {"type": "boolean"}, "sensor": {"type": "string"},
            "received_at_s": {"type": "number"}, "error": {"type": "string"},
            "note": {"type": "string"}}, "required": ["success"]},
        read_only=True,
    )
    def capture_camera(self) -> dict:
        """Capture one robot-camera JPEG through the Gateway camera owner."""
        gateway = (self._all_modules or {}).get("GatewayModule")
        if gateway is None:
            return {"success": False, "error": "camera_gateway_unavailable"}
        return camera_snapshot(gateway)

    @skill(
        description="Read camera and video readiness without opening a stream or changing camera settings.",
        output_schema={"type": "object", "properties": {"success": {"type": "boolean"}, "status": {"type": "object"}}, "required": ["success"]},
        read_only=True,
    )
    def get_camera_status(self) -> dict:
        """Return camera source and video pipeline status."""
        gateway = (self._all_modules or {}).get("GatewayModule")
        if gateway is None:
            return {"success": False, "error": "camera_gateway_unavailable"}
        return {"success": True, "status": build_camera_status(gateway)}

    @skill
    def get_robot_position(self) -> str:
        """Return the robot's current position (x, y, z) and yaw in map frame."""
        return json.dumps(self._odom or {"error": "no odometry yet"})

    @skill
    def get_scene_graph(self) -> str:
        """Return the current flat or hierarchical scene graph snapshot."""
        return self._sg_json

    @skill
    def detect_objects(self, query: str) -> str:
        """Search the current scene for objects matching *query* (case-insensitive)."""
        q = query.lower()
        try:
            sg = json.loads(self._sg_json)
            matches = [o for o in sg.get("objects", []) if q in o.get("label", "").lower()]
            return json.dumps({"query": q, "matches": matches, "count": len(matches)})
        except Exception as e:
            logger.warning("scene graph JSON parse failed: %s", e)
            return json.dumps({"query": q, "matches": [], "count": 0})

    @skill(output_schema={"type": "object"}, read_only=True)
    def query_memory(
        self, query: str, snapshot_id: str = "", after: str = "", as_of: float | None = None,
        similar_to: str = "", timeline: bool = False, since: float | None = None, site: str = "",
        relative: str = "", detail: bool = False, exclude_sites: list[str] | None = None, all_frames: bool = False,
        relations: bool = False,
    ) -> str:
        """Read photos or use timeline to trace changes, optionally by site or snapshot_id.
        all_frames returns all retained event photos in the interval, six per page, including those omitted by the summary.
        since and as_of are inclusive Unix seconds. A photo before since can select sites.
        relative=before/through/after filters around snapshot_id. Only through includes it.
        after is a page cursor. similar_to ranks full images, or crops when site is provided.
        Crop matches are candidates only. exclude_sites removes records from this search.
        An indexing response reports work in progress. Repeat the same search for complete results.
        detail with snapshot_id and site opens the captured object crop instead of a timeline.
        relations=True returns temporal spatial relations (on/left_of/right_of/near) with active/ended status.
        A surface can narrow a clearance interval without identifying the original object.
        """
        results: list[dict[str, Any]] = []
        memory = getattr(self._all_modules.get("SemanticPlannerModule"), "world_memory", None)
        history = memory.recall(
            query, snapshot_id=snapshot_id, after=after, as_of=as_of, similar_to=similar_to,
            timeline=timeline, since=since, site=site, relative=relative, detail=detail, exclude_sites=exclude_sites or (),
            all_frames=all_frames, relations=relations,
        ) if memory is not None else {}
        if (timeline or all_frames or site or relative or detail or exclude_sites or relations or since is not None
                or snapshot_id or after or similar_to or as_of is not None):
            return json.dumps(history or {"error": "snapshot_unavailable", "views": []})

        vm = self._vector_memory_mod
        if vm and hasattr(vm, "query_location"):
            try:
                r = vm.query_location(query)
                r = json.loads(r) if isinstance(r, str) else r
                vector_navigable = (
                    r.get("navigable") is True
                    and r.get("semantic_encoder_ready") is True
                    and r.get("degraded") is False
                )
                if vector_navigable:
                    for hit in r.get("results", [])[:3]:
                        if hit.get("navigable") is not True:
                            continue
                        observer = [hit["x"], hit["y"], hit.get("z", 0.0)]
                        results.append(
                            {
                                "source": "vector",
                                "position": observer,
                                "observed_from": observer,
                                "ts": hit.get("ts"),
                                "sequence": hit.get("sequence"),
                                "frame_id": hit.get("frame_id"),
                                "map_id": hit.get("map_id"),
                                "map_content_epoch": hit.get("map_content_epoch"),
                                "score": hit.get("score", 0),
                                "labels": hit.get("labels", ""),
                                "navigable": True,
                            }
                        )
                elif r.get("found"):
                    best = r.get("best") or {}
                    results.append(
                        {
                            "source": "vector",
                            "query_only": True,
                            "navigable": False,
                            "reason": "vector_memory_not_safe_for_navigation",
                            "encoder_type": r.get("encoder_type", "unknown"),
                            "labels": best.get("labels", ""),
                            "score": best.get("score", 0),
                        }
                    )
            except Exception as e:
                logger.debug("vector memory query failed: %s", e)

        em = self._episodic_mod
        if em and hasattr(em, "memory"):
            try:
                for r in em.memory.query_by_text(query, top_k=3):
                    observer = r.position.tolist()
                    results.append(
                        {
                            "source": "episodic",
                            "label": ", ".join(r.labels),
                            "labels": r.labels,
                            "position": observer,
                            "observed_from": observer,
                            "ts": r.timestamp,
                            "sequence": r.sequence,
                            "map_id": r.map_id,
                            "map_content_epoch": r.content_epoch,
                            "query_only": True,
                        }
                    )
            except Exception as e:
                logger.debug("episodic memory query failed: %s", e)

        if memory is not None:
            for item in results:
                view = memory.match_snapshot(item)
                if view is not None:
                    item["snapshot_id"] = view.snapshot_id
                    if item.get("navigable") and not memory.can_revisit(view, query):
                        item.update(navigable=False, query_only=True, reason="site_changed")

        tl = self._tagged_locations_mod
        if tl and hasattr(tl, "store"):
            try:
                match = tl.store.query_fuzzy(query)
                if match:
                    results.append(
                        {
                            "source": "tagged",
                            "label": match["name"],
                            "position": match["position"],
                        }
                    )
            except Exception as e:
                logger.debug("tagged location query failed: %s", e)

        return json.dumps({**history, "query": query, "results": results, "count": len(results)})

    @skill
    def list_tagged_locations(self) -> str:
        """List all named locations tagged by the robot or user."""
        tl = self._tagged_locations_mod
        locs = tl.store.list_all() if (tl and hasattr(tl, "store")) else []
        return json.dumps({"locations": locs})

    @skill
    def tag_location(self, name: str) -> str:
        """Save the robot's current position under *name* for future navigation."""
        gateway = (self._all_modules or {}).get("GatewayModule")
        if gateway is None:
            return json.dumps({"ok": False, "error": "location_service_unavailable"})
        try:
            body = LocationUpsertRequest(name=name, use_current_pose=True, source="mcp", client_id="mcp")
        except ValueError as exc:
            return json.dumps({"ok": False, "error": "invalid_location", "message": str(exc)})
        result = upsert_location(gateway, body, path_name=None)
        payload = json.loads(result.body) if isinstance(result, JSONResponse) else result
        if payload.get("ok") is not True:
            return json.dumps(payload)
        entry = gateway._tagged_loc_module.store.query(body.name)
        return json.dumps({"tagged": name, "position": entry})

    @skill
    def navigate_to_object(self, instruction: str) -> str:
        """Navigate to a described object or place using semantic understanding."""
        return self._submit_instruction_tool("navigate_to_object", instruction)

    @skill(
        description=(
            "Submit a natural-language task to the Agent when it is loaded. Retain run_id and query "
            "get_agent_status; cancel_agent_task(run_id) cancels that run only. Admission is not execution success. "
            "A Host without Agent uses its semantic instruction stream."
        ),
        parameters={"text": "Robot task or current-task control instruction.",
                    "run_id": "Optional current Agent run identity; stale controls are rejected.",
                    "control_only": "Reject any instruction that would start a new task."},
        read_only=False,
    )
    def send_instruction(self, text: str, run_id: str = "", control_only: bool = False) -> str:
        """Send a natural language instruction to the semantic planner."""
        return self._submit_instruction_tool("send_instruction", text, run_id, control_only)

    def _submit_instruction_tool(
        self, tool_name: str, text: str, run_id: str = "", control_only: bool = False,
    ) -> str:
        instruction = str(text or "").strip()
        if not instruction:
            return json.dumps(
                {
                    "ok": False,
                    "accepted": False,
                    "error": "invalid_instruction",
                    "message": "instruction text must not be blank",
                    "execution_confirmed": False,
                    "motor_confirmed": False,
                }
            )

        request_id = f"mcp-{tool_name}-{uuid.uuid4().hex}"
        body = InstructionRequest(
            text=instruction,
            request_id=request_id,
            client_id="mcp",
            run_id=run_id,
            control_only=control_only,
        )
        gateway = (self._all_modules or {}).get("GatewayModule")

        if gateway is None:
            payload = submit_instruction(self, instruction, run_id, control_only)
            payload.update(tool=tool_name, request_id=request_id, client_id="mcp")
            if payload["accepted"] and payload["operation"] == "start":
                payload["status"] = "submitted"
                if payload["executor"] != "agent":
                    payload["stage"] = "host_submitted"
            return json.dumps(payload, ensure_ascii=False)

        command_service = ControlCommandService(gateway)

        def _submit() -> dict[str, Any]:
            payload = submit_instruction(gateway, instruction, run_id, control_only)
            payload["tool"] = tool_name
            if payload["accepted"] and payload["operation"] == "start":
                payload["status"] = "submitted"
            return payload

        if control_only or is_safe_instruction_control(gateway, instruction):
            result = gateway._run_control_command("instruction", body, _submit)
        else:
            result = command_service.run_motion_guarded_command("instruction", body, _submit)
        if isinstance(result, JSONResponse):
            payload = json.loads(result.body.decode("utf-8"))
            payload.setdefault("execution_confirmed", False)
            payload.setdefault("motor_confirmed", False)
            payload.setdefault("tool", tool_name)
            return json.dumps(payload)
        receipt = dict(result)
        command = receipt.get("command")
        command_accepted = isinstance(command, dict) and command.get("accepted") is True
        accepted = receipt.get("ok") is True and command_accepted
        receipt["ok"] = accepted
        receipt["accepted"] = accepted
        if not accepted:
            receipt.setdefault("error", "invalid_command_ack")
            receipt.setdefault("message", "Gateway returned an invalid instruction acknowledgement.")
            receipt["status"] = "rejected"
        receipt.setdefault("execution_confirmed", False)
        receipt.setdefault("motor_confirmed", False)
        if accepted:
            receipt.setdefault("status", "submitted")
        return json.dumps(receipt)

    @skill
    def emergency_stop(self) -> str:
        """Emergency stop -immediately halts all robot motion."""
        return self._publish_estop("emergency_stopped")

    def _publish_estop(self, status: str) -> str:
        wrote_native = native_estop(self, "mcp_emergency_stop")
        if not wrote_native:
            raise CommandBoundaryError("native emergency-stop boundary is unavailable")
        return json.dumps(
            {
                "ok": True,
                "accepted": True,
                "status": status,
                "control_boundary": "native_estop",
                "stage": "native_command_ack",
                "motor_confirmed": False,
            }
        )

    @skill
    def set_mode(self, mode: str) -> str:
        """Set robot operating mode: manual | autonomous | estop."""
        if mode not in ("manual", "autonomous", "estop"):
            return json.dumps({"error": f"invalid mode: {mode!r}"})
        stage = "local_mode_published"
        if mode == "estop":
            wrote_native = native_estop(self, "mcp_mode_estop")
            if not wrote_native:
                raise CommandBoundaryError("native emergency-stop boundary is unavailable")
            stage = "native_command_ack"
        self.mode_cmd.publish(mode)
        return json.dumps(
            {
                "ok": True,
                "accepted": True,
                "mode": mode,
                "stage": stage,
                "motor_confirmed": False,
            }
        )

    # -- FastAPI + MCP JSON-RPC endpoint -----------------------------------

    def _run_server(
        self,
        stop_event: threading.Event | None = None,
    ) -> bool:
        stop_event = stop_event if stop_event is not None else self._stop_event
        server = None
        current = threading.current_thread()
        self._server_error = None
        try:
            import uvicorn
            from fastapi import FastAPI
            from fastapi.middleware.cors import CORSMiddleware
            from fastapi.responses import JSONResponse, Response
        except ImportError:
            self._server_error = "FastAPI or uvicorn is not installed"
            with self._lifecycle_lock:
                if self._server_thread is current:
                    self._server_thread = None
            logger.error("FastAPI not installed -run: pip install fastapi uvicorn")
            return False

        cors_origins = os.environ.get(
            "LINGTU_CORS_ORIGINS",
            "http://localhost:5050,http://127.0.0.1:5050",
        ).split(",")
        app = FastAPI(title="LingTu MCP Server")
        app.add_middleware(CORSMiddleware, allow_origins=cors_origins, allow_methods=["*"], allow_headers=["*"])
        from gateway.auth import APIKeyMiddleware

        require_key = (
            self._require_api_key
            if self._require_api_key is not None
            else self._host not in {"127.0.0.1", "localhost", "::1"}
        )
        app.add_middleware(APIKeyMiddleware, require_key=require_key)
        mcp = self

        @app.post("/mcp")
        async def mcp_endpoint(request: dict):
            method = request.get("method", "")
            params = request.get("params") or {}
            req_id = request.get("id")

            if req_id is None:
                return Response(status_code=204)

            if method == "initialize":
                return JSONResponse(
                    _ok(
                        req_id,
                        {
                            "protocolVersion": MCP_PROTOCOL_VERSION,
                            "capabilities": {"tools": {}},
                            "serverInfo": {"name": "lingtu", "version": "2.0.0"},
                        },
                    )
                )

            if method == "notifications/initialized":
                return Response(status_code=204)

            if method == "tools/list":
                return JSONResponse(_ok(req_id, {"tools": mcp._tool_list}))

            if method == "tools/call":
                if not isinstance(params, dict):
                    return JSONResponse(_error(req_id, -32602, "tools/call params must be an object"))
                name = params.get("name", "")
                args = params.get("arguments", {})
                if not isinstance(name, str) or not name:
                    return JSONResponse(_error(req_id, -32602, "Tool name must be a non-empty string"))
                if not isinstance(args, dict):
                    return JSONResponse(_error(req_id, -32602, "Tool arguments must be an object"))
                fn = mcp._tool_registry.get(name)
                if fn is None:
                    return JSONResponse(_error(req_id, -32602, f"Unknown tool: {name!r}"))
                try:
                    inspect.signature(fn).bind(**args)
                except (TypeError, ValueError) as exc:
                    return JSONResponse(
                        _error(
                            req_id,
                            -32602,
                            f"Invalid arguments for tool {name!r}: {exc}",
                        )
                    )
                try:
                    import asyncio as _aio

                    # Run tool in thread with timeout to prevent blocking
                    tool_timeout_s = float(os.environ.get("LINGTU_MCP_TOOL_TIMEOUT_S", "10"))
                    result = await _aio.wait_for(
                        _aio.get_running_loop().run_in_executor(None, lambda: fn(**args)),
                        timeout=tool_timeout_s,
                    )
                    tool = next((item for item in mcp._tool_list if item["name"] == name), {})
                    return JSONResponse(
                        _text(
                            req_id,
                            result if result is not None else "Done.",
                            output_schema=tool.get("outputSchema"),
                        )
                    )
                except _aio.TimeoutError:
                    logger.warning("MCP tool timeout: %s (exceeded %ss)", name, tool_timeout_s)
                    return JSONResponse(_tool_error(req_id, f"Tool {name!r} timed out after {tool_timeout_s}s."))
                except Exception:
                    logger.exception("MCP tool error: %s", name)
                    return JSONResponse(_tool_error(req_id, f"Tool {name!r} failed."))

            return JSONResponse(_error(req_id, -32601, f"Unknown method: {method}"))

        @app.get("/health")
        async def health():
            return {
                "status": "ok",
                "tools": len(mcp._tool_list),
                "port": mcp._port,
                "has_handle": mcp._system_handle is not None,
            }

        @app.get("/capabilities")
        async def capabilities():
            """Capability negotiation endpoint for AI agents.

            Returns available tools grouped by category, along with
            system state that affects tool availability.
            """
            return mcp._capabilities_payload()

        try:
            ws_protocols = getattr(getattr(uvicorn, "config", None), "WS_PROTOCOLS", ())
            ws_impl = "websockets-sansio" if "websockets-sansio" in ws_protocols else "auto"
            config = uvicorn.Config(
                app,
                host=self._host,
                port=self._port,
                log_level="warning",
                ws=ws_impl,
            )
            server = uvicorn.Server(config)
            with self._lifecycle_lock:
                self._server = server
            if stop_event.is_set():
                server.should_exit = True
            server.run()

            if bool(getattr(server, "should_exit", False)) or bool(getattr(server, "force_exit", False)):
                return True

            message = "uvicorn returned without shutdown signal"
            self._server_error = message
            logger.error("MCP %s", message)
            return False
        except SystemExit as exc:
            self._server_error = f"SystemExit: {exc}"
            logger.error("MCP uvicorn exited during startup: %s", exc)
            return False
        except Exception as exc:
            self._server_error = f"{type(exc).__name__}: {exc}"
            logger.exception("MCP uvicorn crashed")
            return False
        finally:
            with self._lifecycle_lock:
                if server is not None and self._server is server:
                    self._server = None
                if self._server_thread is current:
                    self._server_thread = None

    # -- Module health summary ---------------------------------------------

    def health(self) -> dict[str, Any]:
        with self._lifecycle_lock:
            thread = self._server_thread
            server = self._server
            thread_alive = bool(thread is not None and thread.is_alive())
            server_started = bool(getattr(server, "started", False))

        info = super().port_summary()
        info["mcp"] = {
            "port": self._port,
            "tools": len(self._tool_list),
            "has_handle": self._system_handle is not None,
            "thread_alive": thread_alive,
            "server_started": server_started,
            "stop_requested": self._stop_event.is_set(),
            "stopping": self._stopping,
            "last_error": self._server_error,
        }
        return info

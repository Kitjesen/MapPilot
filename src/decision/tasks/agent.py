"""Tool-calling loop used by SemanticPlannerModule."""

from __future__ import annotations

import asyncio
import json
import logging
import math
import time
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any

from decision.semantic_navigation.agentic_harness import camera_pose_from_robot
from decision.tasks.world_tools import WORLD_INTERFACE_TOOLS, ToolVisualOutput
from decision.vision.vlm_scene import encode_image_b64
from runtime.msgs.numpy_compat import np

logger = logging.getLogger(__name__)

# Built-in tools (always available, not from @skill discovery)
_BUILTIN_TOOLS = [
    {
        "type": "function",
        "function": {
            "name": "done",
            "description": "Finish the task, reporting whether it succeeded or could not be completed.",
            "parameters": {
                "type": "object",
                "properties": {
                    "summary": {"type": "string", "description": "Task completion summary"},
                    "success": {"type": "boolean", "description": "False if the task could not be completed"},
                },
                "required": ["summary", "success"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "describe_scene",
            "description": (
                "Ask the VLM to describe what the robot camera currently sees. "
                "Use this when you need to understand the visual environment - "
                "e.g. 'what room am I in.', 'is there a path ahead.'."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "context": {
                        "type": "string",
                        "description": "Optional hint about what the robot is trying to do",
                    },
                },
                "required": [],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "assess_situation",
            "description": (
                "Ask the VLM whether what the robot currently sees is useful for "
                "reaching a specific goal. Returns whether the view is relevant, "
                "a suggestion for the next action, and visible obstacles."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "goal": {
                        "type": "string",
                        "description": "The navigation goal to assess against the current view",
                    },
                },
                "required": ["goal"],
            },
        },
    },
]

_PLANNER_HANDLER_TOOLS = [
    {
        "type": "function",
        "function": {
            "name": "navigate_to",
            "description": "Navigate to map coordinates in the global frame.",
            "parameters": {
                "type": "object",
                "properties": {
                    "x": {"type": "number", "description": "Target x position in meters"},
                    "y": {"type": "number", "description": "Target y position in meters"},
                    "z": {
                        "type": "number",
                        "description": "Optional target z position in meters; omit to stay on the current floor",
                    },
                    "yaw": {
                        "type": "number",
                        "description": "Optional heading in radians",
                        "default": 0.0,
                    },
                },
                "required": ["x", "y"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "navigate_to_object",
            "description": "Resolve and navigate toward an object label from the current scene graph.",
            "parameters": {
                "type": "object",
                "properties": {
                    "label": {"type": "string", "description": "Object label to navigate toward"},
                },
                "required": ["label"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "detect_object",
            "description": "Check whether an object label is visible in the current scene graph.",
            "parameters": {
                "type": "object",
                "properties": {
                    "label": {"type": "string", "description": "Object label to search for"},
                },
                "required": ["label"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "plan_search",
            "description": (
                "Read earlier attempts and independent visits for one object. Returns the next evidence to inspect. "
                "Pass snapshot_id and site after reviewing a detection. No movement or current confirmation."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "target": {"type": "string", "minLength": 1, "description": "Object phrase with modifiers."},
                    "snapshot_id": {"type": "string"},
                    "site": {"type": "string"},
                    "other_snapshot_id": {"type": "string", "description": "Second detection for an identity question."},
                    "other_site": {"type": "string"},
                    "run_id": {"type": "string", "description": "Restrict past attempts to this Agent run."},
                },
                "required": ["target"],
                "additionalProperties": False,
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "query_memory",
            "description": (
                "Review earlier camera views without moving. Inspect the images even if label_match is false. "
                "Cite snapshot_id and time. observed_from is the robot's old viewpoint. "
                "For changes, use timeline=true with a short object phrase. Read events in capture order. "
                "change_window bounds the observed change, not the exact moment of movement. "
                "A surface supports geometry only. Clear means that sampled location was empty. "
                "comparison.distance_m measures separation of two observations. Never infer travel from it. "
                "last_occlusion separates detections at a site without proving the object stayed the same. "
                "Blocked, partial, unknown or unconfirmed surfaces do not establish absence. "
                "A similar object at a different location may be a different instance. "
                "If indexing is returned, images are being prepared. Report progress, not absence. "
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "text": {"type": "string", "description": "Natural-language memory query"},
                    "snapshot_id": {"type": "string", "description": "Open a photo, or focus on its sites. In a timeline the reference may predate since."},
                    "timeline": {"type": "boolean", "description": "Return chronological key evidence instead of similarity ranking. Omit similar_to."},
                    "all_frames": {"type": "boolean", "description": "Expand the timeline to all retained detection and review photos within the filters, six per page. Omit detail and similar_to."},
                    "site": {"type": "string", "description": "Trace a single site from an earlier evidence entry, even among identical objects."},
                    "since": {"type": "number", "description": "Trace changes starting at this inclusive Unix timestamp in seconds."},
                    "detail": {"type": "boolean", "description": "With snapshot_id and site, open a direct detection crop. Omit timeline, relative, after, since and similar_to."},
                    "relative": {"type": "string", "enum": ["before", "through", "after"],
                                 "description": "Refine an earlier answer around snapshot_id. Only through includes that capture. Set site to pick a single region."},
                    "after": {"type": "string", "description": "Pagination only. Use next_after with the same filters."},
                    "as_of": {"type": "number", "description": "Only include captures through this Unix timestamp in seconds."},
                    "similar_to": {"type": "string", "description": "Use this photo ID instead of snapshot_id. With site, rank other records by a detection crop. The first image is the example. Further images are candidates in view order, never proof of identity."},
                    "exclude_sites": {"type": "array", "items": {"type": "string"},
                                      "description": "For similar_to with site, exclude the records the user rejected in this search."},
                    "relations": {"type": "boolean",
                                  "description": "Include grounded temporal spatial relations (on, under, left_of, right_of, near) as of as_of."},
                    "support_surfaces": {"type": "boolean",
                                         "description": "Inspect retained high-resolution crops of visited support surfaces (desks/tables/shelves) for unlabelled small items."},
                },
                "required": ["text"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "tag_location",
            "description": "Tag the robot's current location with a name.",
            "parameters": {
                "type": "object",
                "properties": {
                    "name": {"type": "string", "description": "Tag name to assign"},
                },
                "required": ["name"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "say",
            "description": "Emit a short spoken or logged message for the operator.",
            "parameters": {
                "type": "object",
                "properties": {
                    "text": {"type": "string", "description": "Message to say"},
                },
                "required": ["text"],
            },
        },
    },
]

# Motion aliases still use the planner's owned handlers, never discovered drivers.
_PLANNER_HANDLER_TOOLS.extend([
    {"type": "function", "function": {
        "name": "navigate_to_deg", "description": "Navigate to map coordinates with a heading in degrees.",
        "parameters": {"type": "object", "properties": {
            "x": {"type": "number"}, "y": {"type": "number"}, "z": {"type": "number"},
            "yaw_deg": {"type": "number", "default": 0.0}}, "required": ["x", "y"]}}},
    {"type": "function", "function": {
        "name": "find_object", "description": (
            "Find and visually verify the described object. Pass the full structural, scale, tier, color, "
            "and category modifiers from the task (e.g. 'orange warehouse storage rack', never drop 'warehouse' or 'tall'). "
            "The result is a JSON execution record; admission, arrival, and visual confirmation are separate states."
        ),
        "parameters": {"type": "object", "properties": {
            "target": {"type": "string"},
            "snapshot_id": {"type": "string", "description": (
                "Optional camera viewpoint to revisit, independent of the selected object. "
                "Never pass a view solely because a similarity search ranked it first."
            )},
            "reference": {
                "type": "object", "description": "Original detection chosen by the user. Keep it when changing views.",
                "properties": {"snapshot_id": {"type": "string"}, "site": {"type": "string"}},
                "required": ["snapshot_id", "site"], "additionalProperties": False,
            },
        }, "required": ["target"]}}},
    {"type": "function", "function": {
        "name": "guide_to", "description": (
            "Guide the operator to a remembered place, room, or object with optional companion escort pacing, "
            "proactive grounded narration, and arrival framing. Uses owned native navigation exclusively."
        ),
        "parameters": {"type": "object", "properties": {
            "destination": {"type": "string", "minLength": 1, "description": "Destination place, room, or object phrase."},
            "destinations": {
                "type": "array",
                "items": {"type": "string"},
                "description": "Optional multi-stop sequence for continuous waypoint guide tours.",
            },
            "loop_mode": {"type": "string", "enum": ["once", "loop", "ping_pong", "return_home"], "default": "once"},
            "failure_policy": {"type": "string", "enum": ["stop", "skip", "retry"], "default": "skip"},
            "optimize_order": {"type": "boolean", "default": False},
            "mode": {"type": "string", "enum": ["escort", "direct"], "default": "escort"},
            "narration": {"type": "boolean", "default": True},
            "snapshot_id": {"type": "string", "description": "Optional prior snapshot anchoring the object/place."},
            "site": {"type": "string", "description": "Optional prior site ID within snapshot_id."},
        }, "required": ["destination"]}}},
    {"type": "function", "function": {
        "name": "follow_person", "description": (
            "Start an Agent-owned continuous follow task for the described person. The conversation entry "
            "returns a person-selection card after Follow admission. The Web operator must confirm the boxed person before movement; do not claim following has begun. Later control messages can stop it. The standalone Agent loop "
            "will wait for its real terminal result. Success requires verified domain feedback, not only task submission. "
            "The result includes accepted, state, terminal, reason, and task references when available. "
            "Use the supplied description without inventing appearance. In Web conversation, me or him "
            "requires the operator to choose the corresponding box; never automatically bind the speaker."
        ),
        "parameters": {"type": "object", "properties": {"description": {"type": "string"}},
                       "required": ["description"]}}},
    {"type": "function", "function": {
        "name": "stop_servo", "description": (
            "Request cancellation of only this Agent run's owned motion. The response confirms the "
            "request, not that physical motion has stopped. Read the returned stop confirmation and "
            "native navigation state before reporting that motion has stopped."
        ),
        "parameters": {"type": "object", "properties": {}}}},
])

# Public descriptor collection for the built-in planner tools.
_PLANNER_HANDLER_TOOLS.extend(WORLD_INTERFACE_TOOLS)
AGENT_TOOLS = _BUILTIN_TOOLS + _PLANNER_HANDLER_TOOLS


def _dedupe_tools(tools: list[dict]) -> list[dict]:
    seen: dict[str, dict] = {}
    for tool in tools:
        fn = tool.get("function", {})
        name = fn.get("name")
        if name:
            seen[name] = tool
    return list(seen.values())


def skills_to_openai_tools(tool_list: list[dict]) -> list[dict]:
    """Convert MCP-style tool descriptors to OpenAI function-calling format.

    MCP format:  {"name": "...", "description": "...", "inputSchema": {...}}
    OpenAI format: {"type": "function", "function": {"name", "description", "parameters"}}
    """
    result = []
    for t in tool_list:
        description = t.get("description", "")
        output_schema = t.get("outputSchema")
        if output_schema is not None:
            compact_schema = json.dumps(output_schema, ensure_ascii=False, separators=(",", ":"))
            description = f"{description}\nReturns JSON matching: {compact_schema}".strip()
        read_only = t.get("annotations", {}).get("readOnlyHint")
        if read_only is True:
            description = f"{description}\nRead-only: does not change robot or task state.".strip()
        elif read_only is False:
            description = (
                f"{description}\nChanges runtime state; task ownership and motion gates still apply."
            ).strip()
        result.append(
            {
                "type": "function",
                "function": {
                    "name": t["name"],
                    "description": description,
                    "parameters": t.get("inputSchema", {"type": "object", "properties": {}}),
                },
            }
        )
    return result


AGENT_SYSTEM_PROMPT = """You are a navigation robot assistant. You execute tasks by calling tools in sequence.

Available information:
- Current position: ({robot_x:.1f}, {robot_y:.1f})
- Visible objects: {visible_objects}
- Navigation status: {nav_status}
- Memory context: {memory_context}
- Camera available: {camera_available}

Rules:
- Break complex tasks into steps and execute them one at a time.
- Choose exactly one available tool per turn; wait for its result before choosing the next action.
- Use detect_object to check if something is visible before navigating to it.
- For previous sightings use query_memory. For what changed or when, use timeline=true. Distinguish last_seen_ts (detection) from surface_ts (geometry) and the first clear view. State an interval and cite the photos. Review another page if needed.
- For a repeat search or an ambiguous old sighting, use plan_search. Follow a suggested query_memory call to inspect the evidence. If clarification is needed, ask the operator and stop. Past attempts, visits and operator claims never satisfy the current task.
- For an authorized search for a specific item, keep its original snapshot_id and site in find_object.reference. The separate top-level snapshot_id is an optional viewpoint. Never navigate to raw memory coordinates.
- Use navigate_to_object for objects currently in view.
- Use find_object(target) when the requested object is not currently visible; preserve ALL structural, scale, tier, color, and category modifiers (e.g. "orange warehouse storage rack", never shorten to "storage rack").
  This tool explores using the map and verifies candidates visually; a detection miss is not search failure.
- Use navigate_to for known coordinates.
- Use follow_person(description) to continuously follow a specific person
  (e.g. "follow the person in red"); call stop_servo to cancel following.
- A speaker reference such as "me" or "him" is not a visual identity. If no visual
  description or selected identity is provided, ask for it without starting motion.
  Never invent clothing or select the nearest person to resolve the reference.
- Use describe_scene() when you need to understand what the robot currently sees.
- Use assess_situation(goal) when you are unsure whether the current view is helpful.
- [WORLD_MEMORY], [VISITED_NODES], and [CLAUSE_LEDGER] are auto-injected with map_revision whenever state changes. NEVER repeat query_world_map or get_agent_status while map_revision and robot pose are unchanged; if memory is empty, act directly via find_object or navigation. Only call query_world_map when you need a filtered detail or map_revision changed.
- Use render_topdown_map(focus_room) to inspect the semantic top-down layout, then select_topdown_point(u_norm, v_norm) when you know a specific room/landmark coordinate to revisit.
- Use inspect_view(source, bbox_norm, question) to zoom into 'live' or a historical snapshot ('snap_XX') when distinguishing similar objects (e.g. armchair vs sofa).
- Use backtrack_to_node(node_id, rejected_branch) to return safely to a recorded junction from query_world_map when a branch reaches a dead end.
- For ordered searches, call find_object for the current target. Confirmed targets advance the ledger automatically.
  If a tool returns next_target, use that description first. Check the ledger before reporting completion.
- For route steps that require a crossing or other physical evidence, use update_clause_state with the relevant snapshots.
- Detection, task admission and navigation arrival alone do not prove an object was found.
  Execution tools wait for domain feedback; report success only when that feedback confirms success.
- Call done(success=true) when the task is complete.
- If you cannot complete the task, call done(success=false) with an explanation.
"""


@dataclass
class AgentState:
    """Tracks agent loop execution state."""

    instruction: str = ""
    step: int = 0
    max_steps: int = 10
    messages: list[dict] = field(default_factory=list)
    completed: bool = False
    failure_reason: str = ""
    summary: str = ""
    start_time: float = 0.0
    last_world_sig: Any = None
    scout_skipped: int = 0
    scout_triggers: list[str] = field(default_factory=list)


class AgentLoop:
    """Agent Loop."""

    def __init__(
        self,
        llm_client,
        tool_registry: dict[str, Callable],
        tool_list: list[dict],
        context_fn: Callable[[], dict],
        max_steps: int = 10,
        timeout: float = 120.0,
        *,
        llm_timeout: float | None = None,
        tool_handlers: dict[str, Callable] | None = None,
        cancelled: Callable[[], bool] | None = None,
        completion_check: Callable[[], str | None] | None = None,
        audit_sink: list[dict[str, Any]] | None = None,
        scout: Any | None = None,
        scout_poll_s: float = 0.05,
    ):
        """Init."""
        self._llm = llm_client
        self._cancelled = cancelled or (lambda: False)
        self._completion_check = completion_check or (lambda: None)
        discovered_tools = skills_to_openai_tools(tool_list)
        planner_tools = [
            tool
            for tool in _PLANNER_HANDLER_TOOLS
            if tool["function"]["name"] in (tool_handlers or {})
        ]

        # Merge planner handlers + auto-discovered handlers; discovered handlers win.
        self._handlers = dict(tool_handlers or {})
        self._handlers.update(tool_registry)

        # Build OpenAI-format tools from builtins, discovered skills, and planner handlers.
        self._tools = _dedupe_tools(
            _BUILTIN_TOOLS + planner_tools + discovered_tools
        )
        self._context_fn = context_fn
        self._max_steps = max_steps
        self._timeout = timeout
        self._llm_timeout = llm_timeout if llm_timeout is not None else timeout
        self._vlm_agent = None  # lazy-initialized on first VLM tool call
        self._scout = scout
        self._scout_poll_s = max(0.0, float(scout_poll_s))

        # W2-12: tool-call audit log + required-argument schemas for the 7
        # canonical agent tools. Each `run()` step that reaches `_execute_tool`
        # records one audit entry with result_summary (either the short tool
        # output or `VALIDATION_ERROR: ...`).
        self._tool_call_audit: list[dict[str, Any]] = audit_sink if audit_sink is not None else []
        # Auto-generated from built-in and planner-handler definitions to keep
        # required-field schemas in sync with tool definitions (P0.3/P2.2).
        self._tool_schemas: dict[str, dict[str, Any]] = {}
        for _tool in self._tools:
            _fn = _tool["function"]
            _params = _fn.get("parameters", {})
            self._tool_schemas[_fn["name"]] = {"required": _params.get("required", [])}
        self._known_tool_names: set[str] = {t["function"]["name"] for t in self._tools} | set(self._handlers.keys())
        logger.info(
            "AgentLoop: %d tools (%d discovered + %d planner + %d builtin)",
            len(self._tools),
            len(tool_list),
            len(planner_tools),
            len(_BUILTIN_TOOLS),
        )

    async def run(self, instruction: str) -> AgentState:
        """Execute the agent loop for a given instruction."""
        state = AgentState(
            instruction=instruction,
            max_steps=self._max_steps,
            start_time=time.time(),
        )

        # Initial system + user message
        ctx = self._context_fn()
        # Ensure new keys have defaults for backward-compat with older context_fn
        ctx.setdefault("camera_available", ctx.get("camera_image") is not None)
        system_msg = AGENT_SYSTEM_PROMPT.format(
            robot_x=ctx.get("robot_x", 0.0), robot_y=ctx.get("robot_y", 0.0),
            visible_objects=ctx.get("visible_objects", "N/A"), nav_status=ctx.get("nav_status", "N/A"),
            memory_context=ctx.get("memory_context", "N/A"), camera_available=ctx["camera_available"],
        )
        state.messages = [
            {"role": "system", "content": system_msg},
            {"role": "user", "content": instruction},
        ]
        world_block = str(ctx.get("world_state_block") or "").strip()
        if world_block:
            state.messages.append({"role": "system", "content": world_block})
        state.last_world_sig = (
            ctx.get("map_revision"),
            round(float(ctx.get("robot_x", 0.0)), 1),
            round(float(ctx.get("robot_y", 0.0)), 1),
            ctx.get("nav_status"),
            str(ctx.get("visible_objects", ""))[:60],
            str(ctx.get("clause_summary", "")),
            str(ctx.get("taboo_summary", "")),
        )
        deadline = time.monotonic() + self._timeout
        pending_ctx: dict[str, Any] | None = ctx
        max_cruise_skips = max(self._max_steps * 12, 48)
        consecutive_skips = 0

        while state.step < state.max_steps and not state.completed:
            if self._cancelled():
                raise asyncio.CancelledError
            if time.monotonic() >= deadline:
                state.summary = f"Timeout after {self._timeout}s"
                state.failure_reason = "timeout"
                state.completed = True
                break

            if self._scout is not None:
                tick_ctx = pending_ctx if pending_ctx is not None else self._context_fn()
                pending_ctx = None
                should_think, scout_pkt = self._scout_gate(tick_ctx)
                if not should_think:
                    state.scout_skipped += 1
                    consecutive_skips += 1
                    if consecutive_skips <= max_cruise_skips:
                        if self._scout_poll_s > 0.0:
                            await asyncio.sleep(min(self._scout_poll_s, max(0.0, deadline - time.monotonic())))
                        continue
                consecutive_skips = 0
                if scout_pkt is not None:
                    state.scout_triggers.append(scout_pkt.reason)
                    if scout_pkt.reason in {"critic_alert", "progress_stall", "tight_clearance", "junction_branch"}:
                        state.messages[:] = [
                            m for m in state.messages
                            if not (m.get("role") == "system" and str(m.get("content", "")).startswith("[SCOUT "))
                        ]
                        state.messages.append({
                            "role": "system",
                            "content": f"[SCOUT reason={scout_pkt.reason} markers={len(scout_pkt.markers)}]",
                        })

            state.step += 1

            # LLM call with tools
            task_remaining = max(0.0, deadline - time.monotonic())
            model_wait_timeout = min(self._llm_timeout, task_remaining)
            task_deadline_is_limit = task_remaining <= self._llm_timeout
            try:
                response = await asyncio.wait_for(
                    self._llm_call(state.messages),
                    timeout=model_wait_timeout,
                )
            except asyncio.TimeoutError:
                state.summary = (
                    f"Timeout after {self._timeout}s" if task_deadline_is_limit
                    else f"Model request timed out after {self._llm_timeout}s"
                )
                state.failure_reason = "timeout" if task_deadline_is_limit else "llm_timeout"
                state.completed = True
                break
            except Exception as e:
                logger.error("AgentLoop: LLM call failed at step %d: %s", state.step, e)
                state.summary = f"LLM error: {e}"
                state.failure_reason = "llm_error"
                state.completed = True
                break

            # Parse response
            if self._cancelled():
                raise asyncio.CancelledError
            if response.get("tool_calls"):
                for tc in response["tool_calls"]:
                    if time.monotonic() >= deadline:
                        state.summary = f"Timeout after {self._timeout}s"
                        state.failure_reason = "timeout"
                        state.completed = True
                        break
                    try:
                        tool_name = tc.get("function", {}).get("name", "")
                        if tool_name == "follow_person":
                            # Follow is an explicitly sustained domain task. Its
                            # owner decides when it reaches a terminal state;
                            # Agent replacement/cancellation still cancels this
                            # await immediately. Exclude only that owned wait
                            # from the finite reasoning/action budget.
                            wait_started = time.monotonic()
                            await self._execute_tool(tc, state, assistant_message=response)
                            deadline += time.monotonic() - wait_started
                        else:
                            await asyncio.wait_for(
                                self._execute_tool(tc, state, assistant_message=response),
                                timeout=max(0.0, deadline - time.monotonic()),
                            )
                    except asyncio.TimeoutError:
                        state.summary = f"Timeout after {self._timeout}s"
                        state.failure_reason = "timeout"
                        state.completed = True
                        break
                    if state.completed:
                        break
            elif response.get("content"):
                state.messages.append({"role": "assistant", **response})
                logger.debug("AgentLoop step %d: LLM text: %s", state.step, response["content"][:100])
            else:
                state.summary = "LLM returned empty response"
                state.failure_reason = "empty_response"
                state.completed = True

        if not state.completed:
            state.summary = f"Max steps ({self._max_steps}) reached"
            state.failure_reason = "step_limit"
            state.completed = True

        logger.info("AgentLoop: '%s' -> %d steps, summary: %s", instruction, state.step, state.summary)
        return state

    def _scout_gate(self, ctx: dict[str, Any]) -> tuple[bool, Any | None]:
        """Gate redundant LLM steps via LocalNavigationScout when frames are attached."""
        if self._scout is None:
            return True, None
        bgr = ctx.get("camera_image")
        depth = ctx.get("depth_image")
        if depth is None:
            depth = ctx.get("depth")
        if depth is None and bgr is None:
            return True, None
        k_arr = ctx.get("camera_intrinsics")
        if k_arr is None:
            k_arr = ctx.get("K")
        if depth is not None and k_arr is None and getattr(depth, "ndim", 0) >= 2 and depth.shape[0] > 0 and depth.shape[1] > 0:
            h, w = depth.shape[:2]
            f = (0.5 * float(w)) / math.tan(math.radians(30.0))
            k_arr = np.array(
                [[f, 0.0, 0.5 * float(w - 1)], [0.0, f, 0.5 * float(h - 1)], [0.0, 0.0, 1.0]],
                dtype=np.float64,
            )
        rx = float(ctx.get("robot_x", 0.0))
        ry = float(ctx.get("robot_y", 0.0))
        rz = float(ctx.get("robot_z", 0.0))
        cam_to_world = ctx.get("cam_to_world")
        if cam_to_world is None:
            cam_to_world = ctx.get("map_from_camera")
        if depth is not None and cam_to_world is None:
            cam_to_world = camera_pose_from_robot((rx, ry, rz, float(ctx.get("robot_yaw", 0.0))))
        ts_raw = ctx.get("ts")
        ts = float(ts_raw) if ts_raw is not None else time.monotonic()
        alerts = ctx.get("critic_alerts") or ()
        pkt = self._scout.observe(
            bgr,
            depth,
            k_arr,
            cam_to_world,
            robot_xy=(rx, ry),
            robot_z=rz,
            ts=ts,
            critic_alerts=alerts,
        )
        return bool(pkt.should_think), pkt

    async def _llm_call(self, messages: list[dict]) -> dict:
        """Call LLM with tool definitions. Returns parsed response."""
        # Try tool-calling format (OpenAI-compatible)
        if hasattr(self._llm, "chat_with_tools"):
            return await self._llm.chat_with_tools(messages, tools=self._tools)

        # Fallback: regular chat with tool descriptions in prompt
        tools_desc = "\n".join(
            (
                f"- {t['function']['name']}: {t['function'].get('description', '')} "
                f"args={json.dumps(t['function'].get('parameters', {}), ensure_ascii=False)}"
            )
            for t in self._tools
        )
        augmented = messages.copy()
        augmented[0] = {
            "role": "system",
            "content": messages[0]["content"] + f"\n\nAvailable tools:\n{tools_desc}\n\n"
            "You must either choose exactly one tool call in JSON or call done.\n"
            'Respond with JSON only: {"tool": "name", "args": {...}}',
        }

        text = await self._llm.chat(augmented)

        # Parse JSON tool call from text
        return self._parse_text_tool_call(text)

    @staticmethod
    def _parse_text_tool_call(text: str) -> dict:
        """Extract tool call from LLM text response."""

        start = text.find('{"tool"')
        if start < 0:
            start = text.find('"tool"')
            if start > 0:
                start = text.rfind("{", 0, start)
        if start >= 0:
            depth = 0
            for i in range(start, len(text)):
                if text[i] == "{":
                    depth += 1
                elif text[i] == "}":
                    depth -= 1
                    if depth == 0:
                        try:
                            data = json.loads(text[start : i + 1])
                            tool_name = data.get("tool", "")
                            args = data.get("args", {})
                            if tool_name:
                                return {
                                    "tool_calls": [
                                        {
                                            "type": "function",
                                            "function": {"name": tool_name, "arguments": json.dumps(args)},
                                            "id": f"call_{time.time_ns()}",
                                        }
                                    ],
                                }
                        except json.JSONDecodeError:
                            pass
                        break
        return {"content": text}

    def _validate_tool_call(self, name: str, args: dict) -> str | None:
        """W2-12: return an error string if the call is invalid, else None.

        Catches (a) LLM hallucinated tool names, (b) missing required args.
        """
        if not name:
            return "empty tool name"
        if name not in self._known_tool_names:
            sample = sorted(self._known_tool_names)[:8]
            return f"unknown tool '{name}'. Valid tools start with: {sample}"
        schema = self._tool_schemas.get(name, {})
        for required_field in schema.get("required", []):
            if required_field not in args:
                return f"missing required argument '{required_field}' for tool '{name}'"
        if name == "done" and not isinstance(args.get("success"), bool):
            return "argument 'success' must be a boolean"
        return None

    async def _execute_tool(
        self, tool_call: dict, state: AgentState, *, assistant_message: dict | None = None,
    ) -> str:
        """Execute a single tool call and append results to message history."""
        if self._cancelled():
            raise asyncio.CancelledError
        fn = tool_call.get("function", {})
        name = fn.get("name", "")
        validation_err = None
        try:
            args = json.loads(fn.get("arguments", "{}"))
            if not isinstance(args, dict):
                validation_err = "tool arguments must be a JSON object"
        except (json.JSONDecodeError, TypeError):
            args = {}
            validation_err = "tool arguments must be a valid JSON object"

        # Append assistant tool call
        state.messages.append(
            {"role": "assistant", **assistant_message} if assistant_message is not None else {
                "role": "assistant",
                "content": None,
                "tool_calls": [tool_call],
            }
        )

        # self-correction instead of silently skipping.
        validation_err = validation_err or self._validate_tool_call(name, args)
        if validation_err is not None:
            summary = f"VALIDATION_ERROR: {validation_err}"
            self._tool_call_audit.append(
                {
                    "ts": time.time(),
                    "step": state.step,
                    "tool_name": name,
                    "args": args,
                    "result_summary": summary,
                }
            )
            error_msg = f"VALIDATION_ERROR for tool '{name}': {validation_err}. Please emit a corrected tool call."
            state.messages.append(
                {
                    "role": "tool",
                    "tool_call_id": tool_call.get("id", ""),
                    "content": error_msg,
                }
            )
            logger.warning("AgentLoop step %d: %s", state.step, summary)
            return summary

        # Handle done() specially
        visual_images: tuple[tuple[str, Any], ...] = ()
        image_url = ""
        if name == "done":
            refusal = self._completion_check() if args["success"] else None
            if refusal:
                result = refusal
            else:
                state.completed = True
                state.summary = args.get("summary", "Task complete")
                state.failure_reason = "" if args["success"] else "task_incomplete"
                result = state.summary
        elif name in ("describe_scene", "assess_situation"):
            result = await self._execute_vlm_tool(name, args)
        elif name in self._handlers:
            try:
                handler = self._handlers[name]
                if asyncio.iscoroutinefunction(handler):
                    raw_out = await handler(**args)
                else:
                    raw_out = handler(**args)
                if isinstance(raw_out, ToolVisualOutput):
                    result = raw_out.text
                    visual_images = raw_out.images
                elif isinstance(raw_out, dict) and raw_out.get("image_data_url"):
                    image_url = raw_out["image_data_url"]
                    result = json.dumps({k: v for k, v in raw_out.items() if k != "image_data_url"}, ensure_ascii=False)
                elif isinstance(raw_out, (dict, list)):
                    result = json.dumps(raw_out, ensure_ascii=False)
                elif raw_out is not None:
                    result = str(raw_out)
                else:
                    result = "OK"
            except Exception as e:
                result = f"Error: {e}"
                logger.warning("AgentLoop: tool '%s' failed: %s", name, e)
        else:
            result = f"Unknown tool: {name}"

        # Append tool result (always plain string JSON/text for protocol compatibility)
        state.messages.append(
            {
                "role": "tool",
                "tool_call_id": tool_call.get("id", ""),
                "content": result,
            }
        )

        # Attach rendered visual outputs in a bounded user message when the model supports vision.
        if (visual_images or image_url) and getattr(self._llm, "supports_vision", False) is True:
            content_parts: list[dict[str, Any]] = []
            if image_url:
                content_parts.append({"type": "text", "text": f"[Visual tool output: {name}] Historical evidence only."})
                content_parts.append({"type": "image_url", "image_url": {"url": image_url, "detail": "high"}})
            for caption, bgr in visual_images[:2]:
                b64 = encode_image_b64(bgr)
                if not b64:
                    continue
                content_parts.append({"type": "text", "text": f"[Visual tool output: {name}] {caption}"})
                content_parts.append(
                    {
                        "type": "image_url",
                        "image_url": {"url": f"data:image/jpeg;base64,{b64}", "detail": "high"},
                    }
                )
            if content_parts:
                visual_indices = [
                    idx
                    for idx, msg in enumerate(state.messages)
                    if msg.get("role") == "user"
                    and isinstance(msg.get("content"), list)
                    and any(
                        isinstance(part, dict)
                        and str(part.get("text", "")).startswith("[Visual tool output:")
                        for part in msg["content"]
                    )
                ]
                for idx in reversed(visual_indices[:-1]):
                    del state.messages[idx]
                state.messages.append({"role": "user", "content": content_parts})

        # Update context for next step when world/robot/clause state actually changed.
        ctx = self._context_fn()
        cur_sig = (
            ctx.get("map_revision"),
            round(float(ctx.get("robot_x", 0.0)), 1),
            round(float(ctx.get("robot_y", 0.0)), 1),
            ctx.get("nav_status"),
            str(ctx.get("visible_objects", ""))[:60],
            str(ctx.get("clause_summary", "")),
            str(ctx.get("taboo_summary", "")),
        )
        state_indices = [
            idx for idx, msg in enumerate(state.messages)
            if msg.get("role") == "system" and str(msg.get("content", "")).startswith(("Updated state:", "State unchanged", "[WORLD_MEMORY]"))
        ]
        for idx in reversed(state_indices[:-1]):
            del state.messages[idx]
        if cur_sig != state.last_world_sig:
            state.last_world_sig = cur_sig
            rev = ctx.get("map_revision")
            rev_note = f", map_revision={rev}" if rev is not None else ""
            block = str(ctx.get("world_state_block") or "").strip()
            line = (
                f"Updated state: position=({ctx['robot_x']:.1f},{ctx['robot_y']:.1f}), "
                f"nav_status={ctx['nav_status']}{rev_note}, visible={ctx['visible_objects'][:100]}"
            )
            if block:
                line = f"{line}\n{block}"
            state.messages.append({"role": "system", "content": line})
        elif name in {"query_world_map", "get_agent_status", "describe_scene"}:
            rev = ctx.get("map_revision")
            rev_note = f"map_revision={rev}" if rev is not None else "unchanged pose"
            state.messages.append({
                "role": "system",
                "content": f"State unchanged ({rev_note}); do not repeat {name}—execute navigation, search, or done().",
            })

        # W2-12: audit log for every valid call that executed.
        self._tool_call_audit.append(
            {
                "ts": time.time(),
                "step": state.step,
                "tool_name": name,
                "args": args,
                "result_summary": (result[:200] if isinstance(result, str) else str(result)[:200]),
            }
        )

        logger.info("AgentLoop step %d: %s(%s) -> %s", state.step, name, args, result[:100])
        return result

    def _get_vlm_agent(self):
        """Return the VLMSceneAgent, creating it lazily on first use."""
        if self._vlm_agent is None:
            try:
                from decision.vision.vlm_scene import VLMSceneAgent

                self._vlm_agent = VLMSceneAgent(self._llm)
                logger.info("AgentLoop: VLMSceneAgent initialized (backend=%s)", type(self._llm).__name__)
            except Exception as e:
                logger.warning("AgentLoop: VLMSceneAgent init failed: %s", e)
        return self._vlm_agent

    async def _execute_vlm_tool(self, name: str, args: dict) -> str:
        """Execute a VLM scene-understanding tool.

        Retrieves the latest camera frame from context_fn and dispatches to
        VLMSceneAgent. Returns a plain string suitable for appending to the
        agent's message history.
        """
        vlm = self._get_vlm_agent()
        if vlm is None:
            return "VLM scene understanding not available"

        # Pull the latest context to get the current camera frame and scene graph
        ctx = self._context_fn()
        camera_image = ctx.get("camera_image")  # np.ndarray or None
        scene_graph = ctx.get("scene_graph")  # dict or None

        try:
            if name == "describe_scene":
                context_hint = args.get("context", "")
                return await vlm.describe_scene(camera_image, context=context_hint)

            elif name == "assess_situation":
                goal = args.get("goal", "")
                result = await vlm.assess_situation(camera_image, goal, scene_graph)
                # Format the structured result as a readable string for the agent
                lines = [f"Relevant to goal: {result.get('relevant', False)}"]
                suggestion = result.get("suggestion", "")
                if suggestion:
                    lines.append(f"Suggestion: {suggestion}")
                obstacles = result.get("obstacles", [])
                if obstacles:
                    lines.append(f"Obstacles: {', '.join(str(o) for o in obstacles)}")
                return "\n".join(lines)

        except Exception as e:
            logger.warning("AgentLoop: VLM tool '%s' failed: %s", name, e)
            return f"VLM tool error: {e}"

        return f"Unknown VLM tool: {name}"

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

from decision.semantic_navigation.agentic_harness import (
    AgentNavTracker,
    annotate_scout_frame,
    camera_pose_from_robot,
)
from decision.tasks.world_tools import WORLD_INTERFACE_TOOLS, ToolVisualOutput, parse_nav_failure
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
            "failure_policy": {
                "type": "string",
                "enum": ["stop", "skip", "retry"],
                "description": "Blocked-stop recovery policy. Defaults to 'stop' for a single destination and 'skip' for multi-stop destinations.",
            },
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
- Current position: {robot_pos}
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
- Use point_to_navigate(marker=<id>) from the live [SCOUT] marker index (preferred), or point_to_navigate(u, v) for an explicit pixel, to move along clear passages cleanly.
- Use query_pixel_depth(u, v) before picking raw pixel coordinates, localize_object_to_map(target) to project a sighted object onto the map, and guide_to or navigate_to for known stops or coordinates.
- Read [SCOUT ...] markers (green=fresh, amber v<n>=visited, red DEAD/TABOO), [DECISION_HISTORY], and [LOOP_WARNING]/[LOOP_CRITICAL] before acting; avoid repeating DEAD/TABOO branches and switch branch or backtrack when warned.
- Use inspect_view(source, bbox_norm, question) to zoom into 'live' or a historical snapshot ('snap_XX') when distinguishing similar objects (e.g. armchair vs sofa).
- Use recollect_memory_view(site, azimuth_deg) to inspect an unseen angle of a remembered site/room from 3D splat memory before walking back.
- Use query_place_freshness(place_or_room, query_concept) to check DejaVenu staleness, ECROM search history, and recent surprise events for a zone.
- Use backtrack_to_node(node_id, rejected_branch) to return safely to a recorded junction from query_world_map when a branch reaches a dead end.
- For ordered or multi-clause routes, execute steps sequentially according to [CLAUSE_LEDGER]; call find_object for the current target and update_clause_state with evidence snapshots as each clause is satisfied. Confirmed targets advance the ledger automatically; check the ledger before reporting completion.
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
    failed_spots: dict[tuple[int, int], int] = field(default_factory=dict)
    decision_history: list[dict[str, Any]] = field(default_factory=list)
    loop_warnings: list[str] = field(default_factory=list)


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
        on_nav_failure: Callable[[tuple[float, float], str], Any] | None = None,
        nav_tracker: AgentNavTracker | None = None,
        track_nav: bool = True,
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
        self._on_nav_failure = on_nav_failure
        self._track_nav = bool(track_nav)
        self._nav_tracker = nav_tracker
        self._active_tracker: AgentNavTracker | None = (
            (nav_tracker if nav_tracker is not None else AgentNavTracker()) if self._track_nav else None
        )
        self._last_pose_xy: tuple[float, float] | None = None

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
        pose_avail = bool(ctx.get("pose_available", True))
        robot_pos = (
            f"({float(ctx.get('robot_x', 0.0)):.1f}, {float(ctx.get('robot_y', 0.0)):.1f})"
            if pose_avail
            else "unavailable"
        )
        system_msg = AGENT_SYSTEM_PROMPT.format(
            robot_pos=robot_pos,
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
        state.last_world_sig, last_urgent_sig = self._world_sigs(ctx)
        self._active_tracker = (
            (self._nav_tracker if self._nav_tracker is not None else AgentNavTracker()) if self._track_nav else None
        )
        self._last_pose_xy = (
            (float(ctx.get("robot_x", 0.0)), float(ctx.get("robot_y", 0.0)))
            if pose_avail
            else None
        )
        deadline = time.monotonic() + self._timeout
        pending_ctx: dict[str, Any] | None = ctx
        max_cruise_skips = max(self._max_steps * 12, 48)
        consecutive_skips = 0
        pending_tool = False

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
                _, cur_urgent_sig = self._world_sigs(tick_ctx)
                urgent_delta = cur_urgent_sig != last_urgent_sig
                urgent_wake = pending_tool or bool(tick_ctx.get("user_interrupt")) or urgent_delta
                if not should_think and not urgent_wake:
                    state.scout_skipped += 1
                    consecutive_skips += 1
                    if consecutive_skips <= max_cruise_skips:
                        if self._scout_poll_s > 0.0:
                            await asyncio.sleep(min(self._scout_poll_s, max(0.0, deadline - time.monotonic())))
                        continue
                woke_from_skip = consecutive_skips > 0
                consecutive_skips = 0
                if should_think:
                    wake_reason = scout_pkt.reason if scout_pkt else ""
                elif tick_ctx.get("user_interrupt"):
                    wake_reason = "user_interrupt"
                elif urgent_delta:
                    wake_reason = "urgent_world_delta"
                elif pending_tool:
                    wake_reason = "tool_reply"
                else:
                    wake_reason = "urgent_world_delta"
                pending_tool = False
                last_urgent_sig = cur_urgent_sig
                if wake_reason:
                    state.scout_triggers.append(wake_reason)
                if bool(tick_ctx.get("pose_available", True)):
                    self._last_pose_xy = (float(tick_ctx.get("robot_x", 0.0)), float(tick_ctx.get("robot_y", 0.0)))
                if urgent_delta or woke_from_skip or wake_reason in {"periodic_heartbeat", "urgent_world_delta", "user_interrupt"}:
                    self._sync_state_msg(state, tick_ctx)
                if should_think or wake_reason in {
                    "critic_alert",
                    "progress_stall",
                    "tight_clearance",
                    "junction_branch",
                    "loop_detected",
                    "urgent_world_delta",
                    "user_interrupt",
                }:
                    if scout_pkt is not None:
                        commit_fn = getattr(self._scout, "commit_markers", None)
                        if callable(commit_fn):
                            commit_ts = getattr(scout_pkt, "ts", None)
                            if commit_ts is None:
                                commit_ts = tick_ctx.get("ts")
                            commit_fn(scout_pkt.markers, ts=commit_ts)
                    n_markers = len(scout_pkt.markers) if scout_pkt is not None else 0
                    state.messages[:] = [
                        m for m in state.messages
                        if not (
                            (m.get("role") == "system" and str(m.get("content", "")).startswith("[SCOUT "))
                            or (
                                m.get("role") == "user"
                                and isinstance(m.get("content"), list)
                                and any(
                                    isinstance(p, dict)
                                    and str(p.get("text", "")).startswith("[Live Scout View]")
                                    for p in m["content"]
                                )
                            )
                        )
                    ]
                    state.messages.append({
                        "role": "system",
                        "content": self._fmt_scout_msg(wake_reason, scout_pkt),
                    })
                    if getattr(self._llm, "supports_vision", False) is True:
                        live_img = (
                            scout_pkt.annotated_bgr
                            if (scout_pkt is not None and getattr(scout_pkt, "annotated_bgr", None) is not None)
                            else None
                        )
                        if live_img is None:
                            cam_bgr = tick_ctx.get("camera_image")
                            if cam_bgr is not None:
                                if scout_pkt is not None and scout_pkt.markers:
                                    live_img = annotate_scout_frame(
                                        cam_bgr,
                                        scout_pkt.markers,
                                        extra_boxes=tick_ctx.get("visible_boxes") or tick_ctx.get("extra_boxes") or (),
                                    )
                                else:
                                    live_img = cam_bgr
                        if live_img is not None:
                            b64 = encode_image_b64(live_img)
                            if b64:
                                state.messages.append({
                                    "role": "user",
                                    "content": [
                                        {"type": "text", "text": f"[Live Scout View] reason={wake_reason} markers={n_markers}"},
                                        {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}", "detail": "high"}},
                                    ],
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
                pending_tool = not state.completed
            elif response.get("content"):
                pending_tool = False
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

    @staticmethod
    def _world_sigs(ctx: dict[str, Any]) -> tuple[tuple[Any, ...], tuple[Any, ...]]:
        """Build (full_sig, urgent_sig); cruise xy motion omits urgent_sig wakeups."""
        rev = ctx.get("map_revision")
        pose_avail = bool(ctx.get("pose_available", True))
        nav_st = ctx.get("nav_status")
        vis = str(ctx.get("visible_objects", ""))[:60]
        clause = str(ctx.get("clause_summary", ""))
        taboo = str(ctx.get("taboo_summary", ""))
        rx = round(float(ctx.get("robot_x", 0.0)), 1) if pose_avail else None
        ry = round(float(ctx.get("robot_y", 0.0)), 1) if pose_avail else None
        full = (
            rev,
            pose_avail,
            rx,
            ry,
            nav_st,
            vis,
            clause,
            taboo,
        )
        urgent = (rev, pose_avail, nav_st, vis, clause, taboo)
        return full, urgent

    def _sync_state_msg(self, state: AgentState, ctx: dict[str, Any], *, repeat_name: str = "") -> bool:
        cur_sig, _ = self._world_sigs(ctx)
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
            pose_avail = bool(ctx.get("pose_available", True))
            pos_text = (
                f"({float(ctx.get('robot_x', 0.0)):.1f},{float(ctx.get('robot_y', 0.0)):.1f})"
                if pose_avail
                else "unavailable"
            )
            line = (
                f"Updated state: position={pos_text}, "
                f"nav_status={ctx.get('nav_status', 'N/A')}{rev_note}, visible={str(ctx.get('visible_objects', ''))[:100]}"
            )
            if block:
                line = f"{line}\n{block}"
            state.messages.append({"role": "system", "content": line})
            return True
        if repeat_name in {"query_world_map", "get_agent_status", "describe_scene"}:
            rev = ctx.get("map_revision")
            rev_note = f"map_revision={rev}" if rev is not None else "unchanged pose"
            state.messages.append({
                "role": "system",
                "content": f"State unchanged ({rev_note}); do not repeat {repeat_name}—execute navigation, search, or done().",
            })
        return False

    @staticmethod
    def _fmt_scout_msg(wake_reason: str, pkt: Any | None) -> str:
        """Format `[SCOUT ...]` prompt block with clearance and numbered marker hints."""
        n_markers = len(pkt.markers) if pkt is not None else 0
        min_clr = f"{float(pkt.min_clearance_m):.2f}m" if (pkt is not None and pkt.min_clearance_m is not None) else "N/A"
        lines = [f"[SCOUT reason={wake_reason} markers={n_markers} min_clear={min_clr}]"]
        if pkt is not None:
            for m in pkt.markers[:4]:
                tags: list[str] = []
                if m.get("dead_end"):
                    tags.append("DEAD")
                if float(m.get("taboo_penalty", 0.0)) < -0.05:
                    tags.append("TABOO")
                tag_s = f" [{'|'.join(tags)}]" if tags else ""
                gxy = m.get("goal_xy", (0.0, 0.0))
                lines.append(
                    f"#{int(m['marker'])} brg={float(m.get('bearing_deg', 0.0)):+.0f}deg "
                    f"clr={float(m.get('clearance_m', 0.0)):.1f}m "
                    f"px=({int(m.get('u', 0))},{int(m.get('v', 0))}) "
                    f"xy=({float(gxy[0]):.1f},{float(gxy[1]):.1f}) "
                    f"v={int(m.get('branch_visits', 0))}{tag_s}"
                )
        return "\n".join(lines)

    @staticmethod
    def _parse_tool_json(result: str) -> dict[str, Any] | None:
        if str(result).startswith("Error:"):
            return None
        try:
            cand = json.loads(result)
            return cand if isinstance(cand, dict) else None
        except (TypeError, ValueError):
            return None

    @staticmethod
    def _extract_goal_xy(args: dict[str, Any], parsed: dict[str, Any] | None) -> tuple[float, float] | None:
        gx, gy = None, None
        if "x" in args and "y" in args:
            gx, gy = args["x"], args["y"]
        elif parsed is not None:
            xy = parsed.get("goal_xy") or parsed.get("selected_world_xy") or parsed.get("node_xy")
            if isinstance(xy, (list, tuple)) and len(xy) >= 2:
                gx, gy = xy[0], xy[1]
        if gx is None or gy is None:
            return None
        try:
            fx, fy = float(gx), float(gy)
        except (TypeError, ValueError):
            return None
        return (fx, fy) if (math.isfinite(fx) and math.isfinite(fy)) else None

    def _track_nav_failure(
        self,
        state: AgentState,
        name: str,
        args: dict[str, Any],
        result: str,
        ctx: dict[str, Any],
    ) -> None:
        del ctx
        if name not in {"navigate_to", "navigate_to_deg", "point_to_navigate", "select_topdown_point"}:
            return
        parsed = self._parse_tool_json(result)
        cmd_failed, spot_failed = parse_nav_failure(parsed if parsed is not None else result)
        goal_xy = self._extract_goal_xy(args, parsed)
        if goal_xy is None:
            return
        fx, fy = goal_xy
        cell = (round(fx * 2.0), round(fy * 2.0))
        if not spot_failed:
            if not cmd_failed:
                state.failed_spots.pop(cell, None)
            return
        hits = state.failed_spots.get(cell, 0) + 1
        state.failed_spots[cell] = hits
        if callable(self._on_nav_failure):
            try:
                self._on_nav_failure((fx, fy), f"{name}_failed")
            except Exception:
                pass
        if hits >= 2:
            state.messages.append({
                "role": "system",
                "content": (
                    f"[NAV_FAILED_REPEAT] Navigation near ({fx:.1f},{fy:.1f}) failed {hits} times; "
                    "try a different angle, frontier, backtrack_to_node, or recollect_memory_view before retrying."
                ),
            })

    def _track_nav_step(
        self,
        state: AgentState,
        name: str,
        args: dict[str, Any],
        result: str,
        pre_xy: tuple[float, float] | None,
        ctx: dict[str, Any],
    ) -> None:
        """Record navigation calls into AgentNavTracker and refresh history/loop system notices."""
        pose_avail = bool(ctx.get("pose_available", True))
        cur_xy = (float(ctx.get("robot_x", 0.0)), float(ctx.get("robot_y", 0.0))) if pose_avail else None
        if cur_xy is not None:
            self._last_pose_xy = cur_xy
        if self._active_tracker is None:
            return
        if name not in {
            "navigate_to",
            "navigate_to_deg",
            "point_to_navigate",
            "select_topdown_point",
            "backtrack_to_node",
            "navigate_to_object",
            "find_object",
        }:
            return
        parsed = self._parse_tool_json(result)
        goal_xy = self._extract_goal_xy(args, parsed)
        from_xy = pre_xy if pre_xy is not None else cur_xy
        to_xy = goal_xy if goal_xy is not None else cur_xy
        if from_xy is None and to_xy is not None:
            from_xy = to_xy
        if from_xy is None:
            return
        if name == "navigate_to_deg" and goal_xy is None and "angle_deg" in args:
            try:
                yaw = float(ctx.get("robot_yaw", 0.0)) + math.radians(float(args["angle_deg"]))
                step_d = max(0.5, float(args.get("distance_m", 1.5) or 1.5))
                if cur_xy is None or math.hypot(cur_xy[0] - from_xy[0], cur_xy[1] - from_xy[1]) < 0.05:
                    to_xy = (from_xy[0] + step_d * math.cos(yaw), from_xy[1] + step_d * math.sin(yaw))
            except (TypeError, ValueError):
                pass
        else:
            yaw = None
        if to_xy is not None and math.hypot(to_xy[0] - from_xy[0], to_xy[1] - from_xy[1]) > 1e-3:
            yaw = math.atan2(to_xy[1] - from_xy[1], to_xy[0] - from_xy[0])
        elif yaw is None:
            yaw = float(ctx.get("robot_yaw", 0.0))

        cmd_failed, spot_failed = parse_nav_failure(parsed if parsed is not None else result)
        low_res = str(result or "").strip().lower()
        sem_toks = (
            "target_out_of_order",
            "target_not_found",
            "ambiguous_target",
            "clarification_required",
            "invalid_reference",
        )
        pre_toks = (
            "navigation unavailable",
            "depth_unavailable",
            "stale_scout_marker",
            "missing_marker_or_pixel",
            "waypoint_mission_pending",
            "task_active",
        )
        no_nav = parsed is None or "navigation" not in parsed
        nav_sub = parsed.get("navigation") if isinstance(parsed, dict) else None
        rejected_state = isinstance(parsed, dict) and (
            str(parsed.get("state") or "").strip().lower() == "rejected"
            or (isinstance(nav_sub, dict) and str(nav_sub.get("state") or "").strip().lower() == "rejected")
        )
        pre_reject = (
            str(result).startswith("Error:")
            or rejected_state
            or (no_nav and any(tok in low_res for tok in sem_toks))
            or (not spot_failed and any(tok in low_res for tok in pre_toks))
            or (
                parsed is not None
                and not spot_failed
                and "navigation" not in parsed
                and (bool(parsed.get("error")) or parsed.get("accepted") is False)
            )
        )
        if pre_reject:
            return
        ok = not (cmd_failed or spot_failed or str(result).startswith("Error:"))
        status_s = str((parsed or {}).get("status", "")).lower()
        blocked = bool(spot_failed or status_s in {"blocked", "failed", "unreachable"})
        label = (
            args.get("target")
            or args.get("object")
            or args.get("reason")
            or args.get("node_id")
            or (f"m{args['marker']}" if args.get("marker") is not None else "")
        )
        info = self._active_tracker.record_step(
            from_xy,
            to_xy,
            tool=name,
            label=str(label or ""),
            yaw_rad=yaw,
            ok=ok,
            blocked=blocked,
            step=state.step,
        )
        end_xy = to_xy if to_xy is not None else from_xy
        state.decision_history.append({
            "step": state.step,
            "tool": name,
            "from_xy": [round(float(from_xy[0]), 2), round(float(from_xy[1]), 2)],
            "to_xy": [round(float(end_xy[0]), 2), round(float(end_xy[1]), 2)],
            "ok": ok,
            "blocked": blocked,
            "visits": info["visits"],
            "loop_level": info["loop_level"],
        })
        if len(state.decision_history) > 32:
            del state.decision_history[:-32]

        hist = self._active_tracker.history_block()
        state.messages[:] = [
            m for m in state.messages
            if not (m.get("role") == "system" and str(m.get("content", "")).startswith("[DECISION_HISTORY]"))
        ]
        if hist:
            state.messages.append({"role": "system", "content": hist})

        warn = info["warning"] or (self._active_tracker.loop_warning(cur_xy) if cur_xy is not None else "")
        state.messages[:] = [
            m for m in state.messages
            if not (m.get("role") == "system" and str(m.get("content", "")).startswith(("[LOOP_WARNING]", "[LOOP_CRITICAL]")))
        ]
        if warn:
            state.loop_warnings.append(warn)
            if len(state.loop_warnings) > 16:
                del state.loop_warnings[:-16]
            state.messages.append({"role": "system", "content": warn})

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
        if depth is not None and cam_to_world is None and bool(ctx.get("pose_available", True)):
            cam_to_world = camera_pose_from_robot((rx, ry, rz, float(ctx.get("robot_yaw", 0.0))))
        ts_raw = ctx.get("ts")
        ts = float(ts_raw) if ts_raw is not None else time.monotonic()
        alerts = ctx.get("critic_alerts") or ()
        depth_dist = ctx.get("camera_distortion")
        if depth_dist is None:
            depth_dist = ctx.get("depth_distortion")
        if depth_dist is None:
            depth_dist = ctx.get("D")
        extra_boxes = ctx.get("visible_boxes") or ctx.get("extra_boxes") or ()
        taboo_fn = ctx.get("taboo_penalty_fn")
        branch_fn = ctx.get("branch_visit_fn")
        if branch_fn is None and self._active_tracker is not None:
            tracker = self._active_tracker
            rxy = (rx, ry)

            def branch_fn(yaw: float) -> tuple[int, bool]:
                return tracker.branch_state(rxy, yaw)
        pkt = self._scout.observe(
            bgr,
            depth,
            k_arr,
            cam_to_world,
            robot_xy=(rx, ry),
            robot_z=rz,
            ts=ts,
            critic_alerts=alerts,
            D=depth_dist,
            extra_boxes=extra_boxes,
            taboo_penalty_fn=taboo_fn,
            branch_visit_fn=branch_fn,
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
        pre_xy = self._last_pose_xy
        ctx = self._context_fn()
        self._track_nav_failure(state, name, args, result, ctx)
        self._track_nav_step(state, name, args, result, pre_xy, ctx)
        self._sync_state_msg(state, ctx, repeat_name=name)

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

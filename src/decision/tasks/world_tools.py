"""Agent-facing world interface tools (3DWorld-Nav + HarnessNav-0 adapter)."""

from __future__ import annotations

import inspect
import json as _json
import logging
import math
import time
from collections.abc import Callable, Sequence
from contextlib import nullcontext
from dataclasses import dataclass
from typing import Any

from decision.semantic_navigation.agentic_harness import (
    bbox_to_map_coords,
    camera_pose_from_robot,
    pixel_to_nav_goal,
)
from decision.semantic_navigation.agentic_harness import (
    query_pixel_depth as _query_pixel_depth,
)
from decision.semantic_navigation.metacognition import is_spatial_failure
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from decision.semantic_navigation.world_interface import WorldInterface
from decision.vision.vlm_scene import encode_image_b64
from runtime.msgs.numpy_compat import np

logger = logging.getLogger(__name__)
_OBSERVATION_MAX_AGE_S = 0.75
_ACTIVE_OR_DONE_STATES = frozenset({
    "",
    "SUCCEEDED",
    "RUNNING",
    "EXECUTING",
    "PENDING",
    "ACCEPTED",
    "PAUSED",
    "DWELLING",
    "HOLDING",
    "LOOP_WAITING",
    "WAITING_NEXT_LOOP",
})
_FAILED_NAV_STATES = frozenset({"FAILED", "ABORTED", "BLOCKED", "UNREACHABLE", "ERROR"})


def parse_nav_failure(result: Any) -> tuple[bool, bool]:
    """Return `(cmd_failed, spot_blocked_failed)` for tool/owned-planner nav results."""
    if isinstance(result, str):
        text = result.strip()
        low = text.lower()
        if text.startswith("Error:") or any(
            low == pfx or low.startswith((f"{pfx}:", f"{pfx} "))
            for pfx in ("navigation unavailable", "semantic navigation unavailable")
        ):
            return True, False
        try:
            result = _json.loads(text)
        except ValueError:
            return False, False
    if not isinstance(result, dict):
        return False, False
    # Tool precondition failures before any dispatch carry `"error"` and no `"navigation"`.
    if "navigation" not in result and result.get("error"):
        return True, False
    sub_raw = result.get("navigation")
    if isinstance(sub_raw, str):
        sub_cmd, sub_spot = parse_nav_failure(sub_raw)
        if sub_cmd:
            return sub_cmd, sub_spot
    sub = sub_raw if isinstance(sub_raw, dict) else None
    dicts = (sub, result) if sub is not None else (result,)
    cmd_failed = False
    for d in dicts:
        st = str(d.get("state") or d.get("status") or "").strip().upper()
        rsn = str(d.get("reason") or d.get("error") or "").strip()
        if d.get("owned") is False or (st not in _ACTIVE_OR_DONE_STATES and not is_spatial_failure(st)):
            return True, False
        exec_failed = (
            st in _FAILED_NAV_STATES
            or (d.get("success") is False)
            or (d.get("ok") is False and not d.get("error") and "navigation" not in d)
        )
        if exec_failed:
            spatial = (not rsn or is_spatial_failure(rsn)) and (not st or is_spatial_failure(st))
            return True, bool(spatial)
        if d.get("accepted") is False or d.get("ok") is False:
            cmd_failed = True
    return cmd_failed, False


@dataclass(frozen=True)
class ToolVisualOutput:
    """Structured text + optional diagnostic/rendered images returned by a world tool."""

    text: str
    images: tuple[tuple[str, np.ndarray], ...] = ()


WORLD_INTERFACE_TOOLS: list[dict[str, Any]] = [
    {
        "type": "function",
        "function": {
            "name": "query_world_map",
            "description": (
                "Query the persistent 3D spatial memory built across this session: "
                "inferred rooms, observed 3D landmark coordinates, and pose-anchored view snapshots. "
                "Do not repeat with identical arguments while map_revision in [WORLD_MEMORY] is unchanged."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "query": {
                        "type": "string",
                        "description": "Optional object/landmark filter (e.g. 'chair', 'sofa', 'toilet')",
                    },
                    "room": {
                        "type": "string",
                        "description": "Optional inferred room filter (e.g. 'living_room', 'bedroom', 'bathroom')",
                    },
                },
                "required": [],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "render_topdown_map",
            "description": (
                "Render a metric north-up (+X up, +Y left) semantic top-down map with 0..1000 ticks, "
                "explored snapshot breadcrumbs, room clusters, and landmarks. Returns landmark map_uv_norm "
                "coordinates and attaches the rendered map image so you can pick a point with select_topdown_point."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "focus_room": {
                        "type": "string",
                        "description": "Optional room name to center the top-down viewport around",
                    },
                    "range_m": {
                        "type": "number",
                        "description": "Half-width range in meters (default 12.0)",
                        "default": 12.0,
                    },
                },
                "required": [],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "inspect_view",
            "description": (
                "Inspect and zoom into either the 'live' camera view or a retained snapshot ID "
                "(e.g. 'snap_03' from query_world_map). Optionally zoom a normalized [x0, y0, x1, y1] "
                "0..1000 bounding box and ask a targeted visual verification question."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "source": {
                        "type": "string",
                        "description": "'live' or snapshot ID such as 'snap_03'",
                        "default": "live",
                    },
                    "bbox_norm": {
                        "type": "array",
                        "items": {"type": "number"},
                        "description": "Optional normalized crop box [x0, y0, x1, y1] in 0..1000",
                    },
                    "question": {
                        "type": "string",
                        "description": "Optional focused question to answer on the zoomed crop",
                    },
                },
                "required": [],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "select_topdown_point",
            "description": (
                "Unproject normalized [u_norm, v_norm] coordinates (0..1000) from the most recent "
                "render_topdown_map image to world coordinates and navigate there via owned native navigation."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "u_norm": {"type": "number", "description": "Horizontal pixel coordinate in 0..1000"},
                    "v_norm": {"type": "number", "description": "Vertical pixel coordinate in 0..1000"},
                    "yaw_deg": {
                        "type": "number",
                        "description": "Optional target heading in degrees",
                        "default": 0.0,
                    },
                },
                "required": ["u_norm", "v_norm"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "backtrack_to_node",
            "description": (
                "Return to an earlier visited junction node_id from query_world_map when the current "
                "branch hits a dead end or wrong room; optionally marks a rejected branch label."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "node_id": {
                        "type": "integer",
                        "description": "Target visited junction ID returned by query_world_map",
                    },
                    "rejected_branch": {
                        "type": "string",
                        "description": "Optional description of the dead-end branch leaving that node",
                    },
                    "reason": {
                        "type": "string",
                        "description": "Optional reason for backtracking",
                    },
                },
                "required": ["node_id"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "update_clause_state",
            "description": (
                "Update verification state of a multi-step route clause (1-based clause_id) "
                "using visual snapshot citations and live pose evidence."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "clause_id": {
                        "type": "integer",
                        "description": "1-based index of the instruction clause",
                    },
                    "state": {
                        "type": "string",
                        "enum": ["pending", "seen", "reached", "passed", "contradicted"],
                        "description": "Verified progress state for the clause",
                    },
                    "evidence_snapshot_ids": {
                        "type": "array",
                        "items": {"type": "string"},
                        "description": "Optional snapshot IDs (e.g. ['snap_02']) supporting this update",
                    },
                    "note": {
                        "type": "string",
                        "description": "Optional concise observation note",
                    },
                },
                "required": ["clause_id", "state"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "query_pixel_depth",
            "description": (
                "Query calibrated metric depth and world 3D coordinates at image pixel (u, v) "
                "from the latest live RGB-D frame."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "u": {"type": "number", "description": "Horizontal pixel coordinate in live image."},
                    "v": {"type": "number", "description": "Vertical pixel coordinate in live image."},
                },
                "required": ["u", "v"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "point_to_navigate",
            "description": (
                "Unproject a Scout marker (#1..#N) or live RGB-D pixel (u, v) into a collision-buffered "
                "3D waypoint and dispatch it to the owned navd navigator."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "marker": {
                        "type": "integer",
                        "description": "Numbered navigable anchor (#1..#5) from the latest Scout view.",
                    },
                    "u": {"type": "number", "description": "Optional horizontal pixel coordinate when marker is omitted."},
                    "v": {"type": "number", "description": "Optional vertical pixel coordinate when marker is omitted."},
                    "standoff_m": {
                        "type": "number",
                        "description": "Stop standoff distance in meters before the pointed surface (default 0.85).",
                    },
                    "reason": {"type": "string", "description": "Optional short reason for choosing this anchor."},
                },
                "required": [],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "localize_object_to_map",
            "description": (
                "Localize a 2D bounding box [x0, y0, x1, y1] or image pixel (u, v) from the latest "
                "calibrated RGB-D frame into LingTu map coordinates (x, y, z) and return a "
                "collision-buffered approach pose (goal_xy, goal_yaw)."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "bbox_px": {
                        "type": "array",
                        "items": {"type": "number"},
                        "description": "Optional 2D bounding box [x0, y0, x1, y1] in image pixels.",
                    },
                    "u": {"type": "number", "description": "Optional horizontal pixel coordinate when bbox_px is omitted."},
                    "v": {"type": "number", "description": "Optional vertical pixel coordinate when bbox_px is omitted."},
                    "label": {"type": "string", "description": "Optional object label for context."},
                    "standoff_m": {
                        "type": "number",
                        "description": "Approach standoff distance in meters before the object (default 0.85).",
                    },
                },
                "required": [],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "recollect_memory_view",
            "description": (
                "Render an unseen virtual viewpoint from accumulated 3D colored splats for a remembered "
                "site, landmark, or room without physically walking back."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "site": {
                        "type": "string",
                        "description": "Remembered site ID, landmark label, or room/place ID.",
                    },
                    "azimuth_deg": {
                        "type": "number",
                        "description": "Virtual camera azimuth around the site in degrees (default 0).",
                        "default": 0.0,
                    },
                    "elevation_deg": {
                        "type": "number",
                        "description": "Virtual camera elevation in degrees (default 18).",
                        "default": 18.0,
                    },
                    "distance_m": {
                        "type": "number",
                        "description": "Virtual camera distance from site centroid in meters (default 1.4).",
                        "default": 1.4,
                    },
                },
                "required": ["site"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "query_place_freshness",
            "description": (
                "Check DejaVenu memory freshness/staleness, ECROM negative-search prior, and recent "
                "surprise events for a remembered place or room before revisiting."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "place_or_room": {
                        "type": "string",
                        "description": "Place ID, room name, or empty for most recently observed zone.",
                    },
                    "query_concept": {
                        "type": "string",
                        "description": "Optional target concept for ECROM prevalence query.",
                    },
                },
                "required": [],
            },
        },
    },
]


class AgentWorldToolAdapter:
    """Binds WorldInterface tools safely to AgentPlannerModule and SemanticPlannerModule."""

    def __init__(self, agent_module: Any) -> None:
        self._agent = agent_module
        self._fallback_memory = OnlineSceneMemory()
        self._world = WorldInterface(
            self.get_memory,
            occupancy_getter=self._get_occupancy_overlay,
            frontier_getter=self._get_frontier_overlay,
            rejected_getter=self._get_rejected_overlay,
        )
        self._visual_artifacts: list[dict[str, Any]] = []
        self._clock_anchor: tuple[float, float] | None = None

    def _get_occupancy_overlay(self) -> tuple[np.ndarray, float, float, float] | None:
        backends = getattr(self._agent, "_backends", None)
        commands = backends.get("nav.commands") if backends is not None else None
        if commands is None and backends is not None:
            planner = backends.get("SemanticPlannerModule")
            planner_backends = getattr(planner, "_backends", None) if planner is not None else None
            commands = planner_backends.get("nav.commands") if planner_backends is not None else None
        dmap = getattr(commands, "depth_map", None) if commands is not None else None
        if dmap is None or not hasattr(dmap, "grid"):
            return None
        lock = getattr(dmap, "_lock", None)
        with lock if lock is not None else nullcontext():
            grid = np.asarray(dmap.grid).copy()
            origin = float(getattr(dmap, "origin", 0.0))
            res = float(getattr(dmap, "res", 0.20))
        return grid, origin, origin, res

    def _get_frontier_overlay(self) -> list[tuple[float, float]] | None:
        backends = getattr(self._agent, "_backends", None)
        planner = backends.get("SemanticPlannerModule") if backends is not None else None
        if planner is None:
            return None
        pending = getattr(planner, "_visual_search_pending", None)
        if isinstance(pending, dict):
            projected = pending.get("projected") or ()
            pts = [(float(c.x), float(c.y)) for c in projected if hasattr(c, "x") and hasattr(c, "y")]
            if pts:
                return pts
        scorer = getattr(planner, "_frontier_scorer", None)
        frontiers = getattr(scorer, "_frontiers", None) if scorer is not None else None
        if frontiers:
            return [(float(f.center_world[0]), float(f.center_world[1])) for f in frontiers]
        return None

    def _get_rejected_overlay(self) -> list[tuple[float, float, float]] | None:
        planner = self._backend_get("SemanticPlannerModule")
        rejected = getattr(planner, "_visual_rejected_positions", None) if planner is not None else None
        return list(rejected) if rejected else None

    def get_memory(self) -> OnlineSceneMemory:
        planner = self._backend_get("SemanticPlannerModule")
        mem = getattr(planner, "world_memory", None) if planner is not None else None
        if isinstance(mem, OnlineSceneMemory):
            return mem
        direct = self._backend_get("scene_memory")
        if isinstance(direct, OnlineSceneMemory):
            return direct
        return self._fallback_memory

    def bind_context(self, context: tuple[str, str, int] | None) -> None:
        self._fallback_memory.bind_context(context)
        self._world.clear_viewport()
        self._clock_anchor = None

    def _pose_is_valid(self) -> bool:
        valid_fn = getattr(self._agent, "_valid_map_pose", None)
        if callable(valid_fn):
            return bool(valid_fn(getattr(self._agent, "_current_robot_pose", None)))
        return bool(getattr(self._agent, "pose_available", True))

    def world_summary(self) -> str:
        mem = self.get_memory()
        summary = ""
        if self._pose_is_valid():
            xy = self._current_robot_xy() or (0.0, 0.0)
            summary = mem.summarize_for_prompt(xy)
        snap_count = len(mem.snapshots)
        node_count = len(mem.nodes)
        visited_count = len(mem.visited_nodes)
        if not summary and snap_count == 0 and node_count == 0 and visited_count == 0:
            return ""
        counts = f"landmarks={node_count}, snapshots={snap_count}"
        if visited_count > 0:
            counts += f", visited_nodes={visited_count}"
        parts = [p for p in (summary, counts) if p]
        return " | ".join(parts)[:240]

    def world_state_block(self, run: Any = None) -> dict[str, Any]:
        """Build a compact state-preserving spatial + clause ledger block with map_revision."""
        mem = self.get_memory()
        if self._pose_is_valid():
            rx, ry = self._current_robot_xy() or (0.0, 0.0)
            summary = mem.summarize_for_prompt((rx, ry))
            mem_tail = f" | {summary}" if summary else " (empty)"
        else:
            mem_tail = " (pose unavailable)"
        lines: list[str] = [
            f"[WORLD_MEMORY rev={mem.revision}] landmarks={len(mem.nodes)} snapshots={len(mem.snapshots)}{mem_tail}"
        ]
        if mem.visited_nodes:
            v_parts: list[str] = []
            for vn in mem.visited_nodes[-4:]:
                rej = f" rej={','.join(vn.rejected_branches[-2:])}" if vn.rejected_branches else ""
                v_parts.append(f"N{vn.node_id}@{vn.room}({vn.x:.1f},{vn.y:.1f})v{vn.visits}{rej}")
            lines.append("[VISITED_NODES] " + "; ".join(v_parts))
        events = mem.query_events(limit=2) if hasattr(mem, "query_events") else []
        if events:
            ev_s = "; ".join(f"{e['kind']}@{e['place_id']}({e['surprise_score']:.1f})" for e in events)
            lines.append(f"[SURPRISE_EVENTS] {ev_s}")
        meta = getattr(self._agent, "_metacognition", None)
        if meta is not None and callable(getattr(meta, "active_taboo_zones", None)):
            taboos = meta.active_taboo_zones()
            if taboos:
                t_s = "; ".join(f"{t.kind}@({t.center_xy[0]:.1f},{t.center_xy[1]:.1f})" for t in taboos[:3])
                lines.append(f"[TABOO_ZONES] {t_s}")
        ledger = getattr(run, "clause_ledger", None)
        if ledger is not None:
            lines.append("[CLAUSE_LEDGER] " + ledger.compact_block(max_chars=200))
        return {
            "map_revision": mem.revision,
            "block": "\n".join(lines)[:680],
        }

    def drain_visual_artifacts(self) -> list[dict[str, Any]]:
        out = list(self._visual_artifacts)
        self._visual_artifacts.clear()
        return out

    def _record_visual(self, tool_name: str, caption: str, bgr: np.ndarray) -> None:
        self._visual_artifacts.append({"tool": tool_name, "caption": caption, "bgr": bgr.copy()})
        del self._visual_artifacts[:-16]

    def _current_pose(self) -> Any:
        pose = getattr(self._agent, "_current_robot_pose", None)
        if pose is not None:
            return pose
        return tuple(float(v) for v in getattr(self._agent, "_robot_pos", (0.0, 0.0, 0.0)))

    def _current_live_bgr(self) -> np.ndarray | None:
        img = getattr(self._agent, "_observation_image", None)
        if img is None:
            backends = getattr(self._agent, "_backends", None)
            planner = backends.get("SemanticPlannerModule") if backends is not None else None
            img = getattr(planner, "_observation_image", None) if planner is not None else None
        if img is None:
            return None
        try:
            return img.to_bgr().data.copy()
        except Exception:
            return None

    async def _answer_crop_question(self, panel_bgr: np.ndarray, question: str) -> str:
        client = getattr(self._agent, "_llm_client", None)
        if client is None or getattr(client, "supports_vision", False) is not True:
            return ""
        b64 = encode_image_b64(panel_bgr)
        if not b64:
            return ""
        messages = [
            {
                "role": "system",
                "content": (
                    "Answer concisely in 1-2 sentences using ONLY visual evidence in this "
                    "context + zoomed crop panel."
                ),
            },
            {
                "role": "user",
                "content": [
                    {"type": "text", "text": question},
                    {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}", "detail": "high"}},
                ],
            },
        ]
        try:
            reply = await client.chat(messages, temperature=0.0)
            return str(reply or "").strip()[:400]
        except Exception as exc:
            logger.debug("inspect_view vision sub-query failed: %s", exc)
            return ""

    def _backend_get(self, name: str) -> Any:
        backends = getattr(self._agent, "_backends", None)
        if backends is None:
            return None
        getter = getattr(backends, "get", None)
        if callable(getter):
            try:
                return getter(name)
            except Exception:
                return None
        return getattr(backends, name, None)

    def _agent_obs_is_fresh(self) -> bool:
        if not hasattr(self._agent, "_observation_rx_mono"):
            return True
        rx_mono = float(getattr(self._agent, "_observation_rx_mono", 0.0) or 0.0)
        return rx_mono > 0.0 and (time.monotonic() - rx_mono) <= _OBSERVATION_MAX_AGE_S

    def _depth_obs_is_fresh(self) -> bool:
        if hasattr(self._agent, "_depth_rx_mono"):
            rx_mono = float(getattr(self._agent, "_depth_rx_mono", 0.0) or 0.0)
            return rx_mono > 0.0 and (time.monotonic() - rx_mono) <= _OBSERVATION_MAX_AGE_S
        return self._agent_obs_is_fresh()

    def _latest_obs(self) -> Any:
        direct = getattr(self._agent, "_latest_observation", None)
        if direct is not None:
            return direct if self._agent_obs_is_fresh() else None
        planner = self._backend_get("SemanticPlannerModule")
        if planner is None:
            return None
        if hasattr(planner, "_latest_observation_rx_mono"):
            p_mono = float(getattr(planner, "_latest_observation_rx_mono", 0.0) or 0.0)
            if p_mono <= 0.0 or (time.monotonic() - p_mono) > _OBSERVATION_MAX_AGE_S:
                return None
        return getattr(planner, "_latest_observation", None)

    def _latest_depth_obs(self) -> Any:
        direct = getattr(self._agent, "_latest_observation", None)
        if direct is not None:
            return direct if self._depth_obs_is_fresh() else None
        planner = self._backend_get("SemanticPlannerModule")
        if planner is None:
            return None
        if hasattr(self._agent, "_depth_rx_mono") and not self._depth_obs_is_fresh():
            # Allow fallback only if planner observed depth strictly after _agent's RGB-only timestamp.
            p_mono = float(getattr(planner, "_latest_observation_rx_mono", 0.0) or 0.0)
            a_mono = float(getattr(self._agent, "_observation_rx_mono", 0.0) or 0.0)
            if p_mono <= a_mono:
                return None
        return self._latest_obs()

    @staticmethod
    def _first_valid_obj(*candidates: Any) -> Any:
        for cand in candidates:
            if cand is not None:
                return cand
        return None

    def _raw_intrinsics_obj(self) -> Any:
        backends = getattr(self._agent, "_backends", None)
        obs = self._latest_obs()
        return self._first_valid_obj(
            getattr(self._agent, "_camera_intrinsics", None),
            getattr(self._agent, "_K", None),
            getattr(backends, "camera_intrinsics", None) if backends is not None else None,
            getattr(backends, "K", None) if backends is not None else None,
            getattr(obs, "camera_info", None) if obs is not None else None,
        )

    def _current_depth_and_k(self) -> tuple[np.ndarray | None, np.ndarray | None]:
        backends = getattr(self._agent, "_backends", None)
        obs = self._latest_depth_obs()
        depth_fresh = self._depth_obs_is_fresh()
        depth = self._first_valid_obj(
            getattr(self._agent, "_observation_depth", None) if depth_fresh else None,
            getattr(backends, "depth", None) if backends is not None else None,
            getattr(backends, "latest_depth", None) if backends is not None else None,
            getattr(obs, "depth", None) if obs is not None else None,
        )
        if depth is None:
            return None, None
        raw = getattr(depth, "data", depth)
        d_raw = np.asarray(raw)
        if d_raw.ndim < 2 or d_raw.size == 0:
            return None, None

        k_obj = self._raw_intrinsics_obj()
        if d_raw.dtype.kind in "ui":
            scale_cand = self._first_valid_obj(
                getattr(self._agent, "_observation_depth_scale_m", None),
                getattr(obs, "depth_scale_m", None) if obs is not None else None,
                getattr(k_obj, "depth_scale", None) if k_obj is not None else None,
            )
            if scale_cand is None:
                return None, None
            scale = float(scale_cand)
            if not math.isfinite(scale) or scale <= 0.0:
                return None, None
            d_arr = d_raw.astype(np.float32) * scale
        else:
            d_arr = np.asarray(d_raw, dtype=np.float32)

        if k_obj is not None:
            k_mat = getattr(k_obj, "K_matrix", k_obj)
            k_arr = np.asarray(k_mat, dtype=np.float64)
            if k_arr.shape == (3, 3) and np.isfinite(k_arr).all() and k_arr[0, 0] > 1e-6 and k_arr[1, 1] > 1e-6:
                return d_arr, k_arr

        h, w = d_arr.shape[:2]
        f = (0.5 * float(w)) / math.tan(math.radians(30.0))
        k_default = np.array(
            [[f, 0.0, 0.5 * float(w - 1)], [0.0, f, 0.5 * float(h - 1)], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        return d_arr, k_default

    def _current_camera_pose(self) -> np.ndarray:
        backends = getattr(self._agent, "_backends", None)
        obs = self._latest_depth_obs()
        depth_fresh = self._depth_obs_is_fresh()
        for cand in (
            getattr(self._agent, "_observation_map_from_camera", None) if depth_fresh else None,
            getattr(self._agent, "_map_from_camera", None),
            getattr(backends, "map_from_camera", None) if backends is not None else None,
            getattr(obs, "map_from_camera", None) if obs is not None else None,
        ):
            if cand is None:
                continue
            mat = np.asarray(cand, dtype=np.float64)
            if mat.shape == (4, 4) and np.isfinite(mat).all():
                return mat.copy()
        return camera_pose_from_robot(self._current_pose())

    def _current_distortion(self) -> np.ndarray | None:
        backends = getattr(self._agent, "_backends", None)
        for cand in (
            getattr(self._agent, "_camera_distortion", None),
            getattr(self._agent, "_D", None),
            getattr(backends, "camera_distortion", None) if backends is not None else None,
            getattr(backends, "D", None) if backends is not None else None,
        ):
            if cand is None:
                continue
            arr = np.asarray(cand, dtype=np.float64).reshape(-1)
            if arr.size > 0 and np.isfinite(arr).all():
                return arr if float(np.max(np.abs(arr))) > 1e-12 else None
        k_obj = self._raw_intrinsics_obj()
        d_vec = getattr(k_obj, "D_vector", None) if k_obj is not None else None
        if d_vec is not None:
            arr = np.asarray(d_vec, dtype=np.float64).reshape(-1)
            if arr.size > 0 and np.isfinite(arr).all() and float(np.max(np.abs(arr))) > 1e-12:
                return arr
        return None

    @staticmethod
    def _pos_finite_ts(val: Any) -> float | None:
        if val is None:
            return None
        try:
            num = float(val)
        except (TypeError, ValueError):
            return None
        return num if math.isfinite(num) and num > 0.0 else None

    def _live_clock_ts(self, *, nav_res: Any = None, meta: Any = None, include_meta: bool = True) -> float | None:
        nav_ts = self._pos_finite_ts(nav_res.get("ts")) if isinstance(nav_res, dict) else None
        if nav_ts is not None:
            return nav_ts
        now_mono = time.monotonic()
        planner = self._backend_get("SemanticPlannerModule")
        pose = getattr(self._agent, "_current_robot_pose", None)
        agent_obs = getattr(self._agent, "_latest_observation", None)
        planner_obs = getattr(planner, "_latest_observation", None) if planner is not None else None
        streams: list[tuple[Any, bool, float]] = [
            (
                getattr(self._agent, "_latest_observation_source_ts", None)
                or getattr(self._agent, "_observation_ts", None)
                or (getattr(agent_obs, "source_ts", None) or getattr(agent_obs, "ts", None) if agent_obs is not None else None),
                hasattr(self._agent, "_observation_rx_mono") or hasattr(self._agent, "_depth_rx_mono"),
                max(
                    float(getattr(self._agent, "_observation_rx_mono", 0.0) or 0.0),
                    float(getattr(self._agent, "_depth_rx_mono", 0.0) or 0.0),
                ),
            ),
            (
                getattr(pose, "ts", None) if pose is not None else None,
                hasattr(self._agent, "_pose_rx_mono"),
                float(getattr(self._agent, "_pose_rx_mono", 0.0) or 0.0),
            ),
        ]
        if planner is not None:
            streams.append(
                (
                    getattr(planner, "_latest_observation_source_ts", None)
                    or getattr(planner, "_observation_ts", None)
                    or (getattr(planner_obs, "source_ts", None) or getattr(planner_obs, "ts", None) if planner_obs is not None else None),
                    hasattr(planner, "_latest_observation_rx_mono"),
                    float(getattr(planner, "_latest_observation_rx_mono", 0.0) or 0.0),
                )
            )
        best_fresh: tuple[float, float] | None = None
        best_expired: tuple[float, float] | None = None
        fallback_static: float | None = None
        for raw_ts, has_rx, rx_mono in streams:
            ts_val = self._pos_finite_ts(raw_ts)
            if ts_val is None:
                continue
            if not has_rx:
                if fallback_static is None:
                    fallback_static = ts_val
                continue
            if rx_mono <= 0.0:
                continue
            age = max(0.0, now_mono - rx_mono)
            if age <= _OBSERVATION_MAX_AGE_S:
                if best_fresh is None or rx_mono > best_fresh[1]:
                    best_fresh = (ts_val, rx_mono)
            else:
                if best_expired is None or rx_mono > best_expired[1]:
                    best_expired = (ts_val, rx_mono)
        if best_fresh is not None:
            self._clock_anchor = best_fresh
            return best_fresh[0]
        if best_expired is not None:
            self._clock_anchor = best_expired
            return best_expired[0] + max(0.0, now_mono - best_expired[1])
        if self._clock_anchor is not None:
            return self._clock_anchor[0] + max(0.0, now_mono - self._clock_anchor[1])
        if fallback_static is not None:
            return fallback_static
        if include_meta and meta is not None:
            return self._pos_finite_ts(getattr(meta, "_last_ts", None))
        return None

    def _event_clock_ts(self, *, nav_res: Any = None, meta: Any = None) -> float:
        live = self._live_clock_ts(nav_res=nav_res, meta=meta, include_meta=True)
        return live if live is not None else time.time()

    def _current_robot_xy(self) -> tuple[float, float] | None:
        pose = getattr(self._agent, "_current_robot_pose", None)
        if pose is not None and hasattr(pose, "x") and hasattr(pose, "y"):
            return (float(pose.x), float(pose.y))
        pos = getattr(self._agent, "_robot_pos", None)
        if pos is not None and len(pos) >= 2:
            return (float(pos[0]), float(pos[1]))
        return None

    def handlers(
        self,
        run: Any,
        *,
        navigate_fn: Callable[..., Any],
    ) -> dict[str, Callable[..., Any]]:
        """Return tool handlers bound to one AgentRun."""

        last_query: dict[str, Any] = {}

        def query_world_map(query: str = "", room: str = "") -> str:
            mem = self.get_memory()
            key = (str(query or "").strip().lower(), str(room or "").strip().lower(), mem.revision)
            if last_query.get("key") == key:
                return _json.dumps({
                    "map_revision": mem.revision,
                    "unchanged": True,
                    "landmarks_count": len(mem.nodes),
                    "note": "Map state unchanged since last query; check [WORLD_MEMORY] or take next navigation/search action.",
                }, ensure_ascii=False)
            last_query["key"] = key
            data = self._world.query_world(self._current_pose(), query=query, room=room)
            if not mem.nodes and not mem.snapshots:
                data["note"] = "World memory is empty; proceed with find_object or physical navigation instead of repeating query_world_map."
            return _json.dumps(data, ensure_ascii=False)

        def render_topdown_map(focus_room: str = "", range_m: float = 12.0) -> ToolVisualOutput:
            bgr, payload = self._world.render_topdown(
                self._current_pose(),
                focus_room=focus_room,
                range_m=float(range_m or 12.0),
            )
            caption = "Semantic top-down map (+X North up, +Y West left, 0..1000 ticks)"
            self._record_visual("render_topdown_map", caption, bgr)
            return ToolVisualOutput(
                text=_json.dumps(payload, ensure_ascii=False),
                images=((caption, bgr),),
            )

        async def inspect_view(
            source: str = "live",
            bbox_norm: Sequence[float] | None = None,
            question: str = "",
        ) -> ToolVisualOutput:
            panel_bgr, meta = self._world.inspect_view(
                self._current_live_bgr(),
                source=source,
                bbox_norm=bbox_norm,
            )
            if panel_bgr is None:
                return ToolVisualOutput(text=_json.dumps(meta, ensure_ascii=False))
            caption = f"Zoomed inspection panel ({meta.get('source', source)})"
            self._record_visual("inspect_view", caption, panel_bgr)
            q_text = str(question or "").strip()
            if q_text:
                answer = await self._answer_crop_question(panel_bgr, q_text)
                if answer:
                    meta["vlm_answer"] = answer
            return ToolVisualOutput(
                text=_json.dumps(meta, ensure_ascii=False),
                images=((caption, panel_bgr),),
            )

        async def select_topdown_point(
            u_norm: float,
            v_norm: float,
            yaw_deg: float = 0.0,
        ) -> str:
            try:
                wx, wy = self._world.resolve_topdown_point(float(u_norm), float(v_norm))
            except ValueError as exc:
                return _json.dumps({"accepted": False, "error": "invalid_viewport", "reason": str(exc)}, ensure_ascii=False)
            nav_res = await navigate_fn(x=wx, y=wy, yaw_deg=float(yaw_deg))
            if isinstance(nav_res, dict):
                return _json.dumps({**nav_res, "selected_world_xy": [round(wx, 3), round(wy, 3)]}, ensure_ascii=False)
            if isinstance(nav_res, str):
                try:
                    parsed = _json.loads(nav_res)
                    if isinstance(parsed, dict):
                        parsed["selected_world_xy"] = [round(wx, 3), round(wy, 3)]
                        return _json.dumps(parsed, ensure_ascii=False)
                except ValueError:
                    pass
            return f"{nav_res} (world_xy=({wx:.2f}, {wy:.2f}))"

        async def backtrack_to_node(
            node_id: int,
            rejected_branch: str = "",
            reason: str = "",
        ) -> str:
            if isinstance(node_id, bool):
                return _json.dumps({"accepted": False, "reason": "visited_node_not_found", "node_id": node_id})
            try:
                idx = int(node_id)
            except (TypeError, ValueError):
                return _json.dumps({"accepted": False, "reason": "visited_node_not_found", "node_id": node_id})
            mem = self.get_memory()
            node = mem.get_visited_node(idx)
            if node is None:
                return _json.dumps({"accepted": False, "reason": "visited_node_not_found", "node_id": idx})
            branch = str(rejected_branch or "").strip()
            if branch:
                mem.mark_branch_rejected(node.node_id, branch)
            nav_res = await navigate_fn(
                x=node.x,
                y=node.y,
                z=node.z,
                yaw_deg=math.degrees(node.yaw),
            )
            if isinstance(nav_res, str):
                try:
                    parsed = _json.loads(nav_res)
                    if isinstance(parsed, dict):
                        parsed["backtrack_node_id"] = node.node_id
                        if reason.strip():
                            parsed["reason"] = reason.strip()
                        return _json.dumps(parsed, ensure_ascii=False)
                except ValueError:
                    pass
            return f"{nav_res} (backtrack_node_id={node.node_id})"

        async def update_clause_state(
            clause_id: int,
            state: str,
            evidence_snapshot_ids: Sequence[str] | None = None,
            note: str = "",
        ) -> str:
            ledger = getattr(run, "clause_ledger", None)
            if ledger is None:
                return _json.dumps({"accepted": False, "reason": "no_multi_clause_ledger"})
            pose_msg = getattr(self._agent, "_current_robot_pose", None)
            robot_xyz: tuple[float, float, float] | None = None
            if pose_msg is not None:
                try:
                    vals = (float(pose_msg.x), float(pose_msg.y), float(pose_msg.z))
                    if all(math.isfinite(v) for v in vals):
                        robot_xyz = vals
                except (TypeError, ValueError, AttributeError):
                    robot_xyz = None
            avail = {s.snapshot_id for s in self.get_memory().snapshots}
            res = ledger.update_clause(
                clause_id,
                state,
                robot_pose=robot_xyz,
                snapshot_ids=evidence_snapshot_ids or (),
                available_snapshot_ids=avail,
                note=note,
            )
            return _json.dumps(res, ensure_ascii=False)

        async def query_pixel_depth(u: float, v: float) -> str:
            depth_arr, k_arr = self._current_depth_and_k()
            if depth_arr is None or k_arr is None:
                return _json.dumps({"ok": False, "error": "depth_unavailable"}, ensure_ascii=False)
            cam_T = self._current_camera_pose()
            dist = self._current_distortion()
            res = _query_pixel_depth(u, v, depth_arr, k_arr, cam_T, D=dist)
            return _json.dumps(res, ensure_ascii=False)

        async def point_to_navigate(
            u: float | None = None,
            v: float | None = None,
            standoff_m: float | None = None,
            reason: str = "",
            *,
            marker: int | None = None,
        ) -> str:
            if marker is None and (u is None or v is None):
                return _json.dumps({"ok": False, "error": "missing_marker_or_pixel"}, ensure_ascii=False)
            depth_arr, k_arr = self._current_depth_and_k()
            if depth_arr is None or k_arr is None:
                return _json.dumps({"ok": False, "error": "depth_unavailable"}, ensure_ascii=False)
            pose = self._current_pose()
            if hasattr(pose, "x") and hasattr(pose, "y"):
                rz = float(getattr(pose, "z", 0.0) or 0.0)
            else:
                rz = float(pose[2]) if len(pose) > 2 else 0.0

            resolved_marker: dict[str, Any] | None = None
            if marker is not None:
                if isinstance(marker, bool):
                    return _json.dumps({"ok": False, "error": "stale_scout_marker"}, ensure_ascii=False)
                scout = getattr(self._agent, "_scout", None)
                resolve_fn = getattr(scout, "resolve_marker", None) if scout is not None else None
                if not callable(resolve_fn) or not self._depth_obs_is_fresh():
                    return _json.dumps({"ok": False, "error": "stale_scout_marker"}, ensure_ascii=False)
                try:
                    resolved_marker = resolve_fn(int(marker))
                except (TypeError, ValueError):
                    resolved_marker = None
                if not isinstance(resolved_marker, dict):
                    return _json.dumps({"ok": False, "error": "stale_scout_marker"}, ensure_ascii=False)
                h_d, w_d = depth_arr.shape[:2]
                mu, mv = float(resolved_marker["u"]), float(resolved_marker["v"])
                if not (0.0 <= mu < float(w_d) and 0.0 <= mv < float(h_d)):
                    return _json.dumps({"ok": False, "error": "stale_scout_marker"}, ensure_ascii=False)
                live_obs_ts = self._live_clock_ts(include_meta=False)
                m_ts = float(getattr(scout, "last_marker_ts", 0.0) or 0.0)
                if live_obs_ts is not None and m_ts > 0.0 and abs(live_obs_ts - m_ts) > _OBSERVATION_MAX_AGE_S:
                    return _json.dumps({"ok": False, "error": "stale_scout_marker"}, ensure_ascii=False)
                gxy = resolved_marker.get("goal_xy")
                if not (isinstance(gxy, (list, tuple)) and len(gxy) >= 2):
                    return _json.dumps({"ok": False, "error": "stale_scout_marker"}, ensure_ascii=False)
                try:
                    mgx, mgy = float(gxy[0]), float(gxy[1])
                    mgyaw = float(resolved_marker.get("goal_yaw", 0.0))
                except (TypeError, ValueError):
                    return _json.dumps({"ok": False, "error": "stale_scout_marker"}, ensure_ascii=False)
                if not (math.isfinite(mgx) and math.isfinite(mgy) and math.isfinite(mgyaw)):
                    return _json.dumps({"ok": False, "error": "stale_scout_marker"}, ensure_ascii=False)
                hit_xyz = resolved_marker.get("hit_xyz")
                origin_xy = resolved_marker.get("origin_xy")
                if standoff_m is not None:
                    try:
                        req_st = float(standoff_m)
                    except (TypeError, ValueError):
                        return _json.dumps({"ok": False, "error": "stale_scout_marker"}, ensure_ascii=False)
                    if not math.isfinite(req_st):
                        return _json.dumps({"ok": False, "error": "stale_scout_marker"}, ensure_ascii=False)
                    req_st = max(0.0, req_st)
                    if (
                        isinstance(hit_xyz, (list, tuple))
                        and len(hit_xyz) >= 2
                        and isinstance(origin_xy, (list, tuple))
                        and len(origin_xy) >= 2
                    ):
                        ox, oy = float(origin_xy[0]), float(origin_xy[1])
                        hx, hy = float(hit_xyz[0]), float(hit_xyz[1])
                        dx, dy = hx - ox, hy - oy
                        planar = math.hypot(dx, dy)
                        if not (math.isfinite(planar) and planar > 1e-6):
                            return _json.dumps({"ok": False, "error": "degenerate_planar_ray"}, ensure_ascii=False)
                        max_r = float(resolved_marker.get("max_range_m", 5.5) or 5.5)
                        min_r = 0.35
                        travel = max(min_r, min(max_r, planar - req_st))
                        if planar < req_st + min_r:
                            travel = max(min_r, planar * 0.5)
                        mgx = round(ox + (dx / planar) * travel, 3)
                        mgy = round(oy + (dy / planar) * travel, 3)
                    else:
                        adv_st = float(resolved_marker.get("standoff_m", 0.80))
                        if abs(req_st - adv_st) > 1e-6:
                            return _json.dumps({"ok": False, "error": "stale_scout_marker"}, ensure_ascii=False)
                res: dict[str, Any] = {
                    "ok": True,
                    "marker": int(marker),
                    "u": int(round(mu)),
                    "v": int(round(mv)),
                    "goal_xy": [mgx, mgy],
                    "goal_z": round(rz, 3),
                    "goal_yaw": mgyaw,
                    "bearing_deg": float(resolved_marker.get("bearing_deg", 0.0)),
                }
                if hit_xyz is not None:
                    res["hit_xyz"] = hit_xyz
                if resolved_marker.get("clearance_m") is not None:
                    res["clearance_m"] = float(resolved_marker["clearance_m"])
            else:
                cam_T = self._current_camera_pose()
                dist = self._current_distortion()
                robot_xy = self._current_robot_xy()
                eff_standoff = 0.85 if standoff_m is None else float(standoff_m)
                res = pixel_to_nav_goal(
                    float(u),
                    float(v),
                    depth_arr,
                    k_arr,
                    cam_T,
                    robot_xy=robot_xy,
                    standoff_m=eff_standoff,
                    D=dist,
                )
                if not res.get("ok"):
                    return _json.dumps(res, ensure_ascii=False)
                res["goal_z"] = round(rz, 3)
            gx, gy = float(res["goal_xy"][0]), float(res["goal_xy"][1])
            gz = float(rz)
            maybe = navigate_fn(
                x=gx,
                y=gy,
                z=gz,
                yaw_deg=math.degrees(float(res.get("goal_yaw", 0.0))),
            )
            nav_res = await maybe if inspect.isawaitable(maybe) else maybe
            if isinstance(nav_res, str):
                try:
                    nav_res = _json.loads(nav_res)
                except ValueError:
                    pass
            res["navigation"] = nav_res
            cmd_failed, spot_failed = parse_nav_failure(nav_res)
            if cmd_failed:
                res["ok"] = False
            if spot_failed:
                meta = getattr(self.get_memory(), "metacognition", None)
                if meta is not None and callable(getattr(meta, "record_failure", None)):
                    already_recorded = isinstance(nav_res, dict) and (
                        nav_res.get("taboo_recorded") is True
                        or (
                            nav_res.get("owned") is True
                            and nav_res.get("terminal") is True
                            and callable(getattr(meta, "penalty_at", None))
                            and abs(float(meta.penalty_at(gx, gy))) > 1e-6
                        )
                    )
                    if not already_recorded:
                        fail_rsn = (
                            str(nav_res.get("reason") or "point_to_navigate_failed")
                            if isinstance(nav_res, dict)
                            else "point_to_navigate_failed"
                        )
                        meta.record_failure(
                            (gx, gy),
                            ts=self._event_clock_ts(nav_res=nav_res, meta=meta),
                            reason=fail_rsn,
                        )
            if reason.strip():
                res["reason"] = reason.strip()
            return _json.dumps(res, ensure_ascii=False)

        def recollect_memory_view(
            site: str,
            azimuth_deg: float = 0.0,
            elevation_deg: float = 18.0,
            distance_m: float = 1.4,
        ) -> ToolVisualOutput:
            bgr, meta = self._world.recollect_view(
                site,
                azimuth_rad=math.radians(float(azimuth_deg or 0.0)),
                elevation_rad=math.radians(float(elevation_deg if elevation_deg is not None else 18.0)),
                distance_m=float(distance_m or 1.4),
            )
            if bgr is None:
                return ToolVisualOutput(text=_json.dumps(meta, ensure_ascii=False))
            caption = f"Recollected 3D view ({meta.get('site', site)}, az={float(azimuth_deg or 0.0):.0f}deg)"
            self._record_visual("recollect_memory_view", caption, bgr)
            return ToolVisualOutput(
                text=_json.dumps(meta, ensure_ascii=False),
                images=((caption, bgr),),
            )

        def query_place_freshness(
            place_or_room: str = "",
            query_concept: str = "",
        ) -> str:
            live_ts = self._live_clock_ts(include_meta=False)
            res = self._world.query_place_freshness(
                place_or_room=place_or_room,
                query_concept=query_concept,
                now_ts=live_ts,
            )
            return _json.dumps(res, ensure_ascii=False)

        async def localize_object_to_map(
            bbox_px: Sequence[float] | None = None,
            u: float | None = None,
            v: float | None = None,
            label: str = "",
            standoff_m: float = 0.85,
        ) -> str:
            depth_arr, k_arr = self._current_depth_and_k()
            if depth_arr is None or k_arr is None:
                return _json.dumps({"ok": False, "error": "depth_unavailable"}, ensure_ascii=False)
            cam_T = self._current_camera_pose()
            dist = self._current_distortion()
            robot_xy = self._current_robot_xy()
            eff_standoff = 0.85 if standoff_m is None else float(standoff_m)
            if bbox_px is not None:
                res = bbox_to_map_coords(
                    bbox_px,
                    depth_arr,
                    k_arr,
                    cam_T,
                    label=str(label or ""),
                    standoff_m=eff_standoff,
                    robot_xy=robot_xy,
                    D=dist,
                )
                return _json.dumps(res, ensure_ascii=False)
            if u is not None and v is not None:
                res = pixel_to_nav_goal(
                    u,
                    v,
                    depth_arr,
                    k_arr,
                    cam_T,
                    robot_xy=robot_xy,
                    standoff_m=eff_standoff,
                    D=dist,
                )
                if res.get("ok"):
                    hx, hy, hz = (float(val) for val in res["hit_xyz"])
                    res = {
                        **res,
                        "frame_id": "map",
                        "label": str(label or ""),
                        "x": round(hx, 3),
                        "y": round(hy, 3),
                        "z": round(hz, 3),
                        "map_xyz": [round(hx, 3), round(hy, 3), round(hz, 3)],
                    }
                return _json.dumps(res, ensure_ascii=False)
            return _json.dumps({"ok": False, "error": "missing_bbox_or_pixel"}, ensure_ascii=False)

        return {
            "query_world_map": query_world_map,
            "render_topdown_map": render_topdown_map,
            "inspect_view": inspect_view,
            "select_topdown_point": select_topdown_point,
            "backtrack_to_node": backtrack_to_node,
            "update_clause_state": update_clause_state,
            "query_pixel_depth": query_pixel_depth,
            "point_to_navigate": point_to_navigate,
            "localize_object_to_map": localize_object_to_map,
            "recollect_memory_view": recollect_memory_view,
            "query_place_freshness": query_place_freshness,
        }
